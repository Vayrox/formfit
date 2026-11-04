"""FormFit app: the generator as a page in your browser, running on this computer only.

uv run cad/app.py [--port N] [--no-browser]
    Starts a small web server on 127.0.0.1 and opens the page: drop a scan, pick the hand, build. The page shows the
    cradle in 3D and opens the print files in Bambu Studio. Dropped scans are copied to scans/, cradles go to
    hands/NAME as with formfit.py. Keep the window open while you use the page; close it (or press Ctrl+C) to stop.
uv run cad/app.py --check SCAN
    Self-test: starts the server, loads the page, uploads SCAN (as it is and in a ZIP) and reads it, checks the built
    cradles' previews, removes its uploads and stops.

The page and the server share a random key (in the address the window opens), so other web pages can't use the
server even though it runs on this computer.
"""
import argparse
import io
import json
import os
import re
import secrets
import shutil
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
import webbrowser
import zipfile
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, quote, unquote, urlparse

CAD = Path(__file__).resolve().parent
ROOT = CAD.parent
UI = CAD / "ui"
HANDS = ROOT / "hands"
SCANS = ROOT / "scans"
MESHES = (".stl", ".obj", ".ply", ".glb")
MAX_UPLOAD = 1 << 30
SIDE_HINT = 12.0        # fingertips this far toward one side of the palm: the page suggests the side (formfit.SIDE_DROP)
TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8",
         ".css": "text/css; charset=utf-8", ".svg": "image/svg+xml", ".png": "image/png",
         ".glb": "model/gltf-binary", ".json": "application/json"}
KEY = secrets.token_urlsafe(18)
STEPS = ["Reading the scan", "Shaping the cradle", "Building and checking the parts", "Writing the print files"]
STEP_ENDS = ("scan:", "stage 2:", "exported to", "done in")       # formfit.py's lines that end each step
# the generator's output, unbuffered and without colour codes (Python 3.13 colours tracebacks when told to)
ENV = dict(os.environ, PYTHONUNBUFFERED="1", PYTHONIOENCODING="utf-8", PYTHON_COLORS="0", NO_COLOR="1")
ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")


class AppError(Exception):
    def __init__(self, msg, code=400):
        super().__init__(msg)
        self.code = code


def safe_name(text, fallback="hand"):
    return re.sub(r"[^A-Za-z0-9_-]+", "_", text).strip("_")[:60] or fallback


def inside(base, rel):
    """base/rel, if it stays inside base."""
    p = (base / unquote(rel)).resolve()
    if p != base.resolve() and base.resolve() not in p.parents:
        raise AppError("not found", 404)
    return p


# ---------------- what the page asks for ----------------
def save_upload(filename, rfile, length):
    """Copy a dropped file to scans/<name>/; from a ZIP only its biggest mesh. Returns the mesh and a name."""
    ext = Path(filename).suffix.lower()
    if ext not in MESHES + (".zip",):
        raise AppError("Drop an STL, OBJ, PLY or GLB file, or the ZIP your scanner app exported.")
    if length > MAX_UPLOAD:
        raise AppError("That file is over 1 GB: export the scan with fewer triangles.")
    stem = safe_name(Path(filename).stem, "scan")
    d, k = SCANS / stem, 2
    while d.exists():
        d, k = SCANS / f"{stem}-{k}", k + 1
    d.mkdir(parents=True)
    raw = d / f"{stem}{ext}"
    with open(raw, "wb") as f:
        left = length
        while left > 0:
            chunk = rfile.read(min(left, 1 << 20))
            if not chunk:
                break
            f.write(chunk)
            left -= len(chunk)
    if ext != ".zip":
        return raw, stem
    with zipfile.ZipFile(raw) as z:
        members = [i for i in z.infolist() if not i.is_dir() and Path(i.filename).suffix.lower() in MESHES]
        if not members:
            raise AppError("The ZIP holds no STL, OBJ, PLY or GLB file.")
        m = max(members, key=lambda i: i.file_size)
        out = d / (safe_name(Path(m.filename).stem, "scan") + Path(m.filename).suffix.lower())
        with z.open(m) as src, open(out, "wb") as dst:
            shutil.copyfileobj(src, dst)
    raw.unlink()                                    # our copy of the ZIP: the mesh is all the generator reads
    return out, stem


def scan_path(text):
    p = Path(text or "").resolve()
    if SCANS.resolve() not in p.parents or not p.is_file():
        raise AppError("Drop the scan again: this one is no longer there.")
    return p


def analyse(scan, scale=None):
    """formfit.py --analyse, as a left hand (3-10 s): the scan's notes, whether it has its own forearm, and the side
    its relaxed fingers point to (None for a flat hand)."""
    cmd = [sys.executable, "-W", "ignore", str(CAD / "formfit.py"), str(scan), "--side", "left", "--analyse"]
    if scale:
        cmd += ["--scale", str(float(scale))]
    r = subprocess.run(cmd, cwd=CAD, env=ENV, capture_output=True, text=True, encoding="utf-8", errors="replace")
    r.stdout, r.stderr = ANSI.sub("", r.stdout), ANSI.sub("", r.stderr)
    lines = r.stdout.splitlines()
    notes = next((json.loads(x[len("scan:"):]) for x in lines if x.startswith("scan:")), None)
    profile = next((json.loads(x[len("profile (stage 1):"):]) for x in lines if x.startswith("profile (stage 1):")),
                   None)
    if r.returncode or notes is None or profile is None:
        msg = [x for x in (r.stderr + "\n" + r.stdout).splitlines() if x.strip()]
        if scan.parent.parent == SCANS.resolve():          # the upload's own folder: a copy the generator can't use
            shutil.rmtree(scan.parent, ignore_errors=True)
        raise AppError("The scan could not be read: " + (re.sub(r"^\w+Error: ", "", msg[-1]) if msg else "no output")
                       + ". Troubleshooting in README.md says what to do.")
    drop = notes.get("fingertip_drop", 0.0)
    # formfit.py's own warning about the side was for "left": the page words that itself
    notes["warnings"] = [w for w in notes.get("warnings", []) if "--side" not in w]
    return dict(notes=notes, real_forearm=profile["real_forearm"],
                side="left" if drop >= SIDE_HINT else "right" if drop <= -SIDE_HINT else None)


class Build:
    """One formfit.py run in the background. The page polls status()."""

    def __init__(self, name, args):
        self.name, self.lines, self.step, self.state = name, [], 0, "running"
        self.t0, self.t1 = time.time(), None
        cmd = [sys.executable, "-W", "ignore", str(CAD / "formfit.py"), *args, "--name", name]
        self.proc = subprocess.Popen(cmd, cwd=CAD, env=ENV, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                     text=True, encoding="utf-8", errors="replace")
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in self.proc.stdout:
            line = ANSI.sub("", line.rstrip())
            self.lines.append(line)
            for i, start in enumerate(STEP_ENDS):
                if line.startswith(start):
                    self.step = max(self.step, i + 1)
        code = self.proc.wait()
        self.t1 = time.time()
        report = HANDS / self.name / "report.json"
        fresh = report.exists() and report.stat().st_mtime >= self.t0 - 1
        self.state = "done" if code == 0 and fresh else "failed"

    def status(self):
        return dict(name=self.name, state=self.state, step=self.step, steps=STEPS,
                    seconds=round((self.t1 or time.time()) - self.t0), log=self.lines[-300:])


JOB = None
JOB_LOCK = threading.Lock()


def start_build(q):
    global JOB
    scan = scan_path(q.get("scan"))
    side = q.get("side")
    if side not in ("left", "right"):
        raise AppError("Pick whether the scan is a left or a right hand.")
    args = [str(scan), "--side", side]
    for key in ("wrist", "forearm", "scale"):
        v = q.get(key)
        if v not in (None, ""):
            try:
                v = float(v)
            except ValueError:
                raise AppError(f"{key}: enter a number") from None
            if not 0 < v < 5000:
                raise AppError(f"{key}: enter a positive number")
            args += [f"--{key}", f"{v:g}"]
    with JOB_LOCK:
        if JOB and JOB.state == "running":
            raise AppError("A build is still running: wait for it to finish.", 409)
        JOB = Build(safe_name(q.get("name") or scan.stem), args)
    return JOB.status()


def hands():
    """Built cradles, newest first."""
    out = []
    for r in sorted(HANDS.glob("*/report.json"), key=lambda p: p.stat().st_mtime, reverse=True):
        try:
            rep = json.loads(r.read_text(encoding="utf-8"))
        except ValueError:
            continue
        out.append(dict(name=r.parent.name, side=rep.get("side"), built=rep.get("built")))
    return out


def report(name):
    r = inside(HANDS, f"{safe_name(name)}/report.json")
    if not r.exists():
        raise AppError("No cradle by that name.", 404)
    return json.loads(r.read_text(encoding="utf-8"))


def open_file(q):
    name = safe_name(q.get("name") or "")
    rep = report(name)
    what = q.get("what")
    if what == "folder":
        p = HANDS / name
    elif what in ("pla", "petg"):
        p = HANDS / name / rep["files"][what]
    else:
        raise AppError("Unknown file.")
    if not p.exists():
        raise AppError(f"{p.name} is missing: build the cradle again.", 404)
    if sys.platform == "win32":
        os.startfile(p)                                 # noqa: S606 (the user's own file, their default app)
    elif sys.platform == "darwin":
        subprocess.Popen(["open", str(p)])
    else:
        subprocess.Popen(["xdg-open", str(p)])
    return dict(opened=p.name)


# ---------------- the server ----------------
class Handler(BaseHTTPRequestHandler):
    server_version = "FormFit"

    def log_message(self, *args):
        pass

    def send(self, code, body, ctype="application/json"):
        data = json.dumps(body).encode() if isinstance(body, (dict, list)) else body
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def send_file(self, p):
        if not p.is_file() or p.suffix.lower() not in TYPES:
            raise AppError("not found", 404)
        self.send_response(200)
        self.send_header("Content-Type", TYPES[p.suffix.lower()])
        self.send_header("Content-Length", str(p.stat().st_size))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        with open(p, "rb") as f:
            shutil.copyfileobj(f, self.wfile, 1 << 20)

    def body(self):
        n = int(self.headers.get("Content-Length") or 0)
        try:
            return json.loads(self.rfile.read(n) or b"{}")
        except ValueError:
            raise AppError("bad request") from None

    def do_GET(self):
        self.route("GET")

    def do_POST(self):
        self.route("POST")

    def route(self, method):
        u = urlparse(self.path)
        q = {k: v[0] for k, v in parse_qs(u.query).items()}
        path = u.path
        try:
            if method == "GET" and path in ("/", "/index.html"):
                return self.send_file(UI / "index.html")
            if method == "GET" and path.startswith("/ui/"):
                return self.send_file(inside(UI, path[len("/ui/"):]))
            if not path.startswith(("/api/", "/files/")):
                raise AppError("not found", 404)
            key = self.headers.get("X-FormFit-Key") or q.get("k", "")
            if not secrets.compare_digest(key, KEY):
                raise AppError("This page has no key: open FormFit from its own window (FormFit.bat or "
                               "FormFit.command), which opens the page with it.", 403)
            if method == "GET" and path.startswith("/files/"):
                return self.send_file(inside(HANDS, path[len("/files/"):]))
            if method == "GET" and path == "/api/hands":
                return self.send(200, hands())
            if method == "GET" and path == "/api/report":
                return self.send(200, report(q.get("name", "")))
            if method == "GET" and path == "/api/job":
                return self.send(200, JOB.status() if JOB else dict(state="idle"))
            if method == "POST" and path == "/api/upload":
                scan, name = save_upload(q.get("file", "scan.stl"), self.rfile,
                                         int(self.headers.get("Content-Length") or 0))
                return self.send(200, dict(scan=str(scan), name=name))
            if method == "POST" and path == "/api/analyse":
                b = self.body()
                return self.send(200, analyse(scan_path(b.get("scan")), b.get("scale") or None))
            if method == "POST" and path == "/api/build":
                return self.send(200, start_build(self.body()))
            if method == "POST" and path == "/api/open":
                return self.send(200, open_file(self.body()))
            raise AppError("not found", 404)
        except AppError as e:
            self.send(e.code, dict(error=str(e)))
        except (ConnectionError, BrokenPipeError):
            pass
        except Exception as e:                          # noqa: BLE001 (shown on the page instead of a dead request)
            self.send(500, dict(error=f"{type(e).__name__}: {e}"))


def serve(port):
    srv = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv, f"http://127.0.0.1:{srv.server_address[1]}"


def check(scan):
    """Self-test of the server with a real scan (no build: CI builds with formfit.py before this)."""
    srv, base = serve(0)

    def call(path, data=None, raw=None, key=True):
        headers = {"X-FormFit-Key": KEY} if key else {}
        body = raw if raw is not None else None if data is None else json.dumps(data).encode()
        req = urllib.request.Request(base + path, data=body, headers=headers, method="GET" if body is None else "POST")
        with urllib.request.urlopen(req, timeout=600) as r:
            return r.read()

    assert b"FormFit" in call("/", key=False)
    for f in ("app.js", "style.css"):
        call(f"/ui/{f}", key=False)
    try:
        call("/api/hands", key=False)
        sys.exit("check failed: the API answered without the key")
    except urllib.error.HTTPError as e:
        assert e.code == 403, e.code
    data = Path(scan).read_bytes()
    up = json.loads(call(f"/api/upload?file={quote(Path(scan).name)}", raw=data))
    an = json.loads(call("/api/analyse", data=dict(scan=up["scan"])))
    # the same scan as a scanner app's ZIP, next to a file that isn't a mesh
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr(f"export/{Path(scan).name}", data)
        z.writestr("export/notes.txt", "not a mesh")
    upz = json.loads(call("/api/upload?file=export.zip", raw=buf.getvalue()))
    assert Path(upz["scan"]).read_bytes() == data, "the mesh from the ZIP differs"
    built = json.loads(call("/api/hands"))
    for h in built:
        rep = json.loads(call(f"/api/report?name={quote(h['name'])}"))
        missing = [k for k, v in rep["preview"].items() if not (HANDS / h["name"] / v).exists()]
        assert not missing, f"{h['name']}: preview files missing: {missing}"
        call(f"/files/{quote(h['name'])}/{quote(rep['preview']['shell'])}")
    srv.shutdown()
    for u in (up, upz):                             # the test's own copies
        shutil.rmtree(Path(u["scan"]).parent)
    print(f"check: page, key, upload and ZIP ok; {Path(scan).name}: wrist {an['notes']['wrist_width']} mm, "
          f"fingertip drop {an['notes']['fingertip_drop']} mm, suggested side {an['side']}; "
          f"cradles with complete previews: {[h['name'] for h in built]}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--port", type=int, default=0, help="port on 127.0.0.1 (default: any free one)")
    ap.add_argument("--no-browser", action="store_true", help="don't open the page")
    ap.add_argument("--check", metavar="SCAN", help="self-test with this scan, then stop")
    a = ap.parse_args()
    if a.check:
        return check(a.check)
    srv, base = serve(a.port)
    url = f"{base}/?k={KEY}"
    print(f"FormFit is running at {url}\nKeep this window open while you use the page. Close it, or press Ctrl+C, "
          f"to stop FormFit.", flush=True)
    if not a.no_browser:
        webbrowser.open(url)
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        srv.shutdown()


if __name__ == "__main__":
    main()
