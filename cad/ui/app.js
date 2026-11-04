// FormFit page. It talks to cad/app.py on this computer; the 3D view loads three.js from a CDN the first time.
const $ = (sel) => document.querySelector(sel);
const $$ = (sel) => [...document.querySelectorAll(sel)];
const KEY = new URLSearchParams(location.search).get('k') || '';
const SCAN_TYPES = ['stl', 'obj', 'ply', 'glb', 'zip'];

const el = {
  earlierBox: $('#earlier-box'), earlier: $('#earlier'), nokey: $('#nokey'),
  cardSettings: $('#card-settings'), cardBuild: $('#card-build'), cardResult: $('#card-result'),
  drop: $('#drop'), file: $('#file'), scanStatus: $('#scan-status'), facts: $('#scan-facts'),
  sideHint: $('#side-hint'), name: $('#name'), measure: $('#measure'), wrist: $('#wrist'),
  forearmField: $('#forearm-field'), forearm: $('#forearm'),
  build: $('#build'), steps: $('#steps'), buildStatus: $('#build-status'), logBox: $('#log-box'), log: $('#log'),
  resultName: $('#result-name'), checks: $('#checks'), openStatus: $('#open-status'),
  stage: $('#stage'), viewerEmpty: $('#viewer-empty'), viewerLoading: $('#viewer-loading'), viewerBar: $('#viewer-bar'),
  viewerTip: $('#viewer-tip'), angle: $('#angle'), angleOut: $('#angle-out'),
};

const state = {
  scan: null,         // {scan, name}: the dropped scan, as the server saved it
  analysis: null,     // {notes, real_forearm, side}: what the generator reads from it
  side: null,
  hands: [],          // built cradles, newest first
  job: null,          // the build the server runs, if any
  stepAt: [],         // seconds into the build at which each step started (as this page saw it)
  replaced: false,    // the running build writes over a cradle of the same name
  cradle: null,       // report of the cradle on show
  drops: 0,           // scans dropped so far
};

// ---------------- talking to the server ----------------
class ApiError extends Error {
  constructor(message, status) { super(message); this.status = status; }
}

async function api(path, { json, body, raw = false } = {}) {
  const headers = { 'X-FormFit-Key': KEY };
  if (json !== undefined) {
    headers['Content-Type'] = 'application/json';
    body = JSON.stringify(json);
  }
  let r;
  try {
    r = await fetch(path, { method: body === undefined ? 'GET' : 'POST', headers, body });
  } catch {
    throw new ApiError('FormFit is not running any more. Start it again with FormFit.bat (Windows) or ' +
                       'FormFit.command (macOS).', 0);
  }
  if (!r.ok) {
    let msg = `${r.status} ${r.statusText}`;
    try { msg = (await r.json()).error || msg; } catch { /* not JSON */ }
    if (r.status === 403) showNoKey(msg);
    throw new ApiError(msg, r.status);
  }
  return raw ? r : r.json();
}

function showNoKey(msg) {
  if (msg) el.nokey.textContent = msg;
  el.nokey.hidden = false;
}

// the status lines are read out by screen readers: touch them only when they change
function status(box, text, kind = '') {
  const cls = 'status' + (kind ? ` ${kind}` : '');
  if (box.textContent === (text || '') && box.className === cls) return;
  box.hidden = !text;
  box.className = cls;
  box.textContent = text || '';
}

const safeName = (s) => s.replace(/[^A-Za-z0-9_-]+/g, '_').replace(/^_+|_+$/g, '').slice(0, 60);
const mb = (n) => (n >= 1e6 ? `${(n / 1e6).toFixed(1)} MB` : `${Math.max(1, Math.round(n / 1e3))} kB`);
const clock = (s) => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`;
const sentence = (s) => s.charAt(0).toUpperCase() + s.slice(1);
const jobRunning = () => !!state.job && state.job.state === 'running';

// ---------------- 1: the scan ----------------
async function useFile(file) {
  if (!file) return;
  const ext = file.name.split('.').pop().toLowerCase();
  if (!SCAN_TYPES.includes(ext)) {
    status(el.scanStatus, `${file.name} is not a scan: drop an STL, OBJ, PLY or GLB file, or the ZIP your scanner ` +
                          'app exported.', 'error');
    return;
  }
  const token = ++state.drops;                    // a scan dropped meanwhile wins
  state.scan = state.analysis = null;
  el.facts.hidden = true;
  updateForm();
  status(el.scanStatus, `Copying ${file.name} (${mb(file.size)})…`, 'busy');
  let scan, analysis;
  try {
    scan = await api(`/api/upload?file=${encodeURIComponent(file.name)}`, { body: file });
    if (token !== state.drops) return;
    status(el.scanStatus, `Reading ${file.name}… a few seconds`, 'busy');
    analysis = await api('/api/analyse', { json: { scan: scan.scan } });
  } catch (e) {
    if (token !== state.drops) return;
    status(el.scanStatus, e.message, 'error');
    updateForm();
    return;
  }
  if (token !== state.drops) return;
  Object.assign(state, { scan, analysis });
  status(el.scanStatus, '');
  showFacts(file.name);
  el.name.value = state.scan.name;
  el.wrist.value = el.forearm.value = '';
  el.wrist.placeholder = `${state.analysis.notes.wrist_width} on the scan`;
  pickSide(state.analysis.side);
  updateForm();
}

function showFacts(fileName) {
  const { notes: n, real_forearm: real } = state.analysis;
  const units = { 1: 'millimetres', 10: 'centimetres', 1000: 'metres' }[n.unit_scale] || `×${n.unit_scale} to mm`;
  const forearm = real ? `${n.forearm_on_scan} mm on the scan`
    : n.forearm_on_scan >= 10 ? `${n.forearm_on_scan} mm on the scan: the cradle models the rest`
      : 'not on the scan: the cradle models it';
  const rows = [['File', fileName], ['Units', units], ['Wrist', `${n.wrist_width} mm wide, ${n.wrist_depth} mm deep`],
                ['Hand', `${n.hand_length} mm from the wrist to the fingertips`], ['Forearm', forearm]];
  el.facts.replaceChildren(...rows.flatMap(([k, v]) => [tag('dt', k), tag('dd', v)]));
  for (const w of n.warnings || []) el.facts.append(tag('dt', 'Note'), tag('dd', sentence(w)));
  el.facts.hidden = false;
  // a scan without its own forearm: the tape measure helps the model fit
  el.forearmField.hidden = real;
  el.forearmField.classList.toggle('hl', !real);
  if (!real) el.measure.open = true;
}

function tag(name, text, cls) {
  const e = document.createElement(name);
  if (text !== undefined) e.textContent = text;
  if (cls) e.className = cls;
  return e;
}

// ---------------- 2: settings ----------------
function pickSide(side) {
  state.side = side;
  for (const b of $$('#side button')) {
    b.classList.toggle('on', b.dataset.side === side);
    b.setAttribute('aria-pressed', String(b.dataset.side === side));
  }
  sideHint();
  updateForm();
}

function sideHint() {
  const a = state.analysis;
  const h = el.sideHint;
  h.className = 'hint';
  if (!a) {
    h.textContent = 'Drop a scan first.';
  } else if (!a.side) {
    h.textContent = state.side ? 'The fingers in the scan are too straight to tell the hand from them.'
      : 'Pick the hand: the fingers in the scan are too straight to tell it from them.';
  } else if (state.side === a.side) {
    h.textContent = `The fingers curl like a ${a.side} hand's, so the scan looks like one. Change it if it isn't.`;
    h.classList.add('ok');
  } else {
    h.textContent = `The fingers in the scan curl like a ${a.side} hand's. Built as a ${state.side} hand, the cradle ` +
                    'would fit the back of the hand instead of the palm.';
    h.classList.add('warn');
  }
}

function updateForm() {
  const ready = !!state.analysis;
  el.cardSettings.classList.toggle('dim', !ready);
  el.cardBuild.classList.toggle('dim', !ready && !jobRunning());
  el.build.disabled = !ready || !state.side || jobRunning();
  el.build.textContent = jobRunning() ? 'Building…' : 'Build the cradle';
}

// ---------------- 3: build ----------------
async function startBuild() {
  const name = safeName(el.name.value) || state.scan.name;
  state.replaced = state.hands.some((h) => h.name === name);
  if (state.replaced && !confirm(`There is a cradle called “${name}” already. Build over it?`)) return;
  el.name.value = name;
  try {
    state.stepAt = [0];
    setJob(await api('/api/build', { json: { scan: state.scan.scan, side: state.side, name, wrist: el.wrist.value,
                                              forearm: el.forearmField.hidden ? '' : el.forearm.value } }));
  } catch (e) {
    status(el.buildStatus, e.message, 'error');
    return;
  }
  poll();
}

async function poll() {
  while (jobRunning()) {
    await new Promise((r) => setTimeout(r, 1000));
    try {
      setJob(await api('/api/job'));
    } catch (e) {
      status(el.buildStatus, e.message, 'error');
      return;
    }
  }
}

function setJob(job) {
  const was = state.job && state.job.state;
  state.job = job;
  if (!job || job.state === 'idle') return;
  // when each step started, as far as this page saw it (null: it was already under way when the page opened)
  for (let i = state.stepAt.length; i <= job.step; i++) state.stepAt[i] = job.seconds;
  const at = state.stepAt;
  el.steps.replaceChildren(...job.steps.map((label, i) => {
    const li = tag('li');
    const done = i < job.step || job.state === 'done';
    li.className = done ? 'done' : i !== job.step ? '' : job.state === 'failed' ? 'failed' : 'active';
    let t = '';
    if (done && at[i] != null && at[i + 1] != null) t = clock(at[i + 1] - at[i]);
    else if (!done && i === job.step && job.state === 'running' && at[i] != null) t = clock(job.seconds - at[i]);
    li.append(tag('span', undefined, 'ic'), tag('span', label), tag('span', t, 't'));
    return li;
  }));
  el.steps.hidden = false;
  const atEnd = el.log.scrollTop + el.log.clientHeight >= el.log.scrollHeight - 4;
  el.log.textContent = job.log.join('\n');
  if (atEnd) el.log.scrollTop = el.log.scrollHeight;
  el.logBox.hidden = false;
  if (job.state === 'running') {
    status(el.buildStatus, `Building “${job.name}”. That takes about 2 minutes; the page can stay open in the ` +
                           'background.', 'busy');
  } else if (job.state === 'done') {
    status(el.buildStatus, `“${job.name}” is built (${clock(job.seconds)}).`);
    if (was === 'running') finished(job.name);
  } else {
    const last = [...job.log].reverse().find((l) => l.trim() && !/^\s*(File |Traceback|\^)/.test(l)) || 'no output';
    const why = last.trim().replace(/^\w+(Error|Exception): /, '').replace(/[.:]$/, '');
    status(el.buildStatus, `The build stopped: ${why}. The details below show where.`, 'error');
    el.logBox.open = true;
  }
  updateForm();
}

async function finished(name) {
  await refreshHands();
  await showCradle(name, state.replaced);
}

// ---------------- 4: the result ----------------
async function refreshHands() {
  try {
    state.hands = await api('/api/hands');
  } catch {
    return;
  }
  el.earlier.replaceChildren(...state.hands.map((h) => {
    const o = tag('option', `${h.name} (${h.side}, ${h.built})`);
    o.value = h.name;
    return o;
  }));
  el.earlierBox.hidden = !state.hands.length;
}

async function showCradle(name, replaced = false) {
  let rep;
  try {
    rep = await api(`/api/report?name=${encodeURIComponent(name)}`);
  } catch (e) {
    status(el.openStatus, e.message, 'error');
    return;
  }
  state.cradle = rep;
  el.earlier.value = rep.name;
  el.resultName.textContent = `${rep.name}, ${rep.side} hand`;
  const n = rep.scan_notes || {};
  const items = [];
  if (rep.collisions === 'none') items.push(['ok', 'The mount and the paddle clear the cradle at every joint angle from ' +
                                                  '−45° to +45°.']);
  else if (rep.collisions) items.push(['warn', `Parts hit the cradle (angle, part, mm³): ${rep.collisions}`]);
  items.push(['ok', `Hand strap: ${rep.checks.strap}.`]);
  const fingers = rep.checks.fingers.replace(/^fingers: /, '').replace(/ deg\b/g, '°').replace(/ \(x [-\d.]+\)/, '')
    .replace(/(^|\s)-(\d)/g, '$1−$2');
  items.push([/^they clear/.test(fingers) ? 'ok' : 'info', `Fingers: ${fingers}.`]);
  items.push(['info', `Scale check: the scan's wrist is ${n.wrist_width} mm wide at its narrowest point. A caliper ` +
                      'across the real wrist should read the same within 1 mm. If it doesn\'t, enter that width under ' +
                      'Measurements and build again.']);
  for (const w of n.warnings || []) items.push(['warn', sentence(w.replace('Check --side', 'Check which hand the scan is.'))]);
  el.checks.replaceChildren(...items.map(([cls, text]) => tag('li', text, cls)));
  status(el.openStatus, replaced ? 'If Bambu Studio still shows the old project, close it without saving and open ' +
                                   'the new one.' : '', replaced ? 'warn' : '');
  el.cardResult.hidden = false;
  view.show(rep);
}

async function openFile(what) {
  const buttons = $$('[data-open]');
  buttons.forEach((b) => { b.disabled = true; });
  try {
    const r = await api('/api/open', { json: { name: state.cradle.name, what } });
    status(el.openStatus, what === 'folder' ? `Opened the folder of “${state.cradle.name}”.`
      : `Opened ${r.opened} with the app set for 3MF files (Bambu Studio, if it is yours).`);
  } catch (e) {
    status(el.openStatus, e.message, 'error');
  } finally {
    setTimeout(() => buttons.forEach((b) => { b.disabled = false; }), 1500);
  }
}

// ---------------- the 3D view ----------------
const COLORS = { hand: 0xc9b8a8, shell: 0x4a7ba6, liner: 0x3a3d42, mount: 0xa9adb3, ring: 0xa9adb3, cap: 0xa9adb3,
                 ring_cradle: 0xa9adb3, knob: 0xc8963e, screws: 0xc8963e, paddle: 0x5a6068 };
const GROUP = { hand: 'hand', shell: 'cradle', liner: 'cradle' };          // everything else: mount and paddle
const TURNS = ['mount', 'ring', 'cap', 'screws', 'paddle'];                // turn with the joint; the knob doesn't
const HERO = [0.55, -1, 0.5];                                              // from the fingertips' thumb side, above

const view = {
  lib: null, renderer: null, scene: null, camera: null, controls: null, groups: null, joint: null, rep: null,
  token: 0, queued: false,

  async init() {
    if (this.lib) return this.lib;
    let lib;
    try {
      const [THREE, { GLTFLoader }, { OrbitControls }] = await Promise.all([
        import('three'), import('three/addons/loaders/GLTFLoader.js'), import('three/addons/controls/OrbitControls.js')]);
      lib = { THREE, loader: new GLTFLoader(), OrbitControls };
    } catch {
      throw new Error('The 3D view could not load its viewer (three.js) from the internet. The cradle is built all ' +
                      'the same: open the print files below.');
    }
    const { THREE, OrbitControls } = lib;
    try {
      this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    } catch {
      throw new Error('This browser has no 3D graphics (WebGL) turned on. The cradle is built all the same: open the ' +
                      'print files below.');
    }
    this.lib = lib;
    this.renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    el.stage.append(this.renderer.domElement);
    this.scene = new THREE.Scene();
    this.camera = new THREE.PerspectiveCamera(32, 1, 1, 5000);
    this.camera.up.set(0, 0, 1);
    const sky = new THREE.HemisphereLight(0xffffff, 0x9aa0a8, 1.4);
    sky.position.set(0, 0, 1);                                      // z is up here
    this.scene.add(sky);
    const head = new THREE.DirectionalLight(0xffffff, 2.2);        // a headlight, a little above and left
    head.position.set(-0.4, 0.6, 0);
    head.target.position.set(0, 0, -2);
    this.camera.add(head, head.target);
    this.scene.add(this.camera);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.addEventListener('change', () => this.render());
    this.renderer.domElement.addEventListener('dblclick', () => this.frame());
    new ResizeObserver(() => this.resize()).observe(el.stage);
    this.resize();
    return this.lib;
  },

  resize() {
    if (!this.renderer) return;
    const w = el.stage.clientWidth, h = el.stage.clientHeight;
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / Math.max(h, 1);
    this.camera.updateProjectionMatrix();
    this.render();
  },

  // one drawing per screen frame, however many changes come in meanwhile (a drag sends more events than that)
  render() {
    if (!this.renderer || this.queued) return;
    this.queued = true;
    requestAnimationFrame(() => {
      this.queued = false;
      this.renderer.render(this.scene, this.camera);
    });
  },

  async show(rep) {
    const token = ++this.token;
    el.viewerEmpty.hidden = true;
    el.viewerLoading.hidden = false;
    el.viewerLoading.textContent = 'Loading the 3D view…';
    let lib;
    try {
      lib = await this.init();
    } catch (e) {
      el.viewerLoading.hidden = true;
      el.viewerEmpty.hidden = false;
      el.viewerEmpty.querySelector('p').textContent = e.message;
      return;
    }
    const { THREE, loader } = lib;
    const entries = Object.entries(rep.preview || {});
    const meshes = {};
    let done = 0;
    try {
      if (!entries.length) throw new Error('this cradle has no preview files. Build it again.');
      await Promise.all(entries.map(async ([part, rel]) => {
        const r = await api(`/files/${encodeURIComponent(rep.name)}/${rel.split('/').map(encodeURIComponent).join('/')}`,
                            { raw: true });
        const buf = await r.arrayBuffer();
        const gltf = await new Promise((ok, fail) => loader.parse(buf, '', ok, fail));
        let geo = null;
        gltf.scene.updateMatrixWorld(true);
        gltf.scene.traverse((o) => {
          if (!o.isMesh) return;
          if (!geo) geo = o.geometry.applyMatrix4(o.matrixWorld);
          o.material.dispose();
        });
        if (!geo) throw new Error(`${rel} holds no mesh`);
        const mat = new THREE.MeshStandardMaterial({
          color: COLORS[part] ?? 0x999999, roughness: 0.6, metalness: part === 'knob' || part === 'screws' ? 0.15 : 0,
          side: part === 'hand' ? THREE.DoubleSide : THREE.FrontSide });     // a scan is open at the forearm
        meshes[part] = new THREE.Mesh(geo, mat);
        meshes[part].name = part;
        if (token === this.token) el.viewerLoading.textContent = `Loading the 3D view… ${++done} of ${entries.length}`;
      }));
    } catch (e) {
      if (token !== this.token) return;
      this.clear();
      this.render();
      el.viewerLoading.hidden = el.viewerBar.hidden = el.viewerTip.hidden = true;
      el.viewerEmpty.hidden = false;
      el.viewerEmpty.querySelector('p').textContent = `The 3D view could not load: ${e.message}`;
      return;
    }
    if (token !== this.token) return;       // another cradle was picked meanwhile
    this.clear();
    const groups = { hand: new THREE.Group(), cradle: new THREE.Group(), mount: new THREE.Group() };
    const [px, py] = rep.pivot;
    const joint = new THREE.Group();
    joint.position.set(px, py, 0);
    groups.mount.add(joint);
    for (const [part, mesh] of Object.entries(meshes)) {
      if (TURNS.includes(part)) {
        mesh.position.set(-px, -py, 0);
        joint.add(mesh);
      } else {
        groups[GROUP[part] || 'mount'].add(mesh);
      }
    }
    Object.values(groups).forEach((g) => this.scene.add(g));
    Object.assign(this, { groups, joint, rep });
    for (const box of $$('[data-show]')) groups[box.dataset.show].visible = box.checked;
    this.setAngle(Number(el.angle.value));
    el.viewerLoading.hidden = true;
    el.viewerBar.hidden = el.viewerTip.hidden = false;
    this.frame();
  },

  clear() {
    if (!this.groups) return;
    for (const g of Object.values(this.groups)) {
      g.traverse((o) => {
        if (o.isMesh) { o.geometry.dispose(); o.material.dispose(); }
      });
      this.scene.remove(g);
    }
    this.groups = this.joint = null;
  },

  // the camera on everything but the paddle (it reaches far beyond the rest), from the thumb's side, as close as fits
  // it all in the view
  frame() {
    if (!this.groups) return;
    const { THREE } = this.lib;
    const V = THREE.Vector3;
    const pts = [];
    for (const g of Object.values(this.groups)) {
      g.updateMatrixWorld(true);
      g.traverse((o) => {
        if (!o.isMesh || o.name === 'paddle') return;
        const pos = o.geometry.attributes.position;
        for (let i = 0, step = Math.max(1, Math.floor(pos.count / 6000)); i < pos.count; i += step) {
          pts.push(new V().fromBufferAttribute(pos, i).applyMatrix4(o.matrixWorld));
        }
      });
    }
    if (!pts.length) return;
    const back = new V(HERO[0], this.rep.side === 'right' ? -HERO[1] : HERO[1], HERO[2]).normalize();
    const right = new V(0, 0, 1).cross(back).normalize();
    const up = back.clone().cross(right);
    // the target: the middle of the points as the view sees them, then the distance at which every point fits
    const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
    for (const p of pts) {
      [p.dot(right), p.dot(up), p.dot(back)].forEach((v, i) => { lo[i] = Math.min(lo[i], v); hi[i] = Math.max(hi[i], v); });
    }
    const mid = lo.map((v, i) => (v + hi[i]) / 2);
    const target = right.clone().multiplyScalar(mid[0]).addScaledVector(up, mid[1]).addScaledVector(back, mid[2]);
    // the band between the tip on top and the bar at the bottom is what stays free to look at
    const H = Math.max(el.stage.clientHeight, 1);
    const top = el.viewerTip.hidden ? 0 : el.viewerTip.offsetTop + el.viewerTip.offsetHeight;
    const bottom = el.viewerBar.hidden ? 0 : H - el.viewerBar.offsetTop;
    const tanFull = Math.tan(THREE.MathUtils.degToRad(this.camera.fov / 2));
    const tanV = tanFull * Math.max(0.3, (H - top - bottom) / H) * 0.94;
    const tanH = tanFull * this.camera.aspect * 0.94;
    let dist = 0;
    for (const p of pts) {
      const d = p.clone().sub(target);
      dist = Math.max(dist, d.dot(back) + Math.max(Math.abs(d.dot(right)) / tanH, Math.abs(d.dot(up)) / tanV));
    }
    // centre the cradle in that band: the camera moves down as far as the band's middle lies above the view's middle
    const shift = ((bottom - top) / 2) / (H / 2) * tanFull * dist;
    target.addScaledVector(up, -shift);
    this.camera.position.copy(target).addScaledVector(back, dist);
    this.camera.near = dist / 50;
    this.camera.far = dist * 20;
    this.camera.updateProjectionMatrix();
    this.controls.target.copy(target);
    this.controls.update();
    this.render();
  },

  // + turns the paddle toward the little finger. The right hand's parts are mirrored copies: they turn the other way
  setAngle(deg) {
    el.angleOut.textContent = `${deg > 0 ? '+' : deg < 0 ? '−' : ''}${Math.abs(deg)}°`;
    if (!this.joint) return;
    this.joint.rotation.z = (this.rep.side === 'right' ? -1 : 1) * deg * Math.PI / 180;
    this.render();
  },

  setVisible(group, on) {
    if (!this.groups) return;
    this.groups[group].visible = on;
    this.render();
  },
};

// ---------------- wiring ----------------
function wire() {
  el.file.addEventListener('change', () => { useFile(el.file.files[0]); el.file.value = ''; });
  el.drop.tabIndex = 0;
  el.drop.addEventListener('keydown', (e) => {
    if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); el.file.click(); }
  });
  // a scan dropped anywhere on the page counts; the drop zone lights up while one is dragged over the window
  let depth = 0;
  const hasFiles = (e) => [...(e.dataTransfer?.types || [])].includes('Files');
  window.addEventListener('dragenter', (e) => {
    if (!hasFiles(e)) return;
    depth++;
    el.drop.classList.add('over');
  });
  window.addEventListener('dragleave', (e) => {
    if (hasFiles(e) && --depth <= 0) { depth = 0; el.drop.classList.remove('over'); }
  });
  window.addEventListener('dragover', (e) => { if (hasFiles(e)) e.preventDefault(); });
  window.addEventListener('drop', (e) => {
    if (!hasFiles(e)) return;
    e.preventDefault();
    depth = 0;
    el.drop.classList.remove('over');
    if (KEY) useFile(e.dataTransfer.files[0]);
  });
  for (const b of $$('#side button')) b.addEventListener('click', () => pickSide(b.dataset.side));
  el.build.addEventListener('click', startBuild);
  for (const b of $$('[data-open]')) b.addEventListener('click', () => openFile(b.dataset.open));
  el.earlier.addEventListener('change', () => showCradle(el.earlier.value));
  el.angle.addEventListener('input', () => view.setAngle(Number(el.angle.value)));
  for (const box of $$('[data-show]')) box.addEventListener('change', () => view.setVisible(box.dataset.show, box.checked));
}

async function start() {
  wire();
  pickSide(null);
  if (!KEY) {
    showNoKey();
    $('#card-scan').classList.add('dim');
    el.file.disabled = true;
    return;
  }
  await refreshHands();
  try {
    const job = await api('/api/job');
    if (job.state === 'running') {
      state.stepAt = Array(job.step + 1).fill(null);
      setJob(job);
      el.cardBuild.classList.remove('dim');
      poll();
    }
  } catch { /* shown by api() */ }
  if (state.hands.length) showCradle(state.hands[0].name);
}

start();
