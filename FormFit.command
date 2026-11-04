#!/bin/bash
# FormFit for macOS: double-click to start. The FormFit page opens in the browser; keep this window open while you use
# it, and close it to stop FormFit.
cd "$(dirname "$0")" || exit 1
export PATH="$HOME/.local/bin:$HOME/.cargo/bin:$PATH"
if ! command -v uv >/dev/null 2>&1; then
  echo "FormFit needs uv, which fetches Python and the libraries it uses. Installing uv..."
  curl -LsSf https://astral.sh/uv/install.sh | sh
fi
if ! command -v uv >/dev/null 2>&1; then
  echo
  echo "uv could not be installed. Follow \"Install\" in README.md, then start FormFit again."
  read -r -p "Press Enter to close this window."
  exit 1
fi
echo "Starting FormFit. The first start downloads Python and the libraries, about 70 MB."
uv run cad/app.py || read -r -p "FormFit stopped with an error (see above). Press Enter to close this window."
