#!/usr/bin/env bash
# Installs Castor for the current user: a private Python environment,
# a `castor` command and a desktop menu entry.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
PREFIX="${XDG_DATA_HOME:-$HOME/.local/share}/castor"
BIN="$HOME/.local/bin"

if ! command -v python3 >/dev/null; then
  echo "python3 is required (sudo apt install python3 python3-venv)"; exit 1
fi
python3 -m venv "$PREFIX/venv" || { echo "Install python3-venv: sudo apt install python3-venv"; exit 1; }
"$PREFIX/venv/bin/pip" install --upgrade pip >/dev/null
"$PREFIX/venv/bin/pip" install "$HERE"

mkdir -p "$BIN" "$HOME/.local/share/applications" "$HOME/.local/share/icons/hicolor/scalable/apps"
ln -sf "$PREFIX/venv/bin/castor" "$BIN/castor"
cp "$HERE/packaging/castor.desktop" "$HOME/.local/share/applications/castor.desktop"
sed -i "s|^Exec=castor|Exec=$BIN/castor|" "$HOME/.local/share/applications/castor.desktop"
cp "$HERE/packaging/castor.svg" "$HOME/.local/share/icons/hicolor/scalable/apps/castor.svg"
command -v update-desktop-database >/dev/null && update-desktop-database "$HOME/.local/share/applications" || true

# serial ports (radios, receivers) need the dialout group
if ! id -nG | grep -qw dialout; then
  echo "Tip: to use serial ports run:  sudo usermod -aG dialout $USER   (then log out/in)"
fi
echo "Installed.  Start 'Castor NTRIP Caster' from the applications menu, or run: castor"
