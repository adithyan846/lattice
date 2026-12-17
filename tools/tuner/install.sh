#!/bin/sh
# Install "Lattice PID Tuner" as a normal app on Ubuntu / Debian.
#   sh tools/tuner/install.sh            (run from the lattice repo folder)
# Afterwards: press the Super (Windows) key, type "Lattice PID Tuner", click it.
# The launcher runs the app straight from this repo, so a git pull updates it.
# To remove:  sh tools/tuner/install.sh --uninstall
set -e
DESK="$HOME/.local/share/applications/lattice-tuner.desktop"
ICON="$HOME/.local/share/icons/hicolor/scalable/apps/lattice-tuner.svg"
BIN="$HOME/.local/bin/lattice-tuner"
HERE="$(cd "$(dirname "$0")" && pwd)"

if [ "$1" = "--uninstall" ]; then
    rm -f "$DESK" "$ICON" "$BIN" "$HOME/Desktop/lattice-tuner.desktop"
    echo "Lattice PID Tuner removed (the repo files are untouched)."
    exit 0
fi

echo "1/4 Checking Python packages (PyQt6, pyqtgraph, numpy, pyserial)..."
for mod in PyQt6 pyqtgraph numpy serial; do
    if ! python3 -c "import $mod" 2>/dev/null; then
        pkg=$mod; [ "$mod" = serial ] && pkg=pyserial
        echo "    installing $pkg"
        pip3 install --user "$pkg"
    fi
done

echo "2/4 Adding the launcher..."
mkdir -p "$(dirname "$DESK")" "$(dirname "$ICON")" "$(dirname "$BIN")"
cp "$HERE/lattice-tuner.svg" "$ICON"
cat > "$BIN" <<EOS
#!/bin/sh
exec python3 "$HERE/lattice_tuner.py" "\$@"
EOS
chmod +x "$BIN"

echo "3/4 Adding it to the app menu..."
cat > "$DESK" <<EOS
[Desktop Entry]
Type=Application
Name=Lattice PID Tuner
Comment=Live PID tuning for the ARIES v3 flight controller
Exec=$BIN
Icon=lattice-tuner
Terminal=false
Categories=Development;Electronics;
EOS
command -v update-desktop-database >/dev/null && update-desktop-database "$(dirname "$DESK")" 2>/dev/null || true
if [ -d "$HOME/Desktop" ]; then
    cp "$DESK" "$HOME/Desktop/lattice-tuner.desktop"
    chmod +x "$HOME/Desktop/lattice-tuner.desktop"
    command -v gio >/dev/null && gio set "$HOME/Desktop/lattice-tuner.desktop" metadata::trusted true 2>/dev/null || true
fi

echo "4/4 Serial port permission..."
if id -nG "$USER" | grep -qw dialout; then
    echo "    you are already in the 'dialout' group"
else
    sudo /usr/sbin/usermod -aG dialout "$USER"
    echo "    added you to 'dialout' (lets the app open /dev/ttyUSB* without sudo)."
    echo "    >>> LOG OUT and log back in once for this to take effect. <<<"
fi

echo
echo "Done. Open it from the app menu: Lattice PID Tuner (or run: lattice-tuner)"
