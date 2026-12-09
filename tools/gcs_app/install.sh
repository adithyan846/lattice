#!/bin/sh
# Install "Lattice GCS" as a normal app on Ubuntu / Debian.
#   sh tools/gcs_app/install.sh          (run from the lattice repo folder)
# Afterwards: press the Super (Windows) key, type "Lattice GCS", click it.
# To remove:  sh tools/gcs_app/install.sh --uninstall
set -e
APP_DIR="$HOME/.local/share/lattice-gcs"
DESK="$HOME/.local/share/applications/lattice-gcs.desktop"
ICON="$HOME/.local/share/icons/hicolor/scalable/apps/lattice-gcs.svg"
BIN="$HOME/.local/bin/lattice-gcs"
HERE="$(cd "$(dirname "$0")" && pwd)"

if [ "$1" = "--uninstall" ]; then
    rm -rf "$APP_DIR" "$DESK" "$ICON" "$BIN"
    echo "Lattice GCS removed."
    exit 0
fi

echo "1/4 Checking Python, Tk and pyserial..."
if ! python3 -c "import tkinter" 2>/dev/null; then
    echo "    installing python3-tk (asks for your password)"
    sudo apt-get install -y python3-tk
fi
if ! python3 -c "import serial" 2>/dev/null; then
    echo "    installing pyserial (asks for your password)"
    sudo apt-get install -y python3-serial || pip3 install --user pyserial
fi

echo "2/4 Copying the app..."
mkdir -p "$APP_DIR" "$(dirname "$DESK")" "$(dirname "$ICON")" "$(dirname "$BIN")"
cp "$HERE/../lattice_gcs.py" "$APP_DIR/lattice_gcs.py"
cp "$HERE/lattice-gcs.svg" "$ICON"
cat > "$BIN" <<EOS
#!/bin/sh
exec python3 "$APP_DIR/lattice_gcs.py" "\$@"
EOS
chmod +x "$BIN"

echo "3/4 Adding it to the app menu..."
cat > "$DESK" <<EOS
[Desktop Entry]
Type=Application
Name=Lattice GCS
Comment=Ground station for the ARIES v3 flight controller
Exec=$BIN
Icon=lattice-gcs
Terminal=false
Categories=Development;Electronics;
EOS
command -v update-desktop-database >/dev/null && update-desktop-database "$(dirname "$DESK")" 2>/dev/null || true
if [ -d "$HOME/Desktop" ]; then
    cp "$DESK" "$HOME/Desktop/lattice-gcs.desktop"
    chmod +x "$HOME/Desktop/lattice-gcs.desktop"
    command -v gio >/dev/null && gio set "$HOME/Desktop/lattice-gcs.desktop" metadata::trusted true 2>/dev/null || true
fi

echo "4/4 Serial port permission..."
if id -nG "$USER" | grep -qw dialout; then
    echo "    you are already in the 'dialout' group"
else
    sudo /usr/sbin/usermod -aG dialout "$USER"
    echo "    added you to 'dialout' (lets the app use /dev/ttyUSB0 without sudo)."
    echo "    >>> LOG OUT and log back in once for this to take effect. <<<"
fi

echo
echo "Done. Open it from the app menu: Lattice GCS (or run: lattice-gcs)"
