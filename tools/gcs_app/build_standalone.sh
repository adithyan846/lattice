#!/bin/sh
# Optional: build ONE self-contained file that runs on another Linux laptop
# without Python installed (for teammates). Build it on the OLDEST Ubuntu
# you need to support; the file works there and on newer versions.
#   sh tools/gcs_app/build_standalone.sh   ->  dist/lattice-gcs
set -e
python3 -m pip install --user pyinstaller pyserial
python3 -m PyInstaller --onefile --windowed --name lattice-gcs \
    --distpath dist --workpath build/pyinstaller --specpath build/pyinstaller \
    tools/lattice_gcs.py
echo "built dist/lattice-gcs  (copy it anywhere and double-click / run it)"
