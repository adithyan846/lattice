@echo off
REM Build lattice-gcs.exe on a Windows PC (Python 3 from python.org installed).
REM Run from the lattice repo folder:  tools\gcs_app\build_windows.bat
py -m pip install pyinstaller pyserial
py -m PyInstaller --onefile --windowed --name lattice-gcs --distpath dist --workpath build\pyinstaller --specpath build\pyinstaller tools\lattice_gcs.py
echo Built dist\lattice-gcs.exe
pause
