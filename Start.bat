@echo off
cd /d "%~dp0"
if exist ".venv\Scripts\python.exe" goto ready
where py >nul 2>&1
if errorlevel 1 (
 python -m venv .venv
) else (
 py -3 -m venv .venv
)
if errorlevel 1 goto fail
:ready
".venv\Scripts\python.exe" -c "import cv2, imageio_ffmpeg, tkinter, numpy" 2>nul
if errorlevel 1 (
 ".venv\Scripts\python.exe" -m pip install "opencv-python-headless>=4.10,<5" imageio-ffmpeg numpy
 if errorlevel 1 goto fail
)
".venv\Scripts\python.exe" Focus.py
if not errorlevel 1 exit /b
:fail
echo Please check the errors above. Use Python 3.12 x64 with Tcl/Tk and pip.
pause
