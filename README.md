# Focus Macro 2.0

Keep a resting ladybird centred in handheld macro footage. Focus Macro tracks the spots on the shell to correct horizontal and vertical movement, rotation and changes in scale. It runs locally on Windows.

**[Download Focus Macro 2.0 for Windows](https://github.com/carsonlaouk/Focus-Macro/raw/refs/heads/main/Focus_Macro_v2_EN.zip)** · [Detailed instructions](README.txt)

## Get started

1. Install [Python for Windows](https://www.python.org/downloads/windows/). We recommend Python 3.12 (64-bit) with pip, Tcl/Tk and the Python launcher.
2. Extract the ZIP to a writable folder. Double-click **Start.bat**. The first launch needs internet access to install OpenCV, NumPy and imageio-ffmpeg in a local virtual environment.
3. Select **Open MP4**. Start with a sharp frame that shows the whole shell.
4. Check the green box. Drag to redraw it if needed. Place the crosshair at the centre of the shell and keep several spots inside the yellow oval. Leave moving legs and antennae outside.
5. Select **Analyze and Export**. Watch the tracking markers, check the output dimensions, then save a new MP4. The markers only appear in the preview.

## What to expect

The app uses the first frame as its reference. If the insect turns, the background will rotate with the correction. Strong reflections, rapid movement and soft focus can break tracking.

A single crop keeps the original frame proportions and avoids blank borders. One large jolt can shrink the crop for the entire clip. Trim that section first if the preview reports too much resolution loss.

Use constant-frame-rate SDR footage with square pixels for best results. Output is H.264 with the first audio track converted to AAC when present. Keep your original footage.

## Feedback

Please include your Windows and Python versions, frame dimensions, frame rate and any error message when opening an issue. Remove private file paths from screenshots.
