FOCUS MACRO 2.0  |  Locked Mode

Stabilize handheld macro footage of a resting ladybird. The body should stay
still, though the legs and antennae can move. The app locks position, rotation
and scale to the first frame.

Getting started
Extract all files to a writable folder on Windows. Double-click Start.bat.
We recommend 64-bit Python 3.12 with pip and Tcl/Tk. The first run downloads
dependencies into a local .venv folder. You can then work offline.
If you already use Focus Macro 2.0, you can copy just the English Focus.py
and README.txt into a copy of your existing folder and reuse Start.bat.

Stabilizing a clip
1. Click Open MP4. Choose a clip with a sharp first frame and the entire
   shell in view. Trim any blurry footage at the start.
2. Check the green box. Auto Select looks for an orange or red shell first,
   then uses contrast and motion. To adjust the selection, drag a new box
   tightly around the shell. Center the crosshair on the shell. Include
   several distinct spots inside the yellow oval. Exclude legs and antennae.
3. Click Analyze and Export. The preview shows the original footage with
   green tracking points and a white center marker. Click Stop to reselect
   the shell if tracking drifts. The markers do not appear in the export.
4. Check the original and output dimensions and percentage of pixels retained.
   Confirm the crop and save the stabilized MP4 under a new name.

How it works
The app compares each frame with the first using optical flow, RANSAC and
ECC image alignment. It interpolates up to three consecutive missing poses
if tracking recovers. Longer gaps or loss at the end stop processing.
A fixed crop preserves the original aspect ratio of the frame (width
to height) while avoiding black borders. Trim large jolts to retain more pixels.
Resampling cannot restore lost focus. Reflections or changes in perspective
can disrupt tracking. If the insect turns, the background may rotate.

Video and audio
For best results use constant-frame-rate SDR footage with square pixels.
The output is H.264 MP4 with the first audio track converted to AAC if present.
Variable-frame-rate clips use the average frame rate and may lose audio sync.
HDR, subtitles, extra audio tracks and camera metadata are not preserved.
Keep your original footage.
