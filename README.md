# vam-controller

Static web pages for the Zhang Lab VAM printer (Wintech PRO4500 / TI DLPC350 projector, ESP32 + TMC2209 rotation stage).
No build step: plain HTML + JS, served with GitHub Pages (https://clutch08.github.io/vam-controller/). Chrome or Edge.

| file | what |
|---|---|
| `print.html` | **Print page**: projector window, pattern/video mode, UV LED, stage, vial geometry calibration (live-adjustable alignment pattern), STL → sinogram slicer, sinogram viewer, angle-locked printing, print log |
| `calibration.html` | Gray sweep, cure-depth exposures, manual patterns (editable while projected), run log |
| `slicer.js` | STL parsing, fit inside the vial cylinder, voxelization on the projector pixel grid, projections + ramp filter on the GPU (WebGL2), `.npz` export/import |
| `dlpc350.js` | WebHID control of the DLPC350: LED, read-back, video mode, video-port pattern mode (912 × 1140, 8-bit, VSYNC) |
| `stage.js` | Web Serial driver for the stage firmware (VAMCTL-2.x): run/stop/move, ~100 Hz position stream |
| `firmware/` | ESP32 stage firmware v2 (USB serial + original Bluetooth contract) and the v1 backup |

## Printing in short
1. System Settings → Displays → LCr 4500 → **912 × 1140** (pattern mode). Open the print page, open the projector window, fullscreen.
2. Connect projector USB → **Pattern mode**. Connect the stage.
3. Section 4: project the alignment pattern and match it to the vial (inner walls, axis, printable height). Stored per output size.
4. Section 5: load an STL. Default size = real size, shrunk only if it does not fit the 9.5 mm vial (minus margin). Slice.
5. Section 6: check the sinogram. Section 7: speed, exposure time T, PRINT. Frames follow the measured stage angle at every projector frame.

## Geometry and sinogram conventions
- Pattern mode: one column = vial inner Ø ÷ vial width in columns; one row = half a column (DLP4500 diamond array); odd rows offset by ½ column.
- Sinogram `.npz`: `array` float32 `(nR, nTheta, nZ)` in 0..1 (vamtoolbox / `vamcal` layout), `angles` in degrees, `meta` strings
  (`dx_mm`, `dz_mm`, axis column, top row, filter, ...). Loads with `numpy.load`.
- Projections: parallel beam, no absorption correction; optional Ram-Lak ramp filter with negatives set to 0; scaled so the maximum is 255 × gain.
