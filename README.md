# vam-controller

Static web pages for driving the Zhang Lab VAM printer (Wintech PRO4500 / DLPC350 projector).
No build step: plain HTML + JS. Served with GitHub Pages; also works opened as a local file.

## calibration.html
- **Projector window**: a second window (`?view=output`) on the projector, fullscreen, containing only a
  canvas. Gray is drawn as exact `rgb(v,v,v)`: no CSS filter, no smoothing, no scaling (1 canvas px = 1 output px).
- **UV LED over USB (WebHID)**: connects to the DLPC350 vendor HID collection (VID 0x0451, PID 0x6401,
  usage page 0xFF00) and sends the same 64-byte command packets as the lab's `dlp.py`. UV = LED slot 1 ("red").
  Optional gating: LED on at the countdown, off when the run ends.
- **Exposure mode** (cure depth): full field / rectangle / cylinder band, gray level, queue of T values,
  arm, 3-2-1 countdown, then pattern for T. On-time is measured from frame timestamps in the projector window.
- **Gray sweep** (power meter): level list, hold, black gap; shows the `l g<N>` label for the logger.
- **Run log**: CSV with timestamp, projector_id, led_setting, mode, gray, pattern, T_set_s, T_measured_s, LAP_pct,
  batch, notes, then diagnostic columns (status, LED readback, frames, frame gaps, canvas readback, ...).
- **Projector monitor**: shows on the laptop what the page is drawing on the projector.

Requires Chrome or Edge. Set the projector display to 100 % scaling (pixel ratio 1).
