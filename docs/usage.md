# Local setup
Python 3.11+:
```sh
python -m venv .venv
source .venv/bin/activate
python -m pip install -e '.[test]'
python -m pytest -q
claude mcp add --scope project --transport stdio -e SPATIAL_MODE=mock spatial -- /absolute/path/to/.venv/bin/spatial-tracking-mcp
```
Call spatial_status and spatial_capture with duration_s=2. Default mock creates local synthetic pose JSONL, never opens camera.
For live capture: grant macOS camera access to the local process as needed; prepare a measured layout and calibrated intrinsics. Use a 7x5 ChArUco board with dictionary DICT_4X4_50 (OpenCV modern pattern, match your printed board) and measured square/marker dimensions. Collect diverse views:
```sh
spatial-charuco-calibrate --images 'calibration/*.png' --output intrinsics.json --calibration-id bench-001 --square-m 0.03 --marker-m 0.022
```
Copy actual intrinsics into a local measured layout configuration, not the synthetic example unchanged. Set SPATIAL_MODE=live, SPATIAL_ALLOW_CAMERA=true, SPATIAL_CONFIG=/absolute/path/layout.local.json, SPATIAL_CLOCK_ID to a unique experiment clock-domain identifier shared with local acquisition, and optionally SPATIAL_CAMERA_INDEX=0 and SPATIAL_OUTPUT_DIR. Call spatial_capture with acknowledge_camera=true. The function returns a local path; use a shared filesystem or explicit export to move logs. Camera I/O may block in the platform driver; the requested recording duration is not a hard process timeout. No streaming or concurrent server-owned sessions yet. Accuracy is not validated.

## Generate boards
`spatial-print-markers --output-dir boards` creates table.svg (IDs 0–3, 40 mm), head.svg (IDs 10–11, 25 mm), charuco.svg (7x5, 30 mm squares, 22 mm markers, 4x4_50), and layout.nominal.json. Print at actual size without fit-to-page; verify both axes and marker side lengths. Keep the head markers rigidly attached together, away from the active probe region. The generated table/head layout origins are their first marker's top-left corners, x right and y down on the sheet, z by right-hand rule. Measure the real board geometry and T_head_probe; do not use the nominal JSON as a live calibration. The calibration board is used separately. Do not use conductive mounting material near the EMI measurement.

## Concurrent pose log
`spatial_capture` optionally accepts a caller-supplied 32-character lowercase hexadecimal `session_id`. JSONL is flushed per accepted frame, allowing local concurrent readers. Existing duration and camera permission gates remain. Mock pose trajectory now varies radius and angle. Live host read timestamps still require independent exposure latency validation; this is not a hardware-synchronized pose stream.
