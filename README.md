# Spatial Tracking MCP

Reusable optical pose tracking for PRISM, laboratory instrumentation and robotics. **v0.1.0 research prototype; hardware accuracy not yet validated.**

- OpenCV ArUco and AprilTag dictionaries, multi-marker rigid board pose estimation.
- ChArUco intrinsic calibration CLI.
- Table-relative probe transform, position (metres), quaternion (xyzw), monotonic timestamps and reprojection quality.
- Bounded JSONL capture sessions; mock default; no camera access without explicit live permission.
- No fabricated uncertainty values: covariance remains null until validated.
- Future backends: native AprilTag 3, ARKit/ARCore, encoders and motion capture.

See [architecture](docs/architecture.md), [local setup](docs/usage.md), and [example layout](examples/layout.example.json). Example intrinsics and offsets are placeholders.

```sh
python -m pip install -e '.[test]'
python -m pytest -q
spatial-tracking-mcp
```

The MCP uses stdio. Register it in Claude Code as documented; the mock mode needs no camera. The camera-read timestamp is not the hardware exposure timestamp. Validate pose, latency, marker layout and clock alignment before scientific use. No images are stored by the capture service.

## Printable marker boards
Run `spatial-print-markers --output-dir boards` to generate metric A4 SVG sheets for table, probe head and ChArUco calibration, plus nominal geometry JSON. Print at 100%, measure scale and actual marker corners, and record the rigid head-to-probe offset independently. Generated nominal geometry is not a calibration.

### Ready-to-print downloads (default DICT_4X4_50)
- [Table board, 4 × 40 mm markers](boards/table.svg)
- [Probe head board, 2 × 25 mm markers](boards/head.svg)
- [ChArUco camera calibration board, 7 × 5 squares, 30 mm square / 22 mm marker](boards/charuco.svg)
- [Nominal layout JSON](boards/layout.nominal.json)

Print at actual size (100%) on A4, without fit-to-page. The ChArUco sheet is landscape; the table and probe sheets are portrait. Measure the 100 mm scale bar and individual marker/square dimensions. Preserve rigid relative positions on each board, and remove the calibration board from the tracking scene because its dictionary IDs overlap. Nominal layout has no measured head-to-probe transform or camera calibration; do not use it unchanged in live mode. Rendered local PDF equivalents were checked with OpenCV for all expected marker IDs and 24 ChArUco corners; this is not physical print or camera validation.
