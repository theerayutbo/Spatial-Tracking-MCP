# Spatial Tracking MCP — architecture
Data Fabric: local camera acquisition and mock; OpenCV ArUco and AprilTag dictionaries through one detector (not native AprilTag 3). ChArUco intrinsic calibration is an offline CLI. Future adapters: native AprilTag, ARKit/ARCore, encoder, motion capture. No native SLAM backend yet.

Ontology: table, head, probe and camera frames; T_destination_source maps points from source to destination. T_table_probe = inverse(T_camera_table) @ T_camera_head @ T_head_probe. Corner order follows detected top-left, top-right, bottom-right, bottom-left in marker canonical coordinates. Measure marker corners and head-to-probe transform physically; use distinct IDs. Example config is synthetic and cannot be used as calibrated intrinsics. ChArUco board calibrates intrinsics; a measured multi-marker board defines the table frame. Mount on nonconductive rigid material. Optional noncoplanar head layout can reduce planar ambiguity.

Intelligence: bounded local pose session with JSONL outputs, reprojection error, marker IDs and rejected frame count. No invented covariance: null until estimated from independent calibration. The timestamp is host monotonic read midpoint; camera buffering/exposure latency is not measured. Explicit shared clock ID must represent the same monotonic domain/session; never join different hosts by label alone. Avoid joining across restarts. Physical MPT use requires independent camera latency, spatial error and transform validation. No raw images are saved. Mock default, explicit permission plus per-call acknowledgement for live camera.

## Validation gates
1. Print actual marker board at measured scale; calibrate at actual capture resolution with diverse tilted views and held-out views.
2. Validate known translations and angles, including edges of FOV; report bias, repeatability and percentile errors against a reference ruler/stage.
3. Characterize timestamp offset/jitter with a common observable event; slow scans until motion-induced error fits budget.
4. Reject occluded, ambiguous, high-residual or stale poses. Reprojection RMS is not a guarantee of metric accuracy.
5. PRISM consumes pose logs and performs numerical inversion only after its field/pose gates pass. Keep sensor geometry, current calibration and acquisition independent.
