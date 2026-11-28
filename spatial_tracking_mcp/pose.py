"""Rigid transforms use T_destination_source; lengths in metres."""
import numpy as np

def rigid(t):
    t = np.asarray(t, dtype=float)
    if t.shape != (4,4) or not np.all(np.isfinite(t)):
        raise ValueError("expected finite 4x4 transform")
    r = t[:3,:3]
    if not np.allclose(t[3], [0,0,0,1], atol=1e-8) or not np.allclose(r.T@r,np.eye(3),atol=1e-6) or not np.isclose(np.linalg.det(r),1,atol=1e-6):
        raise ValueError("not a proper rigid transform")
    return t

def inverse(t):
    t=rigid(t)
    out=np.eye(4)
    out[:3,:3]=t[:3,:3].T
    out[:3,3]=-out[:3,:3]@t[:3,3]
    return out

def reference_pose(camera_from_table,camera_from_head,head_from_probe):
    return rigid(inverse(camera_from_table)@rigid(camera_from_head)@rigid(head_from_probe))

def quaternion_xyzw(t):
    import cv2
    r,_=cv2.Rodrigues(rigid(t)[:3,:3])
    r=r.ravel()
    a=np.linalg.norm(r)
    if a<1e-12:
        return [0.,0.,0.,1.]
    return np.r_[r*np.sin(a/2)/a,np.cos(a/2)].tolist()

def record(t, *, timestamp_ns, read_start_ns, read_end_ns, clock_id, calibration_id, layout_id, backend, reprojection_px, marker_ids):
    t=rigid(t)
    if not read_start_ns<=timestamp_ns<=read_end_ns:
        raise ValueError("invalid capture timestamp bracket")
    return {"schema_version":"1.0","clock_id":clock_id,"timestamp_ns":timestamp_ns,
            "read_start_ns":read_start_ns,"read_end_ns":read_end_ns,
            "timestamp_source":"host_read_midpoint_not_exposure",
            "frame_id":"table","child_frame_id":"probe",
            "translation_m":t[:3,3].tolist(),"quaternion_xyzw":quaternion_xyzw(t),
            "T_table_probe":t.tolist(),"calibration_id":calibration_id,"layout_id":layout_id,
            "backend":backend,"quality":{"reprojection_rms_px":reprojection_px,
            "marker_ids":marker_ids,"covariance_6x6":None}}
