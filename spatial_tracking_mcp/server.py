"""Bounded local MCP sessions, mock by default. No images are persisted."""
import json, os, time, uuid, threading
from pathlib import Path
import cv2
import numpy as np
from mcp.server.fastmcp import FastMCP
from .pose import record
from .vision import Tracker

mcp=FastMCP("Spatial Tracking")
_LOCK=threading.Lock()
_MODE=os.getenv("SPATIAL_MODE","mock")
# Explicit shared clock identifier is required for live cross-service joins.
_CLOCK=os.getenv("SPATIAL_CLOCK_ID") or "local-"+uuid.uuid4().hex
_ROOT=Path(os.getenv("SPATIAL_OUTPUT_DIR","./captures")).resolve()

@mcp.tool()
def spatial_status() -> dict:
    """Report configuration, not camera availability or accuracy."""
    return {"mode":_MODE,"camera_permission_enabled":os.getenv("SPATIAL_ALLOW_CAMERA")=="true",
            "clock_id":_CLOCK,"schema_version":"1.0",
            "backends":["mock","aruco_4x4_50","aruco_5x5_100","apriltag_36h11"],
            "accuracy_validated":False}

@mcp.tool()
def spatial_capture(duration_s:float=2.0, fps_limit:int=20, acknowledge_camera:bool=False, session_id:str|None=None) -> dict:
    """Record a bounded local pose session; only pose metadata, never video."""
    if not np.isfinite(duration_s) or not .1<=duration_s<=30 or not 1<=fps_limit<=30:
        raise ValueError("duration .1–30 s; fps limit 1–30")
    if session_id is not None and (len(session_id)!=32 or any(c not in "0123456789abcdef" for c in session_id)):
        raise ValueError("session_id must be 32 lowercase hex characters")
    if _MODE not in {"mock","live"}:
        raise ValueError("unknown mode")
    if not _LOCK.acquire(blocking=False):
        raise RuntimeError("capture already running")
    cap=None
    try:
        tracker=None
        if _MODE=="live":
            if os.getenv("SPATIAL_ALLOW_CAMERA")!="true" or not acknowledge_camera:
                raise PermissionError("explicit camera permission and acknowledgement required")
            config_path=os.environ["SPATIAL_CONFIG"]
            with open(config_path,encoding="utf8") as f:
                tracker=Tracker(json.load(f))
            if not os.getenv("SPATIAL_CLOCK_ID"):
                raise ValueError("set an explicit shared clock ID for live capture")
            cap=cv2.VideoCapture(int(os.getenv("SPATIAL_CAMERA_INDEX","0")))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH,tracker.image_size[0])
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT,tracker.image_size[1])
            if not cap.isOpened():
                raise RuntimeError("cannot open camera")
        _ROOT.mkdir(parents=True,exist_ok=True)
        session=session_id or uuid.uuid4().hex
        path=_ROOT/(session+".jsonl")
        accepted=rejected=0
        first=last=None
        start=time.monotonic()
        with path.open("x",encoding="utf8") as out:
            while time.monotonic()-start<duration_s:
                a=time.monotonic_ns()
                if cap is None:
                    t=np.eye(4)
                    elapsed=time.monotonic()-start
                    radius=.015+.0015*elapsed
                    angle=elapsed*1.7
                    t[:3,3]=[radius*np.cos(angle),radius*np.sin(angle),.035]
                    err,ids=0.,[]
                    b=time.monotonic_ns()
                else:
                    ok,frame=cap.read()
                    b=time.monotonic_ns()
                    if not ok:
                        rejected+=1
                        break
                    try:
                        t,err,ids=tracker.track(frame)
                    except (ValueError,cv2.error):
                        rejected+=1
                        time.sleep(1/fps_limit)
                        continue
                ts=(a+b)//2
                row=record(t,timestamp_ns=ts,read_start_ns=a,read_end_ns=b,clock_id=_CLOCK,
                           calibration_id=tracker.calibration_id if tracker else "mock",
                           layout_id=tracker.layout_id if tracker else "mock",
                           backend=tracker.backend if tracker else "mock",reprojection_px=err,marker_ids=ids)
                row["session_id"]=session
                out.write(json.dumps(row,allow_nan=False)+"\n")
                out.flush()
                first=ts if first is None else first
                last=ts
                accepted+=1
                time.sleep(max(0,1/fps_limit-(time.monotonic_ns()-a)/1e9))
        return {"session_id":session,"path":str(path),"accepted":accepted,"rejected":rejected,
                "first_timestamp_ns":first,"last_timestamp_ns":last,"clock_id":_CLOCK,
                "mode":_MODE,"valid_for_physical_inversion":False,
                "note":"Host read midpoint is not exposure time; independently validate latency and pose error."}
    finally:
        if cap is not None:
            cap.release()
        _LOCK.release()

def main():
    mcp.run(transport="stdio")

if __name__=="__main__":
    main()
