import numpy as np
import pytest
import cv2
from spatial_tracking_mcp.pose import reference_pose, rigid, record, inverse
from spatial_tracking_mcp.vision import Tracker

def test_transform():
    a=np.eye(4); a[:3,3]=[1,2,3]
    b=a.copy(); b[:3,3]+=[.1,.2,.3]
    c=np.eye(4); c[:3,3]=[.01,0,0]
    out=reference_pose(a,b,c)
    assert np.allclose(out[:3,3],[.11,.2,.3])
    assert np.allclose(inverse(a)@a,np.eye(4))
    with pytest.raises(ValueError):
        rigid(np.zeros((4,4)))

def test_record():
    r=record(np.eye(4),timestamp_ns=5,read_start_ns=4,read_end_ns=6,clock_id="test",
             calibration_id="c",layout_id="l",backend="mock",reprojection_px=0,marker_ids=[])
    assert r["quaternion_xyzw"]==[0.,0.,0.,1.]
    assert r["quality"]["covariance_6x6"] is None

def test_projected_board():
    import json
    from pathlib import Path
    cfg=json.loads((Path(__file__).parents[1]/"examples/layout.example.json").read_text())
    tracker=Tracker(cfg)
    r=np.array([.4,-.25,.1])
    t=np.array([.02,.01,.5])
    obs={}
    for i,p in tracker.table.items():
        q,_=cv2.projectPoints(p,r,t,tracker.k,tracker.d)
        obs[i]=q.reshape(4,2)
    out,err,ids=tracker._fit(tracker.table,obs)
    assert np.allclose(out[:3,3],t,atol=1e-6)
    assert err<1e-5 and len(ids)==2
    with pytest.raises(ValueError):
        tracker._fit(tracker.table,{0:obs[0]})
