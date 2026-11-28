"""Marker boards in a common dictionary; no camera ownership here."""
import cv2
import numpy as np
from .pose import rigid, reference_pose

DICTIONARIES={"aruco_4x4_50":cv2.aruco.DICT_4X4_50,
              "aruco_5x5_100":cv2.aruco.DICT_5X5_100,
              "apriltag_36h11":cv2.aruco.DICT_APRILTAG_36h11}

def _layout(mapping):
    out={}
    for key,val in mapping.items():
        idx=int(key)
        p=np.asarray(val,dtype=float)
        if p.shape!=(4,3) or not np.isfinite(p).all():
            raise ValueError("marker corners must be four finite 3D points")
        if np.linalg.matrix_rank(p-p.mean(axis=0))!=2:
            raise ValueError("marker must be planar and nondegenerate")
        out[idx]=p
    if not out:
        raise ValueError("empty marker board")
    return out

class Tracker:
    def __init__(self, config):
        self.k=np.asarray(config["camera_matrix"],float)
        self.d=np.asarray(config["dist_coeffs"],float)
        self.image_size=tuple(config["image_size"])
        if self.k.shape!=(3,3) or not np.isfinite(self.k).all() or min(self.k[0,0],self.k[1,1])<=0 or not np.isfinite(self.d).all():
            raise ValueError("invalid intrinsics")
        self.table=_layout(config["table_markers"])
        self.head=_layout(config["head_markers"])
        if self.table.keys() & self.head.keys():
            raise ValueError("table/head marker IDs must differ")
        self.offset=rigid(config["T_head_probe"])
        self.calibration_id=config["calibration_id"]
        self.layout_id=config["layout_id"]
        self.backend=config["dictionary"]
        self.max_error=float(config.get("max_reprojection_px",1.5))
        self.min_markers=int(config.get("min_markers_per_board",2))
        if not np.isfinite(self.max_error) or self.max_error<=0 or self.min_markers<1:
            raise ValueError("invalid quality settings")
        params=cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector=cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(DICTIONARIES[self.backend]),params)

    def _fit(self,layout,observed):
        ids=sorted(layout.keys() & observed.keys())
        if len(ids)<self.min_markers:
            raise ValueError("insufficient visible markers")
        p=np.concatenate([layout[i] for i in ids])
        q=np.concatenate([observed[i] for i in ids])
        # Planar targets can yield two plausible poses: reject near ties.
        planar=np.linalg.matrix_rank(p-p.mean(axis=0),tol=1e-8)==2
        if planar:
            n,rs,ts,_=cv2.solvePnPGeneric(p,q,self.k,self.d,flags=cv2.SOLVEPNP_IPPE)
            candidates=zip(rs,ts) if n else []
        else:
            ok,r,t=cv2.solvePnP(p,q,self.k,self.d,flags=cv2.SOLVEPNP_ITERATIVE)
            candidates=[(r,t)] if ok else []
        scored=[]
        for r,t in candidates:
            R,_=cv2.Rodrigues(r)
            if np.min((p@R.T+t.reshape(3))[:,2])<=0:
                continue
            proj,_=cv2.projectPoints(p,r,t,self.k,self.d)
            error=float(np.sqrt(np.mean(np.sum((proj.reshape(-1,2)-q)**2,axis=1))))
            transform=np.eye(4)
            transform[:3,:3]=R
            transform[:3,3]=t.reshape(3)
            scored.append((error,transform))
        scored.sort(key=lambda s:s[0])
        if not scored or scored[0][0]>self.max_error:
            raise ValueError("pose fit rejected")
        if len(scored)>1 and scored[1][0]-scored[0][0]<.15:
            a,b=scored[0][1],scored[1][1]
            if np.linalg.norm(a[:3,3]-b[:3,3])>.0005 or np.linalg.norm(a[:3,:3]-b[:3,:3])>.02:
                raise ValueError("ambiguous planar pose")
        return scored[0][1],scored[0][0],ids

    def track(self,frame):
        if (frame.shape[1],frame.shape[0])!=self.image_size:
            raise ValueError("frame resolution differs from calibration")
        gray=cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY) if frame.ndim==3 else frame
        corners,ids,_=self.detector.detectMarkers(gray)
        if ids is None:
            raise ValueError("no markers")
        if len(set(ids.ravel()))!=len(ids):
            raise ValueError("duplicate visible marker IDs")
        obs={int(i):c.reshape(4,2).astype(float) for i,c in zip(ids.ravel(),corners)}
        table,e1,i1=self._fit(self.table,obs)
        head,e2,i2=self._fit(self.head,obs)
        return reference_pose(table,head,self.offset),max(e1,e2),i1+i2
