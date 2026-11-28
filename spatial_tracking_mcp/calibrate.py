"""Offline ChArUco intrinsics calibration from operator-captured images."""
import argparse, glob, json
from pathlib import Path
import cv2
import numpy as np

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--images",required=True,help="glob of calibration images")
    p.add_argument("--output",required=True)
    p.add_argument("--calibration-id",required=True)
    p.add_argument("--square-m",type=float,required=True)
    p.add_argument("--marker-m",type=float,required=True)
    p.add_argument("--columns",type=int,default=7)
    p.add_argument("--rows",type=int,default=5)
    args=p.parse_args()
    if not 0<args.marker_m<args.square_m or min(args.rows,args.columns)<3:
        p.error("invalid board dimensions")
    dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    board=cv2.aruco.CharucoBoard((args.columns,args.rows),args.square_m,args.marker_m,dictionary)
    detector=cv2.aruco.CharucoDetector(board)
    obj,img=[],[]
    size=None
    for name in sorted(glob.glob(args.images)):
        frame=cv2.imread(name,cv2.IMREAD_GRAYSCALE)
        if frame is None:
            continue
        wh=frame.shape[::-1]
        if size is None: size=wh
        if size!=wh: raise ValueError("mixed image resolutions")
        corners,ids,_,_=detector.detectBoard(frame)
        if ids is None or len(ids)<8: continue
        points=board.getChessboardCorners()[ids.ravel()]
        if np.linalg.matrix_rank(points-points.mean(axis=0))<2: continue
        obj.append(points.astype(np.float32))
        img.append(corners.astype(np.float32))
    if len(obj)<15:
        raise ValueError("at least 15 usable diverse calibration views required")
    rms,k,d,_,_=cv2.calibrateCamera(obj,img,size,None,None)
    data={"calibration_id":args.calibration_id,"camera_matrix":k.tolist(),
          "dist_coeffs":d.ravel().tolist(),"image_size":list(size),
          "calibration_rms_px":float(rms),"views":len(obj),
          "board":{"dictionary":"aruco_4x4_50","columns":args.columns,"rows":args.rows,
                   "square_m":args.square_m,"marker_m":args.marker_m},
          "validation":"independent metric pose validation required"}
    with Path(args.output).open("x",encoding="utf8") as f:
        json.dump(data,f,indent=2,allow_nan=False)
    print(json.dumps(data))
if __name__=="__main__":
    main()
