"""Generate metric SVG marker sheets and nominal layout; no camera access."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from .vision import DICTIONARIES


def _rect(x,y,w,h,color="black"):
    return f'<rect x="{x:.6f}" y="{y:.6f}" width="{w:.6f}" height="{h:.6f}" fill="{color}"/>'


def _svg(w,h,body):
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}mm" height="{h}mm" '
            f'viewBox="0 0 {w} {h}" shape-rendering="crispEdges">\n'
            + _rect(0,0,w,h,"white") + "\n" + "\n".join(body) + "\n</svg>\n")


def _raster_rects(img,x,y,w,h):
    """Compress consecutive black pixels into exact vector row runs."""
    img=np.asarray(img)
    if img.ndim!=2 or not np.all((img==0)|(img==255)):
        raise ValueError("expected binary image")
    rows,cols=img.shape
    out=[]
    for j,row in enumerate(img):
        black=np.r_[False,row==0,False].astype(int)
        edges=np.flatnonzero(np.diff(black))
        for a,b in zip(edges[::2],edges[1::2]):
            out.append(_rect(x+a*w/cols,y+j*h/rows,(b-a)*w/cols,h/rows))
    return out


def marker_sheet(dictionary, markers, *, width_mm=210, height_mm=297):
    """markers: (id, x_mm, y_mm, side_mm), in canonical top-left order."""
    d=cv2.aruco.getPredefinedDictionary(DICTIONARIES[dictionary])
    body=[]
    layout={}
    boxes=[]
    for mid,x,y,side in markers:
        if type(mid) is not int or not 0<=mid<len(d.bytesList) or str(mid) in layout:
            raise ValueError("invalid or duplicate marker id")
        quiet=side/(d.markerSize+2)
        if not all(np.isfinite([x,y,side])) or side<=0 or x-quiet<0 or y-quiet<0 or x+side+quiet>width_mm or y+side+quiet>height_mm-15:
            raise ValueError("marker outside page or quiet zone")
        box=(x-quiet,y-quiet,x+side+quiet,y+side+quiet)
        if any(box[0]<b[2] and b[0]<box[2] and box[1]<b[3] and b[1]<box[3] for b in boxes):
            raise ValueError("overlapping marker quiet zones")
        boxes.append(box)
        img=cv2.aruco.generateImageMarker(d,mid,d.markerSize+2)
        body.extend(_raster_rects(img,x,y,side,side))
        layout[str(mid)]=[[a/1000,b/1000,0] for a,b in (
            (x,y),(x+side,y),(x+side,y+side),(x,y+side))]
    # 100 mm scale bar; check both axes and individual markers after printing.
    body.extend([_rect(10,height_mm-10,100,.3),_rect(10,height_mm-12,.3,4),
                 _rect(109.7,height_mm-12,.3,4)])
    return _svg(width_mm,height_mm,body),layout


def charuco_sheet():
    """7 x 5 squares, 30 mm square, 22 mm marker, landscape A4."""
    dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    board=cv2.aruco.CharucoBoard((7,5),.030,.022,dictionary)
    # 10 pixels/mm; no margin in the board image, separate page margin.
    img=board.generateImage((2100,1500),marginSize=0,borderBits=1)
    # Image generation should be binary; preserve exact square geometry.
    body=_raster_rects(img,43.5,20,210,150)
    body.extend([_rect(43.5,190,100,.3),_rect(43.5,188,.3,4),
                 _rect(143.2,188,.3,4)])
    return _svg(297,210,body)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output-dir",required=True)
    p.add_argument("--dictionary",choices=sorted(DICTIONARIES),default="aruco_4x4_50")
    args=p.parse_args()
    out=Path(args.output_dir)
    out.mkdir(parents=True,exist_ok=False)
    table,table_layout=marker_sheet(args.dictionary,[(0,25,25,40),(1,145,25,40),
        (2,25,205,40),(3,145,205,40)])
    head,head_layout=marker_sheet(args.dictionary,[(10,20,20,25),(11,60,20,25)])
    # Translate nominal board coordinates to each board's first corner.
    for layout in (table_layout,head_layout):
        origin=np.array(next(iter(layout.values()))[0])
        for k in layout:
            layout[k]=(np.array(layout[k])-origin).tolist()
    for name,svg in (("table.svg",table),("head.svg",head),("charuco.svg",charuco_sheet())):
        (out/name).write_text(svg,encoding="utf8")
    layout={"dictionary":args.dictionary,"layout_id":"nominal-print-only",
            "table_markers":table_layout,"head_markers":head_layout,
            "T_head_probe":None,"calibration_id":None,
            "note":"Measure printed corners and rigid head-to-probe transform before use."}
    (out/"layout.nominal.json").write_text(json.dumps(layout,indent=2),encoding="utf8")
    print(f"Created nominal printable boards in {out}; print at actual size, measure before use.")


if __name__=="__main__":
    main()
