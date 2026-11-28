import cv2
import numpy as np
import pytest
from spatial_tracking_mcp.markers import marker_sheet, charuco_sheet

def test_metric_sheet():
    svg,layout=marker_sheet("aruco_4x4_50",[(0,20,20,40),(1,100,20,40)])
    assert 'width="210mm"' in svg
    assert np.allclose(np.array(layout["0"][1])-layout["0"][0],[.04,0,0])
    assert 'width="297mm"' in charuco_sheet()

def test_invalid_layout():
    with pytest.raises(ValueError):
        marker_sheet("aruco_4x4_50",[(0,20,20,40),(0,100,20,40)])
    with pytest.raises(ValueError):
        marker_sheet("aruco_4x4_50",[(0,20,20,40),(1,45,20,40)])

def test_marker_dictionary_decodes():
    d=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    m=cv2.aruco.generateImageMarker(d,10,120)
    padded=cv2.copyMakeBorder(m,30,30,30,30,cv2.BORDER_CONSTANT,value=255)
    _,ids,_=cv2.aruco.ArucoDetector(d).detectMarkers(padded)
    assert ids is not None and ids.ravel().tolist()==[10]
