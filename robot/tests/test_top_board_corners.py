from pathlib import Path
from types import SimpleNamespace
import cv2
import numpy as np
import pytest
from rebot_line_robot.skills.wrist_pick_and_place.top_destination import board_corners


def board_frame():
    with np.load(Path(__file__).parent/'fixtures/top-board-corner-jitter.npz',allow_pickle=False) as d:
        image=np.full((800,1280,3),255,np.uint8);x,y=d['origin_xy'];roi=d['bgr_roi']
        image[y:y+roi.shape[0],x:x+roi.shape[1]]=roi
        return SimpleNamespace(bgr=image),{'reference_board_uv':d['reference_uv']}


def test_small_marker_corner_refinement_uses_the_original_grid_without_intensity_peak_jump():
    frame,reg=board_frame()
    actual=board_corners(frame,reg)
    # Baseline subpixel refinement falsely jumps one corner to 2.576 px.
    assert np.linalg.norm(actual-reg['reference_board_uv'],axis=1).max()<1.6


@pytest.mark.parametrize('dx,dy',[(3,0),(-3,0),(0,3),(0,-3)])
def test_real_board_translation_still_exceeds_the_unchanged_two_pixel_limit(dx,dy):
    frame,reg=board_frame()
    frame.bgr=cv2.warpAffine(frame.bgr,np.array([[1,0,dx],[0,1,dy]],float),(1280,800),borderValue=(255,255,255))
    actual=board_corners(frame,reg)
    assert np.linalg.norm(actual-reg['reference_board_uv'],axis=1).max()>2.
