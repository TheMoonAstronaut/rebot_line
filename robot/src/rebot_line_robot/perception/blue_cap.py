"""Find a unique opaque blue bottle cap in registered RGB-D."""

import cv2
import numpy as np


# Adjacent blue cap and label pixels in the recorded release pair are joined
# in color across a >10 mm depth step. The cap stays intact from 0.5 to 10 mm.
_CAP_NEIGHBOR_DEPTH_STEP_M = .003


def _cap_components(depth, rows, cols):
    """Yield indices of cap-sized 8-connected surfaces in optical depth."""
    if not rows.size:
        return
    y, x = int(rows.min()), int(cols.min())
    crop = np.ascontiguousarray(depth[y:rows.max()+1, x:cols.max()+1], dtype=np.float32)
    rows, cols = rows - y, cols - x
    point_indices = np.full(crop.shape, -1, np.int32)
    point_indices[rows, cols] = np.arange(len(rows))
    # OpenCV requires a one-pixel border. Mask-only floating-range fill
    # compares each neighbor to the adjoining depth, allowing a sloping face.
    blocked = np.pad((point_indices < 0).astype(np.uint8), 1, constant_values=1)
    filled = 2
    flags = 8 | cv2.FLOODFILL_MASK_ONLY | (filled << 8)
    for row, col in zip(rows.tolist(), cols.tolist()):
        if blocked[row+1, col+1]:
            continue
        area, _, _, (left, top, width, height) = cv2.floodFill(
            crop, blocked, (col, row), 0, _CAP_NEIGHBOR_DEPTH_STEP_M,
            _CAP_NEIGHBOR_DEPTH_STEP_M, flags,
        )
        region = blocked[top+1:top+height+1, left+1:left+width+1]
        member = region == filled
        region[member] = 1
        if area >= 120 and min(width, height) >= .55 * max(width, height):
            yield point_indices[top:top+height, left:left+width][member]


def find_blue_cap(sample, expected, *, mask=None, height_band_m=.055, return_face=False):
    object_mask = mask
    frame = sample.frame
    hsv = cv2.cvtColor(frame.bgr, cv2.COLOR_BGR2HSV)
    mask = (hsv[:,:,0]>=90)&(hsv[:,:,0]<=130)&(hsv[:,:,1]>=100)&(hsv[:,:,2]>=120)
    if object_mask is not None:
        mask &= object_mask
    rows,cols = np.nonzero(mask & np.isfinite(frame.depth_m) & (frame.depth_m>.07) & (frame.depth_m<.65))
    k = frame.intrinsics
    z = frame.depth_m[rows,cols]
    optical = np.c_[(cols-k[0,2])*z/k[0,0],(rows-k[1,2])*z/k[1,1],z]
    pose = sample.base_from_optical
    world = optical @ pose[:3,:3].T + pose[:3,3]
    near = (np.abs(world[:,2]-expected[2])<height_band_m)&(np.linalg.norm(world[:,:2]-expected[:2],axis=1)<.075)
    nearby_world = world[near]
    candidates=[]
    for component in _cap_components(frame.depth_m, rows[near], cols[near]):
        pts = nearby_world[component]
        upper=np.percentile(pts[:,2],95)
        face=pts[(pts[:,2]>=upper-.008)&(pts[:,2]<=upper+.002)]
        if len(face)<120:
            continue
        lo,hi=np.percentile(face[:,:2],[5,95],axis=0)
        if np.min(hi-lo)>=.015 and np.max(hi-lo)<=.045:
            center = np.r_[(lo+hi)/2, np.median(face[:,2])]
            design = np.c_[face[:, :2] - center[:2], np.ones(len(face))]
            slopes = np.linalg.lstsq(design, face[:, 2], rcond=None)[0][:2]
            tilt = float(np.rad2deg(np.arctan(np.linalg.norm(slopes))))
            diagnostics = {"neighbor_depth_step_m": _CAP_NEIGHBOR_DEPTH_STEP_M, "base_tilt_deg": tilt,
                           "surface_pixels": len(pts), "face_pixels": len(face),
                           "face_span_xy_m": (hi-lo).tolist()}
            candidates.append((center, diagnostics, face))
    if len(candidates)!=1:
        raise ValueError("opaque cap face missing or ambiguous")
    actual, diagnostics, face = candidates[0]
    return (actual, diagnostics, face) if return_face else (actual, diagnostics)
