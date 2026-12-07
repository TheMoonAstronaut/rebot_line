"""Convert instance-mask pixels into an observed 3D position."""

from dataclasses import dataclass

import cv2
import numpy as np

from .rgbd import RgbdFrame


@dataclass(frozen=True)
class DepthWindow:
    minimum_m: float
    maximum_m: float
    minimum_pixels: int

    def __post_init__(self) -> None:
        if not 0 < self.minimum_m < self.maximum_m < float("inf") or self.minimum_pixels < 1:
            raise ValueError("invalid localization depth range or minimum pixel count")


def locate_mask(
    frame: RgbdFrame, mask: np.ndarray, limits: DepthWindow,
) -> tuple[np.ndarray | None, int]:
    """Return the median sampled surface position and valid pixel count."""
    points = mask_surface_points(frame, mask, limits)
    if len(points) < limits.minimum_pixels:
        return None, len(points)
    return np.median(points, axis=0), len(points)


def mask_surface_points(frame: RgbdFrame, mask: np.ndarray, limits: DepthWindow) -> np.ndarray:
    if mask.dtype != np.bool_ or mask.shape != frame.depth_m.shape:
        raise ValueError("instance mask must match the color-aligned depth grid")
    # Reject the outer mask edge, where aligned depth often mixes foreground and background.
    interior = cv2.erode(mask.astype(np.uint8), np.ones((3, 3), np.uint8), borderType=cv2.BORDER_CONSTANT, borderValue=0)
    z = frame.depth_m
    v, u = np.nonzero(interior & np.isfinite(z) & (z >= limits.minimum_m) & (z <= limits.maximum_m))
    depth = z[v, u]
    k = frame.intrinsics
    return np.column_stack(((u - k[0, 2]) * depth / k[0, 0], (v - k[1, 2]) * depth / k[1, 1], depth))
