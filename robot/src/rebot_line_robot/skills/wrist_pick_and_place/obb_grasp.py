"""Generate ordered, mask-supported grasp sections from a 2D oriented box."""

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class ObbSection:
    center_uv: np.ndarray
    opening_uv: np.ndarray
    span_px: float
    mask: np.ndarray
    fraction: float
    alternate_axis: bool

    def describe(self) -> dict:
        return {
            "method": "obb_cross_section", "section_fraction": self.fraction,
            "alternate_axis": self.alternate_axis, "center_uv": self.center_uv.tolist(),
            "opening_uv": self.opening_uv.tolist(), "span_px": self.span_px,
        }

    def pose(self, depth_m: float, k: np.ndarray, insertion_m: float = 0.0):
        point = np.array([(self.center_uv[0] - k[0, 2]) * depth_m / k[0, 0],
                          (self.center_uv[1] - k[1, 2]) * depth_m / k[1, 1], depth_m])
        cross_axis = np.r_[self.opening_uv * self.span_px * depth_m / [k[0, 0], k[1, 1]], 0.0]
        forward = point / np.linalg.norm(point)
        opening = cross_axis - (cross_axis @ forward) * forward
        opening /= np.linalg.norm(opening)
        pose = np.eye(4)
        # reBot tool +X advances and +Y opens the jaws.
        pose[:3, :3] = np.column_stack((forward, opening, np.cross(forward, opening)))
        pose[:3, 3] = point + insertion_m * forward
        return pose, float(np.linalg.norm(cross_axis))


def obb_sections(mask: np.ndarray, fractions=(0.5, 0.35, 0.65), near_square_ratio: float = 0.85,
                 *, alternate_axes: bool = True) -> list[ObbSection]:
    fractions = tuple(dict.fromkeys(float(value) for value in fractions))
    if not fractions or not all(np.isfinite(value) and 0 < value < 1 for value in fractions):
        raise ValueError("OBB section fractions must be finite and strictly between zero and one")
    if not np.isfinite(near_square_ratio) or not 0 < near_square_ratio <= 1:
        raise ValueError("OBB near-square ratio must be finite and within (0, 1]")
    contours, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return []
    contour = max(contours, key=cv2.contourArea)
    corners = cv2.boxPoints(cv2.minAreaRect(contour))
    edges = np.roll(corners, -1, axis=0) - corners
    lengths = np.linalg.norm(edges, axis=1)
    index = int(np.argmin(lengths))
    if lengths[index] <= 1e-6:
        return []
    short = edges[index] / lengths[index]
    axes = [short]
    if alternate_axes and lengths.min() / lengths.max() >= near_square_ratio:
        axes.append(np.array([-short[1], short[0]]))
    # The rectangle and sections must describe the same visible component.
    # Detached segmentation specks must not shift a section outside this OBB.
    component = np.zeros(mask.shape, dtype=np.uint8)
    cv2.drawContours(component, [contour], -1, 1, cv2.FILLED)
    rows, cols = np.nonzero(mask & component.astype(bool))
    center = corners.mean(axis=0)
    relative = np.column_stack((cols, rows)) - center
    sections = []
    for fraction in fractions:
        for alternate, opening in enumerate(axes):
            along_axis = np.array([-opening[1], opening[0]])
            if along_axis[1] < -1e-8 or (abs(along_axis[1]) <= 1e-8 and along_axis[0] < 0):
                opening, along_axis = -opening, -along_axis
            along, across = relative @ along_axis, relative @ opening
            midpoint = float(np.quantile(along, fraction))
            length = float(lengths.max() if not alternate else lengths.min())
            band = None
            for half_width in (np.clip(length * 0.04, 2, 12), np.clip(length * 0.08, 4, 18)):
                candidate = np.abs(along - midpoint) <= half_width
                if candidate.sum() >= 24:
                    band = candidate
                    break
            if band is None:
                continue
            low, high = np.percentile(across[band], [5, 95])
            if high - low < 2:
                continue
            refined = center + midpoint * along_axis + ((low + high) / 2) * opening
            u, v = np.rint(refined).astype(int)
            if not (0 <= v < mask.shape[0] and 0 <= u < mask.shape[1] and mask[v, u]):
                continue  # A bounding-box center in a hole is not a contact candidate.
            if any(np.linalg.norm(section.center_uv - refined) < 1 and
                   abs(section.opening_uv @ opening) > 0.999 for section in sections):
                continue
            section_mask = np.zeros_like(mask, dtype=bool)
            section_mask[rows[band], cols[band]] = True
            sections.append(ObbSection(refined, opening, float(high - low), section_mask,
                                       fraction, bool(alternate)))
    return sections
