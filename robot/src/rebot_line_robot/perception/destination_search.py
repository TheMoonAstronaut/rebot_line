"""Optional local RGB search for a missed, operator-selected top destination."""

import cv2
import numpy as np

from .yolo import Detection


def detect_with_destination_search(detector, image, settings, *, detections=None):
    region = settings.get("destination_region") or {}
    search = region.get("local_search")
    if search is None:
        return (detector.detect(image) if detections is None else detections), {"status": "not_configured"}
    roi = np.asarray(region["roi_normalized_xyxy"], dtype=float)
    fraction = float(region["minimum_mask_fraction_inside"])
    padding = search.get("padding_pixels")
    scale = search.get("upsample_factor")
    if (roi.shape != (4,) or not np.isfinite(roi).all() or np.any(roi < 0) or np.any(roi > 1)
            or not (roi[0] < roi[2] and roi[1] < roi[3]) or not 0 < fraction <= 1
            or type(padding) is not int or not 0 <= padding <= 128
            or type(scale) is not int or not 1 <= scale <= 4):
        raise ValueError("destination local search requires a valid ROI, padding 0–128 and scale 1–4")
    height, width = image.shape[:2]
    bounds = roi * [width, height, width, height]

    def eligible(detection):
        if detection.label != region["label"]:
            return False
        v, u = np.nonzero(detection.mask)
        return bool(len(u) and np.mean((u >= bounds[0]) & (u <= bounds[2])
                                      & (v >= bounds[1]) & (v <= bounds[3])) >= fraction)

    if detections is None:
        detections = detector.detect(image)
    if region.get("restrict_to_roi", False):
        detections = [d for d in detections if d.label != region["label"] or eligible(d)]
    primary_count = sum(eligible(d) for d in detections)
    if primary_count:
        return detections, {"status": "primary_candidates_preserved", "primary_candidates": primary_count}
    x1, y1 = np.maximum(np.floor(bounds[:2]).astype(int) - padding, [0, 0])
    x2, y2 = np.minimum(np.ceil(bounds[2:]).astype(int) + padding, [width, height])
    crop = image[y1:y2, x1:x2]
    enlarged = cv2.resize(crop, (crop.shape[1] * scale, crop.shape[0] * scale), interpolation=cv2.INTER_LINEAR)
    additions = []
    clipped = 0
    for detection in detector.detect(enlarged):
        if detection.label != region["label"]:
            continue
        mask = detection.mask
        if mask.shape != enlarged.shape[:2]:
            raise ValueError("local destination mask does not match the cropped image")
        if mask[0].any() or mask[-1].any() or mask[:, 0].any() or mask[:, -1].any():
            clipped += 1
            continue
        full_mask = np.zeros((height, width), dtype=bool)
        # One original RGB-D pixel covers several enlarged segmentation
        # pixels. Preserve any foreground support instead of arbitrarily
        # sampling its top-left subpixel and underestimating the silhouette.
        full_mask[y1:y2, x1:x2] = cv2.resize(mask.astype(np.float32), (x2 - x1, y2 - y1),
                                          interpolation=cv2.INTER_AREA) > 0.
        v, u = np.nonzero(full_mask)
        if not len(u):
            continue
        mapped = Detection(detection.label, detection.confidence,
                           (float(u.min()), float(v.min()), float(u.max() + 1), float(v.max() + 1)),
                           full_mask)
        if eligible(mapped):
            additions.append(mapped)
    return [*detections, *additions], {
        "status": "local_candidates" if additions else "no_local_candidate",
        "primary_candidates": 0, "local_candidates": len(additions), "clipped_candidates_rejected": clipped,
        "crop_xyxy": [int(x1), int(y1), int(x2), int(y2)], "upsample_factor": scale,
        "confidence_policy": "same_detector_and_thresholds_as_full_image",
        "mask_restore_policy": "any_foreground_subpixel_on_original_grid",
    }


def detect_with_target_search(detector, image, settings, target, *, detections=None):
    """Same-threshold crop retry only when the full wrist frame has no target."""
    if detections is None:
        detections = detector.detect(image)
    region = settings.get('target_search')
    if region is None:
        return detections, {'status': 'not_configured'}
    count = sum(d.label == target for d in detections)
    if count:
        return detections, {'status': 'primary_targets_preserved', 'primary_candidates': count}
    regions = [region['roi_normalized_xyxy'], *region.get('alternate_regions', [])]
    additions, reports = [], []
    for roi in regions:
        found, report = detect_with_destination_search(detector, image,
            {'destination_region': {**region, 'roi_normalized_xyxy': roi, 'label': target}},
            detections=detections)
        reports.append(report)
        for candidate in found[len(detections):]:
            duplicate = next((i for i, old in enumerate(additions)
                if np.count_nonzero(old.mask & candidate.mask) /
                   max(1, np.count_nonzero(old.mask | candidate.mask)) >= .8), None)
            if duplicate is None:
                additions.append(candidate)
            elif candidate.confidence > additions[duplicate].confidence:
                additions[duplicate] = candidate
    if len(reports) == 1:
        return [*detections, *additions], reports[0]
    return [*detections, *additions], {'status': 'local_candidates' if additions else 'no_local_candidate',
        'local_candidates': len(additions), 'regions': reports,
        'confidence_policy': 'same_detector_and_thresholds_as_full_image'}
