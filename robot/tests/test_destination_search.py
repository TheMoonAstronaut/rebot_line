import numpy as np
import pytest

from rebot_line_robot.perception.destination_search import detect_with_destination_search, detect_with_target_search
from rebot_line_robot.perception.yolo import Detection


SETTINGS = {"destination_region": {
    "label": "paper", "roi_normalized_xyxy": [.25, .25, .75, .75],
    "minimum_mask_fraction_inside": .9,
    "local_search": {"padding_pixels": 20, "upsample_factor": 2},
}}


def detection(shape, box, label="paper", confidence=.7):
    mask = np.zeros(shape, dtype=bool)
    x1, y1, x2, y2 = box
    mask[y1:y2, x1:x2] = True
    return Detection(label, confidence, box, mask)


class Detector:
    def __init__(self, *replies):
        self.replies = iter(replies)
        self.inputs = []

    def detect(self, image):
        self.inputs.append(image.copy())
        return next(self.replies)


def test_local_mask_returns_to_original_pixel_grid_and_preserves_other_objects():
    bottle = detection((240, 320), (260, 50, 300, 100), "bottle")
    local = detection((320, 400), (120, 100, 200, 180), confidence=.83)
    detector = Detector([bottle], [local])
    objects, report = detect_with_destination_search(detector, np.zeros((240, 320, 3), np.uint8), SETTINGS)
    assert objects[0] is bottle
    assert objects[1].confidence == .83
    assert objects[1].bbox_xyxy == (120, 90, 160, 130)
    expected = np.zeros((240, 320), bool)
    expected[90:130, 120:160] = True
    assert np.array_equal(objects[1].mask, expected)
    assert report["crop_xyxy"] == [60, 40, 260, 200]
    assert detector.inputs[1].shape == (320, 400, 3)


@pytest.mark.parametrize("count", [1, 2])
def test_primary_candidates_including_ambiguity_are_not_replaced(count):
    primary = [detection((240, 320), (100 + i * 50, 90, 130 + i * 50, 130)) for i in range(count)]
    detector = Detector(primary)
    result, report = detect_with_destination_search(detector, np.zeros((240, 320, 3), np.uint8), SETTINGS)
    assert result is primary
    assert len(detector.inputs) == 1
    assert report["primary_candidates"] == count


def test_phone_outside_roi_and_crop_clipped_paper_cannot_be_destinations():
    phone = detection((320, 400), (100, 4, 160, 20))  # full-image y42..50, outside ROI
    clipped = detection((320, 400), (0, 100, 200, 180))
    bottle = detection((320, 400), (120, 100, 200, 180), "bottle")
    detector = Detector([], [phone, clipped, bottle])
    result, report = detect_with_destination_search(detector, np.zeros((240, 320, 3), np.uint8), SETTINGS)
    assert result == []
    assert report["clipped_candidates_rejected"] == 1


def test_restricted_destination_discards_full_image_false_positive_and_retries_crop():
    wrong_area = detection((240, 320), (10, 10, 45, 45))
    bottle = detection((240, 320), (20, 50, 55, 90), "bottle")
    local = detection((320, 400), (120, 100, 200, 180))
    settings = {"destination_region": {**SETTINGS["destination_region"], "restrict_to_roi": True}}
    result, report = detect_with_destination_search(
        Detector([wrong_area, bottle], [local]), np.zeros((240, 320, 3), np.uint8), settings,
    )
    assert result[0] is bottle
    assert len(result) == 2
    assert result[1].bbox_xyxy == (120, 90, 160, 130)
    assert report["status"] == "local_candidates"


def test_multiple_local_candidates_remain_ambiguous():
    local = [detection((320, 400), box) for box in [(80, 100, 140, 180), (200, 100, 260, 180)]]
    result, report = detect_with_destination_search(Detector([], local), np.zeros((240, 320, 3), np.uint8), SETTINGS)
    assert len(result) == report["local_candidates"] == 2


@pytest.mark.parametrize("settings", [{}, {"destination_region": None}])
def test_without_configuration_detector_is_used_once(settings):
    detector = Detector([])
    _, report = detect_with_destination_search(detector, np.zeros((240, 320, 3), np.uint8), settings)
    assert report["status"] == "not_configured"
    assert len(detector.inputs) == 1


@pytest.mark.parametrize("padding,scale", [(-1, 2), (129, 2), (20, 0), (20, 5), (20, True), (20, 2.5)])
def test_invalid_search_config_is_rejected_before_inference(padding, scale):
    region = {**SETTINGS["destination_region"], "local_search": {"padding_pixels": padding, "upsample_factor": scale}}
    detector = Detector()
    with pytest.raises(ValueError):
        detect_with_destination_search(detector, np.zeros((240, 320, 3), np.uint8), {"destination_region": region})
    assert not detector.inputs


@pytest.mark.parametrize('count', [1, 2])
def test_target_search_preserves_primary_objects_even_outside_search_roi(count):
    primary = [detection((240, 320), (5 + i * 30, 5, 20 + i * 30, 20), 'bottle') for i in range(count)]
    detector = Detector()
    result, report = detect_with_target_search(detector, np.zeros((240, 320, 3), np.uint8),
        {'target_search': SETTINGS['destination_region']}, 'bottle', detections=primary)
    assert result is primary
    assert report['primary_candidates'] == count
    assert not detector.inputs


def test_target_crop_uses_existing_full_frame_results_and_maps_mask_back():
    paper = detection((240, 320), (5, 5, 20, 20))
    local = detection((320, 400), (120, 100, 200, 180), label='bottle', confidence=.83)
    detector = Detector([local])
    result, report = detect_with_target_search(detector, np.zeros((240, 320, 3), np.uint8),
        {'target_search': SETTINGS['destination_region']}, 'bottle', detections=[paper])
    assert result[0] is paper
    assert result[1].bbox_xyxy == (120, 90, 160, 130)
    assert result[1].confidence == .83
    assert result[1].mask.shape == (240, 320)
    assert len(detector.inputs) == 1
    assert report['confidence_policy'] == 'same_detector_and_thresholds_as_full_image'


def test_downsample_does_not_drop_foreground_at_unsampled_subpixel_edges():
    local = detection((320, 400), (121, 101, 200, 180), label='bottle', confidence=.83)
    detector = Detector([local])
    result, report = detect_with_target_search(detector, np.zeros((240, 320, 3), np.uint8),
        {'target_search': SETTINGS['destination_region']}, 'bottle', detections=[])
    # The odd enlarged boundary still covers the original edge pixel.
    assert result[0].mask[90, 120]
    assert result[0].bbox_xyxy == (120, 90, 160, 130)
    assert report['mask_restore_policy'] == 'any_foreground_subpixel_on_original_grid'


@pytest.mark.parametrize('same_object,expected', [(True, 1), (False, 2)])
def test_overlapping_searches_merge_same_object_but_keep_distinct_bottles(same_object, expected):
    first = detection((320, 400), (120, 100, 200, 180), label='bottle')
    second = first if same_object else detection((320, 400), (230, 100, 300, 180), label='bottle')
    settings = {**SETTINGS['destination_region'], 'alternate_regions': [[.25,.25,.75,.75]]}
    result, report = detect_with_target_search(Detector([first], [second]),
        np.zeros((240, 320, 3), np.uint8), {'target_search': settings}, 'bottle', detections=[])
    assert len(result) == report['local_candidates'] == expected
