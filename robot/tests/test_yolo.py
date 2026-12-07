from types import SimpleNamespace
from unittest.mock import MagicMock, Mock

import numpy as np
import pytest

from rebot_line_robot.perception import observe
from rebot_line_robot.perception.yolo import YoloConfig, YoloDetector


def test_focused_pick_config_keeps_catalog_and_uses_only_requested_prompts(tmp_path, monkeypatch):
    path = tmp_path / "skill.yaml"
    path.write_text("""\
yolo:
  model: model.pt
  text_encoder: encoder.ts
  device: cpu
  classes: [marker pen, plastic test tube, box]
  text_prompts: {marker pen: whiteboard marker}
  focus_pick_target: true
detection:
  conf_threshold: 0.50
  class_conf_thresholds: {plastic test tube: 0.25, box: 0.40}
  iou_threshold: 0.45
  require_complete_labels: [plastic test tube, box]
localization:
  min_depth_m: 0.07
  max_depth_m: 0.65
  min_depth_pixels: 30
  max_pose_skew_s: 0.05
""")
    monkeypatch.setattr(observe, "YoloDetector", lambda config: config)
    focused = observe.WristObserver(path, replay=path, pick_target=" Marker Pen ")
    broad = observe.WristObserver(path, replay=path)
    assert focused.yolo.classes == broad.detector.classes == ("marker pen", "plastic test tube", "box")
    assert focused.detector.classes == ("marker pen", "box")
    assert focused.detector.prompts == ["whiteboard marker", "box"]
    assert focused.detector.class_confidence == {"box": 0.4}
    assert focused.detector.require_complete_labels == ("box",)
    with pytest.raises(ValueError, match="configured target and box"):
        observe.WristObserver(path, replay=path, pick_target="unconfigured")


def test_lower_box_threshold_keeps_default_threshold_for_banana(tmp_path):
    config_path = tmp_path / "skill.yaml"
    config_path.write_text("""\
yolo:
  model: segment.pt
  text_encoder: encoder.ts
  device: cpu
  classes: [yellow banana, box]
detection:
  conf_threshold: 0.50
  class_conf_thresholds: {box: 0.40}
  iou_threshold: 0.45
""")
    detector = YoloDetector.__new__(YoloDetector)
    detector.config = YoloConfig.load(config_path)
    boxes = MagicMock()
    boxes.__len__.return_value = 3
    boxes.cpu.return_value.numpy.return_value = SimpleNamespace(
        cls=[0, 1, 0], conf=[0.49, 0.48, 0.60], xyxy=np.zeros((3, 4)),
    )
    masks = Mock()
    masks.data.cpu.return_value.numpy.return_value = np.ones((3, 4, 5))
    result = SimpleNamespace(boxes=boxes, masks=masks, names={0: "yellow banana", 1: "box"})
    detector.model = Mock()
    detector.model.predict.return_value = [result]

    detections = detector.detect(np.zeros((4, 5, 3), dtype=np.uint8))

    assert detector.model.predict.call_args.kwargs["conf"] == 0.40
    assert [(d.label, d.confidence) for d in detections] == [("box", 0.48), ("yellow banana", 0.60)]


def test_high_resolution_keeps_original_masks_and_rejects_partial_destination(tmp_path):
    from dataclasses import replace
    config_path = tmp_path / "skill.yaml"
    config_path.write_text("""\
yolo:
  model: segment.pt
  text_encoder: encoder.ts
  device: cpu
  classes: [yellow banana, box]
  image_size: 1280
detection:
  conf_threshold: 0.50
  class_conf_thresholds: {box: 0.35}
  iou_threshold: 0.45
  require_complete_labels: [box]
  image_border_px: 8
""")
    detector = YoloDetector.__new__(YoloDetector)
    detector.config = YoloConfig.load(config_path)
    boxes = MagicMock()
    boxes.__len__.return_value = 4
    boxes.cpu.return_value.numpy.return_value = SimpleNamespace(
        cls=[0, 1, 1, 1], conf=[0.8, 0.64, 0.9, 0.7],
        xyxy=np.array([[0, 0, 20, 20], [20, 20, 60, 60], [65, 0, 90, 20], [65, 65, 99, 99]]),
    )
    mask_array = np.ones((4, 100, 100), dtype=bool)
    masks = Mock()
    masks.data.cpu.return_value.numpy.return_value = mask_array
    result = SimpleNamespace(boxes=boxes, masks=masks, names={0: "yellow banana", 1: "box"})
    detector.model = Mock()
    detector.model.predict.return_value = [result]
    found = detector.detect(np.zeros((100, 100, 3), dtype=np.uint8))
    assert detector.model.predict.call_args.kwargs["imgsz"] == 1280
    assert [(d.label, d.confidence) for d in found] == [("yellow banana", 0.8), ("box", 0.64)]
    assert np.array_equal(found[1].mask, mask_array[1])
    # Never choose arbitrarily among multiple complete boxes.
    boxes.cpu.return_value.numpy.return_value.xyxy[2] = [65, 10, 90, 40]
    assert sum(d.label == "box" for d in detector.detect(np.zeros((100, 100, 3), dtype=np.uint8))) == 2
    detector.config = replace(detector.config, require_complete_labels=())
    assert len(detector.detect(np.zeros((100, 100, 3), dtype=np.uint8))) == 4


def test_inference_settings_are_validated(tmp_path):
    import pytest
    import yaml
    values = {'yolo': {'model': 'm.pt', 'text_encoder': 't.ts', 'device': 'cpu', 'classes': ['box']},
              'detection': {'conf_threshold': .5, 'iou_threshold': .45}}
    path = tmp_path / 'config.yaml'
    for key, bad in [('image_size', True), ('image_size', 0), ('image_size', 641),
                     ('require_complete_labels', ['unknown']), ('require_complete_labels', 'box'),
                     ('image_border_px', -1), ('image_border_px', 1.5)]:
        import copy
        v = copy.deepcopy(values)
        v['yolo' if key == 'image_size' else 'detection'][key] = bad
        path.write_text(yaml.safe_dump(v))
        with pytest.raises(ValueError):
            YoloConfig.load(path)


def test_visual_prompt_keeps_the_configured_task_label(tmp_path):
    import yaml
    p=tmp_path/'skill.yaml';v={'yolo':{'model':'model.pt','text_encoder':'encoder.ts','device':'cpu','classes':['water bottle','green box'],'text_prompts':{'green box':'green block'}},'detection':{'conf_threshold':.5,'iou_threshold':.45}}
    p.write_text(yaml.safe_dump(v));cfg=YoloConfig.load(p)
    assert cfg.classes==('water bottle','green box')
    assert cfg.prompts==['water bottle','green block']
    for invalid in [{'unknown':'green block'},{'green box':''},{'green box':'water bottle'}]:
        import pytest
        v['yolo']['text_prompts']=invalid;p.write_text(yaml.safe_dump(v))
        with pytest.raises(ValueError):YoloConfig.load(p)
