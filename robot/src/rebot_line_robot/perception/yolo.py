"""Text-prompted YOLOE instance segmentation in the RGB image frame."""

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml


@dataclass(frozen=True)
class YoloConfig:
    model: Path
    text_encoder: Path
    device: str
    classes: tuple[str, ...]
    confidence: float
    iou: float
    class_confidence: dict[str, float] = field(default_factory=dict)
    text_prompts: dict[str, str] = field(default_factory=dict)
    image_size: int = 640
    require_complete_labels: tuple[str, ...] = ()
    image_border_px: int = 8

    @property
    def prompts(self):
        return [self.text_prompts.get(label, label) for label in self.classes]

    @classmethod
    def load(cls, path: Path) -> "YoloConfig":
        path = path.resolve()
        try:
            with path.open(encoding="utf-8") as file:
                config = yaml.safe_load(file)
        except yaml.YAMLError as exc:
            raise ValueError(f"invalid YAML in {path}: {exc}") from exc
        yolo = config["yolo"]
        detection = config["detection"]
        classes = yolo["classes"]
        if not isinstance(classes, list) or not classes or any(
            not isinstance(label, str) or not label.strip() for label in classes
        ):
            raise ValueError("yolo.classes must be a non-empty list of class names")
        labels = tuple(label.strip() for label in classes)
        if len(set(labels)) != len(labels):
            raise ValueError("yolo.classes contains duplicate names")
        prompts = yolo.get("text_prompts", {})
        if (not isinstance(prompts, dict) or prompts.keys() - set(labels) or
                any(not isinstance(v, str) or not v.strip() for v in prompts.values())):
            raise ValueError("yolo.text_prompts must map configured labels to nonempty text")
        prompts = {k: v.strip() for k, v in prompts.items()}
        resolved = [prompts.get(label, label) for label in labels]
        if len(set(resolved)) != len(labels):
            raise ValueError("detector classes must have distinct text prompts")
        confidence = float(detection["conf_threshold"])
        iou = float(detection["iou_threshold"])
        if not (0 < confidence <= 1 and 0 < iou <= 1):
            raise ValueError("detection thresholds must be in (0, 1]")
        overrides = detection.get("class_conf_thresholds", {})
        if not isinstance(overrides, dict) or overrides.keys() - set(labels):
            raise ValueError("class_conf_thresholds must map configured labels to thresholds")
        class_confidence = {label: float(threshold) for label, threshold in overrides.items()}
        if not all(0 < threshold <= 1 for threshold in class_confidence.values()):
            raise ValueError("class confidence thresholds must be in (0, 1]")
        image_size = yolo.get("image_size", 640)
        if type(image_size) is not int or not 320 <= image_size <= 1536 or image_size % 32:
            raise ValueError("yolo.image_size must be a multiple of 32 between 320 and 1536")
        complete = detection.get("require_complete_labels", [])
        if (not isinstance(complete, list) or any(not isinstance(label, str) for label in complete)
                or set(complete) - set(labels) or len(set(complete)) != len(complete)):
            raise ValueError("require_complete_labels must list distinct configured labels")
        border = detection.get("image_border_px", 8)
        if type(border) is not int or not 0 <= border <= 128:
            raise ValueError("detection.image_border_px must be an integer between 0 and 128")
        return cls(
            model=(path.parent / yolo["model"]).resolve(),
            text_encoder=(path.parent / yolo["text_encoder"]).resolve(),
            device=str(yolo["device"]),
            classes=labels,
            confidence=confidence,
            iou=iou,
            class_confidence=class_confidence,
            text_prompts=prompts,
            image_size=image_size,
            require_complete_labels=tuple(complete),
            image_border_px=border,
        )


@dataclass(frozen=True)
class Detection:
    label: str
    confidence: float
    bbox_xyxy: tuple[float, float, float, float]
    mask: np.ndarray  # bool, one element per original color pixel


class YoloDetector:
    def __init__(self, config: YoloConfig) -> None:
        for path in (config.model, config.text_encoder):
            if not path.is_file():
                raise FileNotFoundError(f"missing YOLO model asset: {path}")

        # Check the tokenizer before Ultralytics tries to install it on import.
        try:
            from clip.clip import tokenize  # noqa: F401
        except ImportError as exc:
            raise RuntimeError("install the Ultralytics CLIP tokenizer first") from exc

        from ultralytics import YOLOE
        from ultralytics.nn.text_model import MobileCLIPTS

        self.config = config
        self.model = YOLOE(str(config.model))
        # Use the configured encoder path instead of looking it up in the process CWD.
        network = self.model.model
        network.clip_model = MobileCLIPTS(self.model.device, weight=str(config.text_encoder))
        classes = list(config.classes)
        embeddings = network.get_text_pe(config.prompts, cache_clip_model=True)
        self.model.set_classes(classes, embeddings)
        del network.clip_model

    def detect(self, image_bgr: np.ndarray) -> list[Detection]:
        if image_bgr.dtype != np.uint8 or image_bgr.ndim != 3 or image_bgr.shape[2] != 3:
            raise ValueError("expected a uint8 BGR image with shape (height, width, 3)")
        if image_bgr.size == 0:
            raise ValueError("image is empty")

        (result,) = self.model.predict(
            image_bgr,
            device=self.config.device,
            imgsz=self.config.image_size,
            conf=min((self.config.confidence, *self.config.class_confidence.values())),
            iou=self.config.iou,
            nms=True,
            retina_masks=True,
            verbose=False,
        )
        if result.boxes is None or len(result.boxes) == 0:
            return []
        # A bounding box filled with table/background pixels is unsuitable for depth.
        if result.masks is None:
            raise RuntimeError("YOLOE produced detections without instance masks")
        masks = result.masks.data.cpu().numpy().astype(bool)
        if masks.shape != (len(result.boxes), *image_bgr.shape[:2]):
            raise RuntimeError("YOLOE masks are not aligned with the input image")

        boxes = result.boxes.cpu().numpy()
        detections = []
        for cls, conf, xyxy, mask in zip(boxes.cls, boxes.conf, boxes.xyxy, masks, strict=True):
            label = result.names[int(cls)]
            if label in self.config.require_complete_labels:
                x1, y1, x2, y2 = xyxy
                height, width = image_bgr.shape[:2]
                border = self.config.image_border_px
                if x1 <= border or y1 <= border or x2 >= width - border or y2 >= height - border:
                    continue
            threshold = self.config.class_confidence.get(label, self.config.confidence)
            if conf >= threshold and mask.any():
                detections.append(Detection(label, float(conf), tuple(map(float, xyxy)), mask))
        return detections
