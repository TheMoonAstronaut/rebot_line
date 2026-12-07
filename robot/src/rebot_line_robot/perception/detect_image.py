"""Run the wrist detector on a saved color frame."""

import argparse
from contextlib import redirect_stdout
import json
from pathlib import Path
import sys

import cv2

from .yolo import YoloConfig, YoloDetector


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image", type=Path, help="saved color image")
    parser.add_argument("--config", required=True, type=Path, help="grasp skill YAML")
    parser.add_argument("--mask-dir", type=Path, help="write instance masks as PNG")
    args = parser.parse_args()

    try:
        image = cv2.imread(str(args.image), cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError(f"cannot read image: {args.image}")
        config = YoloConfig.load(args.config)
        with redirect_stdout(sys.stderr):
            detections = YoloDetector(config).detect(image)
        result = []
        for index, detection in enumerate(detections):
            item = {
                "label": detection.label,
                "confidence": detection.confidence,
                "bbox_xyxy": detection.bbox_xyxy,
                "mask_area_px": int(detection.mask.sum()),
            }
            if args.mask_dir is not None:
                args.mask_dir.mkdir(parents=True, exist_ok=True)
                mask_path = args.mask_dir / f"{index:03d}.png"
                if not cv2.imwrite(str(mask_path), detection.mask.astype("uint8") * 255):
                    raise OSError(f"cannot write mask: {mask_path}")
                item["mask_path"] = str(mask_path)
            result.append(item)
    except (AttributeError, ImportError, KeyError, OSError, RuntimeError, TypeError, ValueError) as exc:
        parser.exit(1, f"{parser.prog}: {exc}\n")

    height, width = image.shape[:2]
    json.dump(
        {"source": "saved_image", "image_size_px": [width, height], "detections": result},
        sys.stdout,
    )
    sys.stdout.write("\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
