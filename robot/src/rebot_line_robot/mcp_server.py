"""Expose read-only wrist tools over MCP stdio."""

import argparse
from contextlib import redirect_stdout
import json
import sys
from typing import Any

import cv2
from mcp.server.fastmcp import FastMCP, Image
from mcp.types import ToolAnnotations

from .skills.wrist_pick_and_place.grasp_preview import preview_wrist_grasp, preview_wrist_pick_and_place
from .perception.observe import WristObserver, add_source_options, read_config
from .perception.realsense import d405_serials


def build_server(observer: WristObserver) -> FastMCP:
    server = FastMCP(
        "rebot-line",
        instructions="Wrist observation only. Replay is historical or test data. Check the returned source and coordinate frame.",
    )

    @server.tool(annotations=ToolAnnotations(readOnlyHint=True, openWorldHint=False), structured_output=True)
    def wrist_status() -> dict[str, Any]:
        """Check the configured observation source and supported detector labels."""
        result = {"target_labels": observer.yolo.classes, "arm_profile_configured": observer.arm_profile is not None}
        if observer.replay is not None:
            return {**result, "source": "rgbd_replay", "replay_file_present": observer.replay.is_file()}

        import pyrealsense2 as rs

        profile = read_config(observer.camera_profile)
        serial = profile.get("serial")
        context = rs.context()
        matching = sum(serial is None or device == str(serial) for device in d405_serials(context))
        return {
            **result, "source": "live_d405", "matching_cameras": matching,
            "camera_status": {0: "disconnected", 1: "available"}.get(matching, "ambiguous"),
        }

    @server.tool(
        annotations=ToolAnnotations(readOnlyHint=True, openWorldHint=False),
        structured_output=False,
    )
    def wrist_observe(target: str | None = None, include_image: bool = True) -> list[str | Image]:
        """Observe the configured wrist source, optionally filtering by an exact detector label.

        Returns detections with camera-frame positions in meters, when depth is valid.
        Static live observations and synchronized pose replays can include nominal base-frame positions.
        Multiple matches remain separate candidates. Returned JPEG is the same frame.
        """
        with redirect_stdout(sys.stderr):
            result, frame = observer.observe(target)
        height, width = frame.bgr.shape[:2]
        result["image_size_px"] = [width, height]
        if not include_image:
            return [json.dumps(result, allow_nan=False)]

        preview = frame.bgr
        if width > 960:
            preview = cv2.resize(preview, (960, max(1, round(height * 960 / width))), interpolation=cv2.INTER_AREA)
        ok, encoded = cv2.imencode(".jpg", preview, [cv2.IMWRITE_JPEG_QUALITY, 85])
        if not ok:
            raise RuntimeError("could not encode wrist image")
        result["preview_size_px"] = [preview.shape[1], preview.shape[0]]
        return [json.dumps(result, allow_nan=False), Image(data=encoded.tobytes(), format="jpeg")]

    @server.tool(annotations=ToolAnnotations(readOnlyHint=True, openWorldHint=False), structured_output=True)
    def plan_wrist_grasp(target: str) -> dict[str, Any]:
        """Preview a static live wrist grasp for an exact detector label, such as 'yellow banana'.

        Returns pregrasp and grasp poses and endpoint IK when possible. A preview is not a checked trajectory.
        This tool never commands robot motion.
        """
        with redirect_stdout(sys.stderr):
            return preview_wrist_grasp(observer, target)

    @server.tool(annotations=ToolAnnotations(readOnlyHint=True, openWorldHint=False), structured_output=True)
    def plan_wrist_pick_and_place(target: str) -> dict[str, Any]:
        """Preview grasping one detected target and releasing it over a visible shallow box."""
        with redirect_stdout(sys.stderr):
            return preview_wrist_pick_and_place(observer, target)

    return server


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    add_source_options(parser)
    args = parser.parse_args()
    observer = WristObserver(
        args.config, replay=args.replay, camera_profile=args.camera_profile, arm_profile=args.arm_profile,
    )
    build_server(observer).run(transport="stdio")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
