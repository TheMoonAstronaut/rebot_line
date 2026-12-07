"""Read-only D405 capture with depth aligned and rectified to color."""

from contextlib import AbstractContextManager, contextmanager, nullcontext
import time

import cv2
import numpy as np

from .rgbd import RgbdFrame


def d405_serials(context) -> list[str]:
    import pyrealsense2 as rs

    return [
        device.get_info(rs.camera_info.serial_number)
        for device in context.query_devices()
        if device.get_info(rs.camera_info.name).split()[-1] == "D405"
    ]


def capture_d405(config: dict, *, pose_sampling: AbstractContextManager | None = None) -> RgbdFrame:
    with open_d405(config) as capture:
        return capture(pose_sampling)


@contextmanager
def open_d405(config: dict):
    """Open and warm the camera once for a short sequence of observations."""
    import pyrealsense2 as rs

    if config["model"] != "D405":
        raise ValueError("this capture adapter requires a D405 profile")

    requested_serial = config.get("serial")
    context = rs.context()
    matches = [serial for serial in d405_serials(context) if requested_serial is None or serial == str(requested_serial)]
    if len(matches) != 1:
        detail = "set the profile serial" if len(matches) > 1 else "check the USB connection and profile serial"
        raise RuntimeError(f"expected one D405, found {len(matches)}; {detail}")

    width, height, fps = (int(config[key]) for key in ("width", "height", "fps"))
    settings = rs.config()
    settings.enable_device(matches[0])
    settings.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
    settings.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)

    pipeline = rs.pipeline(context)
    profile = pipeline.start(settings)
    try:
        for _ in range(max(0, int(config.get("warmup_frames", 15)))):
            pipeline.wait_for_frames(3000)
        align = rs.align(rs.stream.color)

        def capture(pose_sampling=None):
            with pose_sampling if pose_sampling is not None else nullcontext():
                if pose_sampling is not None:
                    pipeline.poll_for_frames()  # Discard a frame queued during the first joint read.
                frames = pipeline.wait_for_frames(3000)
                received_t = time.monotonic()
            aligned = align.process(frames)
            color, depth = aligned.get_color_frame(), aligned.get_depth_frame()
            if not color or not depth:
                raise RuntimeError("D405 did not return both aligned frames")

            intr = color.profile.as_video_stream_profile().get_intrinsics()
            k = np.array([[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1]])
            bgr = np.asarray(color.get_data()).copy()
            depth_m = np.asarray(depth.get_data(), dtype=np.float32)
            depth_m *= profile.get_device().first_depth_sensor().get_depth_scale()
            if np.any(intr.coeffs) and intr.model != rs.distortion.none:
                map_x, map_y = _rectification_map(rs, intr, k)
                bgr = cv2.remap(bgr, map_x, map_y, cv2.INTER_LINEAR)
                depth_m = cv2.remap(depth_m, map_x, map_y, cv2.INTER_NEAREST)
            return RgbdFrame(
                bgr, depth_m, k, optical_frame=config["optical_frame"],
                camera_model="D405", frame_t_s=received_t, timestamp_kind="host_receipt", serial=matches[0],
            )

        yield capture
    finally:
        pipeline.stop()


def _rectification_map(rs, intr, k: np.ndarray) -> tuple[np.ndarray, np.ndarray | None]:
    if intr.model == rs.distortion.brown_conrady:
        return cv2.initUndistortRectifyMap(
            k, np.asarray(intr.coeffs), None, k, (intr.width, intr.height), cv2.CV_32FC1,
        )
    if intr.model != rs.distortion.inverse_brown_conrady:
        raise RuntimeError(f"unsupported D405 color distortion: {intr.model}")
    x = (np.arange(intr.width) - intr.ppx) / intr.fx
    y = (np.arange(intr.height) - intr.ppy) / intr.fy
    pixels = np.fromiter(
        (rs.rs2_project_point_to_pixel(intr, (u, v, 1.0)) for v in y for u in x),
        dtype=np.dtype((np.float32, 2)), count=intr.width * intr.height,
    )
    return pixels.reshape(intr.height, intr.width, 2), None
