"""Read-only Gemini 305 capture on a rectified, color-aligned pinhole grid.

Requires pyorbbecsdk2 (SDK v2); imports the SDK only when opening hardware.
No arm, CAN, slide or conveyor interface is used here.
"""

from contextlib import contextmanager
import math
import time

import cv2
import numpy as np

from .rgbd import RgbdFrame


_COLOR_PROPERTIES = {
    "auto_exposure": "AUTO_EXPOSURE_BOOL", "exposure": "EXPOSURE_INT", "gain": "GAIN_INT",
    "auto_white_balance": "AUTO_WHITE_BALANCE_BOOL", "white_balance": "WHITE_BALANCE_INT",
    "sharpness": "SHARPNESS_INT",
}


def _validate_color_controls(controls):
    if not isinstance(controls, dict) or controls.keys() - _COLOR_PROPERTIES.keys():
        raise ValueError("color_controls contains unknown camera settings")
    for key, value in controls.items():
        if key.startswith("auto_"):
            if not isinstance(value, bool):
                raise ValueError(f"color_controls.{key} must be boolean")
        elif isinstance(value, bool) or not isinstance(value, int) or value < 0:
            raise ValueError(f"color_controls.{key} must be a nonnegative integer")
    if controls.get("auto_exposure") is True and {"exposure", "gain"}.intersection(controls):
        raise ValueError("color_controls manual exposure/gain conflicts with auto_exposure")
    if controls.get("auto_white_balance") is True and "white_balance" in controls:
        raise ValueError("color_controls manual white balance conflicts with auto_white_balance")
    if {"exposure", "gain"}.intersection(controls) and controls.get("auto_exposure") is not False:
        raise ValueError("color_controls manual exposure/gain requires auto_exposure: false")
    if "white_balance" in controls and controls.get("auto_white_balance") is not False:
        raise ValueError("color_controls manual white balance requires auto_white_balance: false")


def _color_property(ob, key):
    return getattr(ob.OBPropertyID, "OB_PROP_COLOR_" + _COLOR_PROPERTIES[key])


def _read_color_control(device, ob, key):
    prop = _color_property(ob, key)
    return device.get_bool_property(prop) if key.startswith("auto_") else device.get_int_property(prop)


def restore_color_controls(device, saved, ob):
    # Restore manual values first, then return automatic controllers to their old modes.
    for automatic in (False, True):
        for key, value in saved.items():
            if key.startswith("auto_") != automatic:
                continue
            prop = _color_property(ob, key)
            if automatic:
                device.set_bool_property(prop, value)
            else:
                device.set_int_property(prop, value)


def apply_color_controls(device, controls, ob):
    """Validate all requested settings before writing; rollback partial failures."""
    _validate_color_controls(controls)
    saved = {}
    for key, value in controls.items():
        prop = _color_property(ob, key)
        if not device.is_property_supported(prop, ob.OBPermissionType.PERMISSION_READ_WRITE):
            raise RuntimeError(f"Gemini camera control {key} is not read/write supported")
        if not key.startswith("auto_"):
            limits = device.get_int_property_range(prop)
            if not limits.min <= value <= limits.max or (value - limits.min) % max(1, limits.step):
                raise ValueError(f"Gemini camera control {key} is outside device range")
        saved[key] = _read_color_control(device, ob, key)
    try:
        # Disable requested automatic controllers before applying manual values.
        for automatic in (True, False):
            for key, value in controls.items():
                if key.startswith("auto_") != automatic:
                    continue
                prop = _color_property(ob, key)
                if automatic:
                    device.set_bool_property(prop, value)
                else:
                    device.set_int_property(prop, value)
    except Exception:
        restore_color_controls(device, saved, ob)
        raise
    return saved


def intrinsic_matrix(intr):
    return np.array([[intr.fx, 0, intr.cx], [0, intr.fy, intr.cy], [0, 0, 1]], dtype=float)


def distortion_coefficients(dist):
    """OpenCV rational Brown order; keep all six radial coefficients."""
    name = dist.model.name
    if name not in {"NONE", "BROWN_CONRADY", "BROWN_CONRADY_K6"}:
        raise ValueError(f"unsupported Gemini color distortion: {name}")
    coefficients = np.array([dist.k1, dist.k2, dist.p1, dist.p2, dist.k3, dist.k4, dist.k5, dist.k6])
    if not np.isfinite(coefficients).all():
        raise ValueError("Gemini color distortion coefficients must be finite")
    return coefficients


def decode_color(color, ob):
    width, height = color.get_width(), color.get_height()
    data = np.frombuffer(color.get_data(), dtype=np.uint8)
    fmt = color.get_format()
    if fmt == ob.OBFormat.YUYV:
        bgr = cv2.cvtColor(data.reshape(height, width, 2), cv2.COLOR_YUV2BGR_YUY2)
    elif fmt == ob.OBFormat.MJPG:
        bgr = cv2.imdecode(data, cv2.IMREAD_COLOR)
    elif fmt == ob.OBFormat.RGB:
        bgr = cv2.cvtColor(data.reshape(height, width, 3), cv2.COLOR_RGB2BGR)
    elif fmt == ob.OBFormat.BGR:
        bgr = data.reshape(height, width, 3).copy()
    else:
        raise ValueError(f"unsupported Gemini color format: {fmt}")
    if bgr is None or bgr.shape != (height, width, 3):
        raise RuntimeError("Gemini color decoding failed")
    return bgr


def rectify_pair(bgr, depth_m, k, coefficients):
    """R=I preserves optical Z; invalid borders and depth holes remain zero."""
    maps = cv2.initUndistortRectifyMap(k, coefficients, None, k, bgr.shape[1::-1], cv2.CV_32FC1)
    return (
        cv2.remap(bgr, *maps, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0),
        cv2.remap(depth_m, *maps, cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT, borderValue=0),
    )


def validate_profile(config):
    _validate_color_controls(config.get("color_controls", {}))
    if config.get("model") not in ("Gemini 305", "Gemini 336"):
        raise ValueError("this adapter requires a Gemini 305 or Gemini 336 profile")
    if config['model']=='Gemini 336' and not config.get('serial'):
        raise ValueError('Gemini 336 requires an explicit serial number')
    if not config.get("optical_frame") or config["optical_frame"] == "camera_color_optical_frame":
        raise ValueError("Gemini requires its own named top-camera optical frame")
    for key in ("width", "height", "fps", "timeout_ms"):
        value = config.get(key)
        if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
            raise ValueError(f"{key} must be a positive integer")
    warmup = config.get("warmup_frames", 15)
    if isinstance(warmup, bool) or not isinstance(warmup, int) or warmup < 0:
        raise ValueError("warmup_frames must be a nonnegative integer")
    skew = float(config.get("max_color_depth_skew_s", 0.02))
    if not math.isfinite(skew) or not 0 < skew < 1:
        raise ValueError("max_color_depth_skew_s must be finite and in (0, 1)")
    if config.get("color_format", "YUYV") not in {"YUYV", "MJPG", "RGB", "BGR"}:
        raise ValueError("unsupported color_format")


def capture_gemini305(config):
    with open_gemini305(config) as capture:
        return capture()


@contextmanager
def open_gemini(config):
    validate_profile(config)
    rgb_only = config.get('rgb_only', False)
    if not isinstance(rgb_only, bool):
        raise ValueError('rgb_only must be boolean')
    import pyorbbecsdk as ob

    if int(ob.get_version().split(".")[0]) < 2:
        raise RuntimeError("Gemini 305 requires pyorbbecsdk2 / Orbbec SDK v2")
    ob.Context.set_logger_level(ob.OBLogLevel.ERROR)
    context = ob.Context()
    devices = context.query_devices()
    requested = config.get("serial")
    matches = [i for i in range(devices.get_count())
               if (config['model']!='Gemini 305' or devices.get_device_pid_by_index(i) == 0x0840)
               and (requested is None or devices.get_device_serial_number_by_index(i) == str(requested))]
    if len(matches) != 1:
        raise RuntimeError(f"expected one matching Gemini 305, found {len(matches)}; check serial/USB")
    device = devices.get_device_by_index(matches[0])
    info = device.get_device_info()
    if config['model']=='Gemini 336' and 'Gemini 336' not in info.get_name():
        raise RuntimeError('selected serial is not a Gemini 336')
    pipeline, settings = ob.Pipeline(device), ob.Config()
    profiles = []
    streams = [(ob.OBSensorType.COLOR_SENSOR, getattr(ob.OBFormat, config.get("color_format", "YUYV")))]
    if not rgb_only:
        streams.append((ob.OBSensorType.DEPTH_SENSOR, ob.OBFormat.Y16))
    for sensor, fmt in streams:
        profile = pipeline.get_stream_profile_list(sensor).get_video_stream_profile(
            config["width"], config["height"], fmt, config["fps"],
        )
        settings.enable_stream(profile)
        profiles.append(profile)
    settings.set_frame_aggregate_output_mode(ob.OBFrameAggregateOutputMode.FULL_FRAME_REQUIRE)
    if not rgb_only:
        pipeline.enable_frame_sync()
    align = None if rgb_only else ob.AlignFilter(ob.OBStreamType.COLOR_STREAM)
    # Default SDK alignment targets a zero-distortion grid without rectifying RGB.
    # First target the actual RGB grid, then rectify BOTH with the same R=I map.
    if align is not None:
        align.set_config_value("TargetDistortion", 1)
        align.set_config_value("MatchTargetRes", 1)
        align.set_config_value("GapFillCopy", 0)

    def next_frames():
        frames = pipeline.wait_for_frames(config["timeout_ms"])
        if frames is None or not frames.get_color_frame() or (not rgb_only and not frames.get_depth_frame()):
            raise RuntimeError('Gemini timed out waiting for color' if rgb_only else
                               'Gemini timed out waiting for a complete RGB-D frameset')
        return frames

    pipeline.start(settings)
    saved_controls = {}
    try:
        controls = config.get("color_controls", {})
        saved_controls = apply_color_controls(device, controls, ob)
        for _ in range(config.get("warmup_frames", 15)):
            next_frames()
        actual_controls = {key: _read_color_control(device, ob, key) for key in controls}

        def capture():
            frames = next_frames()
            receipt = time.monotonic()
            receipt_unix = time.time()
            if rgb_only:
                color = frames.get_color_frame()
                profile = color.get_stream_profile()
                k = intrinsic_matrix(profile.get_intrinsic())
                coefficients = distortion_coefficients(profile.get_distortion())
                image = decode_color(color, ob)
                image, unknown_depth = rectify_pair(image, np.zeros(image.shape[:2], np.float32), k, coefficients)
                return RgbdFrame(image, unknown_depth, k, optical_frame=config['optical_frame'],
                    camera_model=config['model'], frame_t_s=receipt, timestamp_kind='host_receipt',
                    serial=info.get_serial_number(), capture_metadata={
                        'sdk_version': ob.get_version(), 'host_receipt_unix_s': receipt_unix,
                        'color_device_t_s': color.get_timestamp_us() / 1e6,
                        'color_index': color.get_index(), 'color_controls': actual_controls,
                        'depth_mode': 'disabled_RGB_only_all_depth_pixels_unknown',
                        'raw_color_distortion_opencv': coefficients.tolist(),
                        'alignment': 'OpenCV_color_only_R_identity', 'output_distortion': 'none'})
            color, depth = frames.get_color_frame(), frames.get_depth_frame()
            color_t, depth_t = color.get_timestamp_us() / 1e6, depth.get_timestamp_us() / 1e6
            skew = abs(color_t - depth_t)
            if skew > config.get("max_color_depth_skew_s", 0.02):
                raise RuntimeError(f"Gemini color/depth skew {skew:.6f}s exceeds limit")
            aligned = align.process(frames)
            if aligned is None:
                raise RuntimeError("Gemini software alignment returned no frameset")
            aligned = aligned.as_frame_set()
            color, depth = aligned.get_color_frame(), aligned.get_depth_frame()
            color_profile, depth_profile = color.get_stream_profile(), depth.get_stream_profile()
            k = intrinsic_matrix(color_profile.get_intrinsic())
            coefficients = distortion_coefficients(color_profile.get_distortion())
            if not np.allclose(k, intrinsic_matrix(depth_profile.get_intrinsic()), atol=1e-5):
                raise RuntimeError("Gemini alignment returned mismatched intrinsics")
            if not np.allclose(coefficients, distortion_coefficients(depth_profile.get_distortion())):
                raise RuntimeError("Gemini alignment returned mismatched distortion")
            bgr = decode_color(color, ob)
            scale = float(depth.get_depth_scale()) / 1000  # SDK units: millimeters per integer.
            if not math.isfinite(scale) or scale <= 0:
                raise RuntimeError("Gemini returned invalid depth scale")
            depth_m = np.frombuffer(depth.get_data(), dtype=np.uint16).reshape(
                depth.get_height(), depth.get_width(),
            ).astype(np.float32) * scale
            if depth_m.shape != bgr.shape[:2]:
                raise RuntimeError("Gemini aligned depth does not match color grid")
            bgr, depth_m = rectify_pair(bgr, depth_m, k, coefficients)
            metadata = {
                "sdk_version": ob.get_version(), "firmware": info.get_firmware_version(),
                "connection_type": info.get_connection_type(),
                "streams": [{"width": p.get_width(), "height": p.get_height(), "fps": p.get_fps(),
                             "format": p.get_format().name} for p in profiles],
                "color_device_t_s": color_t, "depth_device_t_s": depth_t,
                "host_receipt_unix_s": receipt_unix,
                "color_controls": actual_controls,
                "device_clock": "device_boot_seconds_not_host_or_slide_synchronized",
                "color_depth_skew_s": skew, "depth_scale_m": scale,
                "color_index": color.get_index(), "depth_index": depth.get_index(),
                "raw_color_distortion_model": color_profile.get_distortion().model.name,
                "raw_color_distortion_opencv": coefficients.tolist(),
                "alignment": "SDK_software_D2C_TargetDistortion_1_then_OpenCV_R_identity",
                "output_distortion": "none", "depth_interpolation": "nearest_no_hole_fill",
            }
            return RgbdFrame(
                bgr, depth_m, k, optical_frame=config["optical_frame"], camera_model=config['model'],
                frame_t_s=receipt, timestamp_kind="host_receipt", serial=info.get_serial_number(),
                capture_metadata=metadata,
            )

        yield capture
    finally:
        try:
            restore_color_controls(device, saved_controls, ob)
        finally:
            pipeline.stop()


@contextmanager
def open_gemini305(config):
    """Keep the existing 305-only entry point and its source labels intact."""
    if config.get('model')!='Gemini 305':
        raise ValueError('open_gemini305 requires a Gemini 305 profile')
    with open_gemini(config) as capture:
        yield capture
