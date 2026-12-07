"""Explicit object contact reference along tool X; the controller TCP stays unchanged."""
import math


def pose_settings(preview):
    strategy = preview.get("pose_strategy", "obb")
    if strategy not in ("obb", "mask_vertical", "auto"):
        raise ValueError("grasp_preview.pose_strategy must be obb, mask_vertical or auto")
    depth_reference = preview.get("depth_reference", "section")
    if depth_reference not in ("section", "object"):
        raise ValueError("grasp_preview.depth_reference must be section or object")
    return strategy, depth_reference


def pose_strategies(preview):
    strategy, _ = pose_settings(preview)
    return ("mask_vertical", "obb") if strategy == "auto" else (strategy,)


def contact_x(config):
    value=config.get('grasp_preview',{}).get('contact_point_tool_x_m',0.)
    if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value) or not 0<=value<=.04:
        raise ValueError('contact_point_tool_x_m must be finite in [0, 0.04] m')
    if value and config.get('placement',{}).get('mode','inside_box')!='inside_box':
        raise ValueError('contact_point_tool_x_m currently requires inside_box')
    return float(value)
