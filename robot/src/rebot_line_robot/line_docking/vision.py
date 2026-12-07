"""Frame -> scalar object-X observations. No camera opening or movement."""
import hashlib
import json
import numpy as np


def observe_objects(frame, detections, calibration, *, source):
    """Project visible surface depth on the calibrated line axis, not a tabletop homography.

    The zero-board/axis calibration is supplied separately after physical setup.
    Neither raw optical X nor the previous Gemini 305 calibration is a fallback.
    """
    p = calibration
    if p.get('version') != 1 or p.get('commissioned') is not True:
        return {'source': source, 'status': 'awaiting_zero_board_calibration', 'observations': []}
    for field in ('registration_id', 'frame_id', 'camera_model', 'serial', 'optical_frame'):
        if not isinstance(p.get(field), str) or not p[field]:
            raise ValueError('missing calibration ' + field)
    if any(getattr(frame, k) != p[k] for k in ('camera_model','serial','optical_frame')):
        raise ValueError('top camera calibration identity mismatch')
    if (list(frame.bgr.shape[1::-1]) != p['image_wh']
            or not np.allclose(np.asarray(p['K']), frame.intrinsics, atol=1e-5)):
        raise ValueError('top calibration pixel grid mismatch')
    axis, origin = [np.asarray(p[k], float) for k in ('axis_camera_unit','origin_camera_m')]
    if axis.shape != (3,) or origin.shape != (3,) or not np.isfinite([axis,origin]).all() or not np.isclose(np.linalg.norm(axis),1):
        raise ValueError('invalid line X calibration')
    if frame.timestamp_kind not in ('host_receipt','synchronized_capture') or frame.frame_t_s is None or not np.isfinite(frame.frame_t_s):
        raise ValueError('top observation requires a host monotonic frame timestamp')
    if source not in ('live_top','rgbd_replay','simulation'):
        raise ValueError('invalid observation source')
    observations=[]
    mode=p.get('projection_mode','depth')
    if mode not in ('depth','known_height_plane','reference_plane'):
        raise ValueError('unsupported X projection mode')
    normal=None
    if mode in ('known_height_plane','reference_plane'):
        normal=np.asarray(p.get('table_normal_camera_unit'),float)
        if normal.shape!=(3,) or not np.isfinite(normal).all() or not np.isclose(np.linalg.norm(normal),1) or abs(normal@axis)>1e-6:
            raise ValueError('invalid tabletop normal/axis')
    geometry=dict(camera_model=p['camera_model'],serial=p['serial'],optical_frame=p['optical_frame'],
                  image_wh=p['image_wh'],K=np.asarray(p['K'],float).tolist(),axis=axis.tolist(),origin=origin.tolist(),
                  mode=mode,normal=normal.tolist() if normal is not None else None,
                  object_reference_height_m=p.get('object_reference_height_m'))
    signature=hashlib.sha256(json.dumps(geometry,sort_keys=True,allow_nan=False).encode()).hexdigest()
    for label in p['labels']:
        matches=[d for d in detections if d.label==label]
        result=dict(label=label,status='no_match' if not matches else 'ambiguous' if len(matches)>1 else 'insufficient_depth',
                    source=source, captured_at_s=float(frame.frame_t_s),clock='host_monotonic',
                    registration_id=p['registration_id'], frame_id=p['frame_id'], camera_serial=frame.serial,
                    geometry_signature=signature,
                    x_mm=None,confidence=matches[0].confidence if len(matches)==1 else None)
        if len(matches)==1:
            mask=matches[0].mask
            if mask.dtype != np.bool_ or mask.shape != frame.depth_m.shape:
                raise ValueError('top detection mask mismatch')
            if matches[0].confidence >= p['confidence_thresholds'][label]:
                if mode in ('known_height_plane','reference_plane'):
                    height=0. if mode=='reference_plane' else p.get('object_reference_height_m',{}).get(label)
                    if isinstance(height,bool) or not isinstance(height,(int,float)) or not np.isfinite(height) or height<0:
                        result['status']='reference_height_not_configured'
                        observations.append(result)
                        continue
                    v,u=np.nonzero(mask)
                    if len(u):
                        k=frame.intrinsics
                        ray=np.array([(np.median(u)-k[0,2])/k[0,0],(np.median(v)-k[1,2])/k[1,1],1.])
                        denominator=normal@ray
                        depth=(normal@origin+height)/denominator if abs(denominator)>1e-9 else -1
                        if depth>0:
                            result.update(status='unique',x_mm=float(axis@(depth*ray-origin)*1000),
                                          reference_height_m=height,mask_center_uv=[float(np.median(u)),float(np.median(v))])
                    observations.append(result)
                    continue
                z=frame.depth_m;lo,hi=p['depth_window_m']
                v,u=np.nonzero(mask & np.isfinite(z) & (z>=lo) & (z<=hi))
                if len(u)>=p['minimum_depth_pixels']:
                    depth=z[v,u];k=frame.intrinsics
                    values=depth*(axis[0]*(u-k[0,2])/k[0,0]+axis[1]*(v-k[1,2])/k[1,1]+axis[2])-axis@origin
                    result.update(status='unique',x_mm=float(np.median(values)*1000),depth_pixels=len(values))
            else:
                result['status']='low_confidence'
        observations.append(result)
    definition={'reference_plane':'coarse_apparent_table_plane_mask_center',
                'known_height_plane':'height_corrected_mask_center','depth':'median_visible_surface_projected_on_line_axis'}[mode]
    return dict(source=source,status='observed',projection_mode=mode,
                position_definition=definition,coarse_only=True,observations=observations)
