"""Candidate top-X calibration from a fixed zero marker and the rail +X image direction."""
import cv2
import numpy as np


def calibrate_marker(frame, *, marker_id, marker_length_m, axis_pixels, registration_id,
                     zero_point_marker_xy_m=(0.,0.), frame_id='line_x'):
    if type(marker_id) is not int or not 0 <= marker_id < 50:
        raise ValueError('marker ID must be in DICT_4X4_50')
    if isinstance(marker_length_m,bool) or not np.isfinite(marker_length_m) or marker_length_m<=0:
        raise ValueError('marker length must be the measured outer black square in meters')
    if not frame.serial or not frame.camera_model or not frame.optical_frame or not registration_id:
        raise ValueError('camera identity and registration ID required')
    if not frame.capture_metadata or frame.capture_metadata.get('output_distortion')!='none':
        raise ValueError('calibration requires verified rectified pixels')
    detector=cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
    corners,ids,_=detector.detectMarkers(frame.bgr)
    indices=[] if ids is None else [i for i,v in enumerate(ids.ravel()) if v==marker_id]
    if len(indices)!=1:raise ValueError('exactly one selected zero marker must be visible')
    image=corners[indices[0]].reshape(4,2).astype(float)
    if min(np.linalg.norm(image-np.roll(image,1,axis=0),axis=1))<20:
        raise ValueError('zero marker is too small for calibration')
    half=marker_length_m/2
    points=np.array([[-half,half,0],[half,half,0],[half,-half,0],[-half,-half,0]],float)
    ok,r,t=cv2.solvePnP(points,image,frame.intrinsics,np.zeros(5),flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok or t[2,0]<=0:raise ValueError('zero marker pose unavailable')
    rotation=cv2.Rodrigues(r)[0];origin=t.ravel();normal=rotation[:,2]
    if normal@origin>0:normal=-normal
    projected=cv2.projectPoints(points,r,t,frame.intrinsics,np.zeros(5))[0].reshape(4,2)
    residual=float(np.max(np.linalg.norm(projected-image,axis=1)))
    if residual>1.5:raise ValueError('zero marker reprojection rejected')
    uv=np.asarray(axis_pixels,float);offset=np.asarray(zero_point_marker_xy_m,float)
    if uv.shape!=(2,2) or not np.isfinite(uv).all() or np.linalg.norm(uv[1]-uv[0])<30:
        raise ValueError('two separated image points in physical rail +X order required')
    if offset.shape!=(2,) or not np.isfinite(offset).all():raise ValueError('invalid marker zero-point offset')
    rays=np.c_[(uv[:,0]-frame.intrinsics[0,2])/frame.intrinsics[0,0],
               (uv[:,1]-frame.intrinsics[1,2])/frame.intrinsics[1,1],np.ones(2)]
    denominators=rays@normal
    if np.any(np.abs(denominators)<1e-6):raise ValueError('rail direction is at the plane horizon')
    distances=(normal@origin)/denominators
    if np.any(distances<=0):raise ValueError('invalid rail-plane intersections')
    xyz=rays*distances[:,None];axis=xyz[1]-xyz[0];axis/=np.linalg.norm(axis)
    zero=origin+rotation@np.r_[offset,0.]
    return dict(version=1,commissioned=False,registration_id=registration_id,frame_id=frame_id,
                camera_model=frame.camera_model,serial=frame.serial,optical_frame=frame.optical_frame,
                image_wh=list(frame.bgr.shape[1::-1]),K=frame.intrinsics.tolist(),axis_camera_unit=axis.tolist(),
                origin_camera_m=zero.tolist(),projection_mode='reference_plane',table_normal_camera_unit=normal.tolist(),
                object_reference_height_m={'yellow banana':None,'box':None},labels=['yellow banana','box'],
                confidence_thresholds={'yellow banana':.5,'box':.35},depth_window_m=[.3,3.],minimum_depth_pixels=30,
                evidence=dict(marker_id=marker_id,marker_length_m=marker_length_m,axis_pixels=uv.tolist(),
                              zero_point_marker_xy_m=offset.tolist(),maximum_reprojection_error_px=residual,
                              physical_zero_alignment_verified=False))
