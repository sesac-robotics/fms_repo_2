# Upward25-degree diagnostic mount candidate: exact source math

Source-only task_dfb7fbf7436e, no device/model/fit experiment or TF/K/D edits. User estimate UP25degrees is unverified. All numeric geometry remains diagnostic; bearing/range invalid pending physical measurement and image-calibration lineage.

Source Hardware/Mate/pinky_description/urdf/pinky.urdf.xacro:225-235:
- Parent base_link, child front_camera_mount, fixed pivot translation p=[0.020,0,0.0495] m.
- Joint rpy=[0,cam_tilt_deg*pi/180,0], i.e. right-handed rotation around parent/body +Y (left).
- Then mount -> front_camera_link fixed translation q=[0.015,0,-0.0121] m, rotation identity.

Body axes x-forward/y-left/z-up. With column vectors and target_from_source notation, Ry(theta)=[[cos(theta),0,sin(theta)],[0,1,0],[-sin(theta),0,cos(theta)]]. It maps camera-body forward eX to [cos(theta),0,-sin(theta)] in base. Therefore positive theta points forward DOWN, not UP. For an explicitly ASSUMED optical-forward alignment with camera-body +X, candidate upward elevation alpha=+25deg corresponds to theta=-25deg, not Euler pitch+25deg. This sign relation is conditional on the optical/body alignment, not a measured physical extrinsic.

Exact candidate composition:
T_base_from_camera(alpha) = Trans(p) * Ry(-alpha) * Trans(q).
R_base_from_camera = Ry(-alpha).
t_base_from_camera = p + Ry(-alpha)*q
 = [0.020 + 0.015*cos(alpha) + 0.0121*sin(alpha),
    0,
    0.0495 + 0.015*sin(alpha) - 0.0121*cos(alpha)].
Do not rotate about the camera origin or hold the nominal translation fixed when this source pivot model is used. At alpha0 this is [0.035,0,0.0374] with identity, matching recorded nominal TF. At25deg use the formula as candidate only, not an operating value; no need to round/substitute historical z. Real physical mount may not follow the assumed pivot/offset after adjustment, so fit/measurement must verify translation too.

Existing actual nominal base_from_scan from W3 is yawpi with t=[-0.017,0,0.097]. Candidate camera-body_from_scan is inverse(T_base_from_camera(alpha)) * T_base_from_scan. Never substitute Ry/yawpi directly as optical transform. Existing optical-from-camera-body matrix O maps [x_body,y_body,z_body] -> [-y_body,-z_body,x_body]. Therefore candidate optical_from_scan = O * inverse(T_base_from_camera(alpha)) * T_base_from_scan. Projection then uses existing distortion/K only in the calibrated image convention.

Raw hvflip is an image-domain180-degree rotation, not physical pitch. Existing actual ScalerCrop[16,0,2560,1920], RGB888640x480 and calibration acquisition lineage remain unresolved. Do not blindly append another flip or alter principal point/K/D: if calibration already describes flipped image that double-corrects. Camera-body+X to optical+Z alignment and current image left/up signs need physical held-out correspondence. No bearing-valid assertion follows from candidate25deg.

Nominal source defaults xacro8 and launch0 are not measured angles and should not be blended with user25 estimate. Entire marker ROI/height~0.30m improve target semantics but do not determine full marker base pose, measurement uncertainty or pitch. W2 may use this exact candidate as existing-ray falsification only, with physical_calibration_verified=false and no control range. No operating static fallback enabled.

Prior detailed review: Docs/development/person_following_v2/on_device_mount_tilt_review.md. Existing source hashes there remain unchanged. This report supplies algebra, not a new experiment or calibration acceptance.
