# Upward camera pitch: sign evidence and required measurements

Operator reports full marker selected, approximate height0.30m, physical camera aimed UP. Pitch angle and uncertainty unknown. Actual841-row export remains syncfalse and physical calibrationfalse; ROIv418.257..472.033 versus projectionv205.729..249.633. No numeric pitch derived or fitted.

Existing camera body axes xforward yleft zup; optical=(-body_y,-body_z,body_x). For physical upward elevation alpha, a forward fixed point has body_z=-sin(alpha)*X+cos(alpha)*h. Optical vertical is its negative, so upward pitch moves projected points DOWN in image rows. This matches observed discrepancy direction conditional on the K/D raw/hvflip convention. Physical upward elevation corresponds to negative standard body Ry pitch in base_from_camera; inverse transform sign differs. Do not edit TF from this sign argument.

Recorded scan plane is0.0596m above camera origin under identity camera rotation. Its projection lies above principal row262.4396. Runtime camera TF identity may not represent the physical upward orientation. Body TF must be followed by existing body-to-optical conversion exactly once. Calibration crop/hvflip lineage remains unverified.

## Required geometry metadata before combining measured elevation

- Measured elevation in degrees relative to actual horizontal/base reference, sign convention and instrument uncertainty; indicate whether robot base itself was leveled or its tilt independently measured.
- Exact contacted surface and its known angular relation to optical forward axis. Phone angle on a housing surface is not optical-axis angle without that relationship; record mounting/photo description without assuming it.
- Camera identity, rigid mounting orientation including roll/yaw if known, optical/body frame definitions, actual base_from_camera lookup target/source and translation. Do not change camera origin or infer unmeasured axes.
- Preserve actual640x480 RGB888 hvflip, ScalerCrop[16,0,2560,1920], K/D SHA7fbf93666c6683c19f678e75baeba689cecf1623a8637b3127bf553468acec48, raw/rectified convention and any software crop/resize.
- Whether marker is floor-mounted; measured top/bottom relative to lidar plane and base origin; width0.35m heightapproximately0.30m forwardapproximately1.40m remain approximate. Absolute y and uncertainties remain unknown, relativeleft0.15m is not absolute y.

## One held-out marker check after measurement

Coordinator selects a fresh marker placement not used to infer or measure pitch. Record actual full-marker ROI, measured placement/height and uncertainty, raw geometry, current local scan/time and TF. Confirm face spans lidar plane; no guessed rectangle. Compare existing Calibration.project pixels/sign/residuals with operator confirmation using the measured candidate only in task diagnostic, physical_verified=false. Do not fit candidate to prior bottom ROI, publish TF, enable static fallback or adjust K/D. Unverified time gates remain false rather than relabeling frozen/latest scans synchronized.

A single held-out check can reject gross pitch/sign inconsistency but cannot establish full-FOV intrinsic validity or an absent application error budget. Unknown mounting-axis relation or measurement uncertainty must remain unknown; no control range/readiness granted.

No helper or new transform framework added: existing range_route rigid/compose/inverse and Fusion Calibration.project already supply needed operations once measured axes/rotation are known. No experiment, device/model/network work performed. Calibration unchanged.
