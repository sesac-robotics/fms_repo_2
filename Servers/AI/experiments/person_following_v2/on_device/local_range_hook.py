"""Local ROS Scan/TF -> existing Fusion route. No HTTP or motor imports."""
import hashlib
import json
from pathlib import Path
import sys
from types import SimpleNamespace
from application import load_module


class LocalRangeHook:
    def __init__(self,route_module,config_path):
        config=json.loads(Path(config_path).read_text())
        self.config=config
        self.cfg=config['fusion_config']
        if self.cfg.get('scan_bridge_url') or (self.cfg.get('static_extrinsic') or {}).get('enabled'):
            raise ValueError('only local ROS/current TF, no HTTP/static fallback')
        calibration=Path(self.cfg['calibration_yaml'])
        if hashlib.sha256(calibration.read_bytes()).hexdigest()!=config['calibration_sha256']:
            raise ValueError('actual calibration hash mismatch')
        path=Path(route_module).resolve(strict=True)
        sys.path.insert(0,str(path.parent))
        try: module=load_module(path,'existing_local_fusion_route')
        finally: sys.path.pop(0)
        from person_following.sensor_fusion.scan import ScanBuffer,RosScans
        from person_following.sensor_fusion.fusion import Fusion
        self.buffer=ScanBuffer(self.cfg)
        self.fusion=Fusion(self.cfg,config['association'],self.buffer)
        self.route=module.ExistingFusionRoute(self.fusion,config['calibration_manifest'])
        # Existing RosScans performs actual timestamped target_from_source TF
        # lookups, same topics/frame contract as W3 ros_local.py; no recorded TF.
        self.source=RosScans(self.cfg,self.buffer)

    def observe(self,image,metadata,selected,detections,target_id):
        with self.buffer.condition:
            scan=self.buffer.scans[-1] if self.buffer.scans else None
            snapshot=dict(scan_stamp_ns=scan.stamp_ns if scan else None,
                scan_receive_ns=scan.receive_ns if scan else None,
                scan_frame=scan.frame_id if scan else None,
                camera_from_scan=scan.camera_from_scan.tolist() if scan and scan.camera_from_scan is not None else None,
                base_from_scan=scan.base_from_scan.tolist() if scan and scan.base_from_scan is not None else None,
                tf_basis='existing RosScans lookup at representative scan timestamp',
                source='local ROS subscriptions only')
        result=dict(range_m=None,bearing_rad=None,range_uncertainty_m=None,
                    motion_authority=False,local_scan_snapshot=snapshot)
        if metadata is None:
            return dict(result,reason='owned_raw_metadata_required')
        if selected is None:
            return dict(result,reason='selected_target_unavailable')
        # No user flag may turn the current unverified raw lineage into calibrated
        # geometry. An audited per-frame producer must supply these attestations.
        if not metadata.get('consumer_image_convention',{}).get('calibration_geometry_verified'):
            return dict(result,reason='body_to_optical_flip_crop_calibration_lineage_unverified')
        mapped=metadata.get('validated_fusion_clock')
        if not mapped or mapped.get('uncertainty_ns') is None or mapped.get('clock_domain')!='unix_realtime_ns':
            return dict(result,reason='sensor_event_clock_mapping_uncertainty_unverified')
        h,w=image.shape[:2]
        pixel=lambda box:[v*s for v,s in zip(box,(w,h,w,h))]
        box=pixel(selected['bbox_xyxy'])
        rivals=[pixel(d['bbox_xyxy']) for d in detections if d is not selected]
        frame=SimpleNamespace(image=image,arrival=metadata['capture_received_monotonic_ns']/1e9,
            timestamp=mapped['capture_ns']/1e9,metadata=dict(capture_ns=mapped['capture_ns'],
            clock_domain=mapped['clock_domain'],receive_ns=mapped['receive_ns'],
            frame_id=metadata['frame_id'],camera_stream_epoch=metadata['owner_session']))
        observed=self.route.observe(frame,metadata,box,rivals,target_id,
            physical_calibration_verified=self.config.get('physical_calibration_verified') is True)
        result.update(observed)
        # Existing route has no total physical uncertainty budget. Diagnostic
        # association alone must not publish a numeric control range.
        if observed.get('range_m') is not None:
            result.update(diagnostic_range_m=observed['range_m'],diagnostic_bearing_rad=observed['bearing_rad'],
                          range_m=None,bearing_rad=None,reason='total_physical_range_uncertainty_unverified')
        return result

    def close(self): self.source.close()

    def marker_projection(self,image,metadata,phase):
        """Export existing projection even when calibration is unverified.

        Nearest current buffered scan is diagnostic-only unless existing match
        succeeds. Never relabel raw SensorTimestamp to make match pass.
        """
        import time
        row=dict(frame_id=metadata['frame_id'],owner_session=metadata['owner_session'],
            phase=phase,image_size=[image.shape[1],image.shape[0]],
            calibration_sha256=self.config['calibration_sha256'],sensor_sync_valid=False,
            current_tf_verified=False,projected_points=[],physical_calibration_verified=False,
            control_readiness=False,geometry=metadata['geometry'],
            actual_camera_configuration=metadata['actual_camera_configuration'],
            sensor_timestamp_ns=metadata['sensor_timestamp_ns'],
            capture_received_monotonic_ns=metadata['capture_received_monotonic_ns'])
        mapped=metadata.get('validated_fusion_clock')
        scan=None
        if mapped and mapped.get('uncertainty_ns') is not None:
            frame=SimpleNamespace(image=image,arrival=metadata['capture_received_monotonic_ns']/1e9,
                metadata=dict(capture_ns=mapped['capture_ns'],clock_domain=mapped['clock_domain']))
            scan,delta,reason,_=self.fusion.match(frame)
            row.update(sensor_sync_valid=scan is not None and reason is None,sync_reason=reason,scan_delta_ms=delta)
        else: row['sync_reason']='sensor_event_clock_mapping_uncertainty_unverified'
        if scan is None:
            with self.buffer.condition:
                scan=self.buffer.scans[-1] if self.buffer.scans else None
            row['scan_selection']='latest-buffered-diagnostic-not-synchronized'
        else: row['scan_selection']='existing-Fusion.match'
        if scan is None:
            return dict(row,reason='local_scan_unavailable',scan_stamp_ns=None)
        row.update(scan_stamp_ns=scan.stamp_ns,scan_receive_ns=scan.receive_ns,
            scan_age_monotonic_ms=(time.monotonic()-scan.received)*1000,
            scan_frame=scan.frame_id,tf_basis='RosScans current representative timestamp lookup')
        if scan.camera_from_scan is None or scan.base_from_scan is None:
            return dict(row,reason='current_tf_unavailable')
        row.update(current_tf_verified=True,camera_from_scan=scan.camera_from_scan.tolist(),
            base_from_scan=scan.base_from_scan.tolist())
        projection=self.fusion.calibration.project(scan,scan.camera_from_scan,scan.base_from_scan)
        row['projected_points']=[dict(scan_index=int(index),pixel=[float(v) for v in pixel],
            base_xy_m=[float(v) for v in point[:2]]) for index,pixel,point in
            zip(projection.index,projection.pixel,projection.base)]
        row['reason']='diagnostic-projection-only-no-physical-calibration-authority'
        return row
