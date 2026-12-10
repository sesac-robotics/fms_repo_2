"""Existing intrinsics only. No height prior, guessed ground plane or range."""
import hashlib
import math
from pathlib import Path
import cv2
import numpy as np
import yaml


class CalibratedGeometry:
    def __init__(self,path,expected_sha256,geometry_verified=False):
        data = Path(path).read_bytes()
        self.sha256 = hashlib.sha256(data).hexdigest()
        if self.sha256 != expected_sha256: raise ValueError('calibration hash mismatch')
        config = yaml.safe_load(data)
        self.size = (int(config['image_width']),int(config['image_height']))
        self.K = np.asarray(config['camera_matrix']['data'],dtype=float).reshape(3,3)
        self.D = np.asarray(config['distortion_coefficients']['data'],dtype=float)
        if config['distortion_model']!='plumb_bob' or not np.isfinite(self.K).all() or not np.isfinite(self.D).all() or min(self.K[0,0],self.K[1,1])<=0:
            raise ValueError('unsupported calibration')
        self.verified = geometry_verified

    def estimate(self,box,width,height):
        result = dict(bearing_rad=None,range_m=None,range_uncertainty_m=None,
            calibration_sha256=self.sha256,reason='no_validated_ground_plane_or_local_lidar_match')
        if (width,height)!=self.size:
            result['reason'] = 'calibration_resolution_mismatch'
            return result
        if not self.verified:
            result['reason'] = 'crop_flip_rectification_provenance_unverified'
            return result
        x = (box[0]+box[2])/2*width
        y = (box[1]+box[3])/2*height
        point = cv2.undistortPoints(np.array([[[x,y]]],dtype=float),self.K,self.D)[0,0]
        # Optical x right, z forward; robot yaw convention positive left.
        result['bearing_rad'] = math.atan2(-float(point[0]),1.)
        return result
