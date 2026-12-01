"""Adjustable FIRST-PASS RGB camera settings for an R550-class small car.

These values are design assumptions, not verified R550 manufacturer specs.
All positions are metres in the robot's base-link frame (+X forward).
"""
from dataclasses import asdict, dataclass
import math


@dataclass(frozen=True)
class RGBCamera:
    width: int = 640
    height: int = 360
    fps: int = 10
    horizontal_fov_rad: float = math.pi / 2
    mount_x_m: float = 0.48
    mount_y_m: float = 0.0
    mount_z_above_base_m: float = 0.16
    pitch_rad: float = -0.08
    near_m: float = 0.08
    far_m: float = 30.0

    def to_dict(self):
        d = asdict(self)
        d['horizontal_fov_deg'] = round(math.degrees(self.horizontal_fov_rad), 1)
        d['pitch_deg'] = round(math.degrees(self.pitch_rad), 1)
        d['status'] = 'provisional R550-class setting; calibrate to the actual R550 RGB camera'
        return d


RGB = RGBCamera()
