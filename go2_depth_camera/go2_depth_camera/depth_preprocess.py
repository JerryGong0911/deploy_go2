"""Depth preprocessing shared by every depth source.

The RealSense node on the robot and the MuJoCo camera in simulation must both
call preprocess_depth() so the policy sees the same input. This module only
depends on numpy and cv2 (no ROS), so the simulator can import it directly.

Steps:
  1. crop crop_{top,bottom,left,right} pixels
  2. invalid pixels (<= 0, NaN, inf) -> far_clip
  3. clip to [near_clip, far_clip]
  4. resize to out_width x out_height (cv2.INTER_AREA / cv2.INTER_NEAREST)
  5. normalize (optional): (d - near_clip) / (far_clip - near_clip) -> [0, 1],
     otherwise the output stays in meters
"""

from dataclasses import dataclass

import cv2
import numpy as np

INTERPOLATIONS = {
    'area': cv2.INTER_AREA,
    'nearest': cv2.INTER_NEAREST,
}


@dataclass(frozen=True)
class DepthPreprocessConfig:
    """Preprocessing parameters; the field names are also the ROS parameter
    names of the depth nodes. The defaults are placeholders: the values must
    match what the policy was trained with."""

    crop_top: int = 0       # [px] of the input image
    crop_bottom: int = 0
    crop_left: int = 0
    crop_right: int = 0
    out_width: int = 64
    out_height: int = 36
    interpolation: str = 'area'  # 'area' | 'nearest'
    near_clip: float = 0.1  # [m]
    far_clip: float = 2.0   # [m]
    normalize: bool = True

    def __post_init__(self):
        if min(self.crop_top, self.crop_bottom, self.crop_left, self.crop_right) < 0:
            raise ValueError('crop values must be >= 0')
        if self.out_width <= 0 or self.out_height <= 0:
            raise ValueError('out_width / out_height must be > 0')
        if not 0.0 <= self.near_clip < self.far_clip:
            raise ValueError('need 0 <= near_clip < far_clip')
        if self.interpolation not in INTERPOLATIONS:
            raise ValueError(
                f"interpolation must be one of {sorted(INTERPOLATIONS)}, "
                f"got '{self.interpolation}'")

    def check_input_size(self, width, height):
        """Raises ValueError if the crop does not fit a width x height image."""
        if (width - self.crop_left - self.crop_right <= 0
                or height - self.crop_top - self.crop_bottom <= 0):
            raise ValueError(
                f'crop does not fit into the {width}x{height} depth image')


def preprocess_depth(depth, cfg):
    """depth: (H, W) depth in meters, 0 / NaN / inf = invalid.

    Returns a float32 (out_height, out_width) array.
    """
    depth = np.asarray(depth)
    if depth.ndim != 2:
        raise ValueError(f'expected a (H, W) depth image, got shape {depth.shape}')
    h, w = depth.shape
    cfg.check_input_size(w, h)

    d = depth[cfg.crop_top:h - cfg.crop_bottom,
              cfg.crop_left:w - cfg.crop_right].astype(np.float32)
    d[~(np.isfinite(d) & (d > 0.0))] = cfg.far_clip
    np.clip(d, cfg.near_clip, cfg.far_clip, out=d)

    d = cv2.resize(d, (cfg.out_width, cfg.out_height),
                   interpolation=INTERPOLATIONS[cfg.interpolation])
    if d.ndim == 1:  # cv2 drops a singleton dimension for 1-pixel outputs
        d = d.reshape(cfg.out_height, cfg.out_width)
    np.clip(d, cfg.near_clip, cfg.far_clip, out=d)  # float rounding

    if cfg.normalize:
        d = (d - cfg.near_clip) / (cfg.far_clip - cfg.near_clip)
    return d.astype(np.float32, copy=False)
