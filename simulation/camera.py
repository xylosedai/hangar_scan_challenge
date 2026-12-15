from dataclasses import dataclass
import numpy as np

@dataclass
class CameraSpec:
    horizontal_fov_deg: float = 90.0
    vertical_fov_deg: float = 60.0
    width: int = 64
    height: int = 48
    min_range_m: float = 0.5
    max_range_m: float = 70.0
    range_noise_sigma_m: float = 0.010
    pose_position_sigma_m: float = 0.005
    pose_angle_sigma_deg: float = 0.10

def look_at_rotation(position, target):
    """Return camera-to-world rotation; camera local +Z points at target."""
    p = np.asarray(position, dtype=float)
    t = np.asarray(target, dtype=float)
    forward = t - p
    forward /= np.linalg.norm(forward)
    world_up = np.array([0.0, 0.0, 1.0])
    if abs(np.dot(forward, world_up)) > 0.98:
        world_up = np.array([0.0, 1.0, 0.0])
    right = np.cross(forward, world_up)
    right /= np.linalg.norm(right)
    up = np.cross(right, forward)
    up /= np.linalg.norm(up)
    return np.column_stack((right, up, forward))

def camera_rays(position, rotation, spec: CameraSpec):
    """Create world-frame pinhole rays through pixel centers."""
    xs = (np.arange(spec.width) + 0.5) / spec.width * 2.0 - 1.0
    ys = 1.0 - (np.arange(spec.height) + 0.5) / spec.height * 2.0
    xx, yy = np.meshgrid(xs, ys)
    tx = np.tan(np.deg2rad(spec.horizontal_fov_deg) / 2.0)
    ty = np.tan(np.deg2rad(spec.vertical_fov_deg) / 2.0)
    local = np.stack((xx * tx, yy * ty, np.ones_like(xx)), axis=-1)
    local /= np.linalg.norm(local, axis=-1, keepdims=True)
    directions = local.reshape(-1, 3) @ np.asarray(rotation).T
    origins = np.repeat(np.asarray(position, dtype=float)[None, :], len(directions), axis=0)
    return origins, directions

def perturb_pose(position, rotation, spec: CameraSpec, rng):
    """Create a noisy estimated pose, independent of the true pose."""
    p_est = np.asarray(position, dtype=float) + rng.normal(
        0.0, spec.pose_position_sigma_m, size=3
    )
    angle = np.deg2rad(spec.pose_angle_sigma_deg)
    delta = rng.normal(0.0, angle, size=3)
    # Small-angle XYZ rotation approximation is adequate for this prototype.
    rx, ry, rz = delta
    Rx = np.array([[1,0,0],[0,np.cos(rx),-np.sin(rx)],[0,np.sin(rx),np.cos(rx)]])
    Ry = np.array([[np.cos(ry),0,np.sin(ry)],[0,1,0],[-np.sin(ry),0,np.cos(ry)]])
    Rz = np.array([[np.cos(rz),-np.sin(rz),0],[np.sin(rz),np.cos(rz),0],[0,0,1]])
    return p_est, np.asarray(rotation) @ Rz @ Ry @ Rx
