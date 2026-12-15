from pathlib import Path
import numpy as np
import trimesh

def reconstruct_world_points(points_sensor_frame, estimated_position, estimated_rotation):
    """Transform sensor-frame measurements using only the estimated sensor pose."""
    points_sensor_frame = np.asarray(points_sensor_frame, dtype=float).reshape(-1, 3)
    if len(points_sensor_frame) == 0:
        return np.empty((0, 3), dtype=float)
    return points_sensor_frame @ np.asarray(estimated_rotation).T + np.asarray(estimated_position)

def export_ply(points, path):
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    if len(points) == 0:
        raise RuntimeError("No sensor returns were generated; refusing to write an empty PLY.")
    cloud = trimesh.points.PointCloud(points)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    cloud.export(path)
    return len(points)
