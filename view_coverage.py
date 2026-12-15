
import open3d as o3d

cloud = o3d.io.read_point_cloud("output/coverage_samples.ply")

print(cloud)
print("Green = covered; red = uncovered")

o3d.visualization.draw_geometries(
    [cloud],
    window_name="Aircraft Surface Coverage",
)
