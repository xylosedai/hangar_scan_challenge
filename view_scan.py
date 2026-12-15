import open3d as o3d

cloud = o3d.io.read_point_cloud("output/scan.ply")

print(cloud)
print("Bounds:")
print(cloud.get_min_bound())
print(cloud.get_max_bound())

o3d.visualization.draw_geometries(
    [cloud],
    window_name="Hangar Scan - First Result"
)
