# -*- coding: utf-8 -*-
"""
Created on Tue Oct  7 07:53:24 2025

@author: moaks
"""
# import open3d as o3d
# import numpy as np
# import pickle
# import matplotlib.pyplot as plt

# with open(r"\\wsl.localhost\Ubuntu\home\mohsen\pointnext\data\ShapeNetPart\shapenetcore_partanno_segmentation_benchmark_v0_normal\processed\test_2048_fps.pkl", 'rb') as f:
#     data, cles = pickle.load(f)



# geometries = []

# for i in range(10):
#     point_set = data[i][:, :6]
#     seg = data[i][:, 6].astype(np.int64)
#     points = point_set[:, 0:3]

#     # Optional: apply a small offset to separate clouds in space (if too overlapping)
#     # offset = np.array([i * 0.1, 0, 0])  # Shift each cloud slightly in X
#     # points += offset

#     num_labels = np.max(seg) + 1
#     colors = plt.get_cmap("tab20")(seg % 20)[:, :3]

#     pcd = o3d.geometry.PointCloud()
#     pcd.points = o3d.utility.Vector3dVector(points)
#     pcd.colors = o3d.utility.Vector3dVector(colors)

#     geometries.append(pcd)

#     # Convert point cloud to mesh-like format for .obj
#     with open(f"pointcloud_{i}.obj", "w") as f:
#         for p, c in zip(points, colors):
#             r, g, b = (c * 255).astype(int)
#             f.write(f"v {p[0]} {p[1]} {p[2]} {r} {g} {b}\n")



# # === Visualize all 10 point clouds together ===
# o3d.visualization.draw_geometries(geometries)

import numpy as np
import open3d as o3d
import matplotlib.pyplot as plt

# # === 1. Load data from .txt ===
# data = np.loadtxt(r"\\wsl$\Ubuntu\home\mohsen\pointnext\data\ShapeNetPart\shapenetcore_partanno_segmentation_benchmark_v0_normal\02691156\2b99e54070c8b6d466cf1b4a8fc3914e.txt")  # Replace with your actual filename

data = np.loadtxt(r"C:\Users\moaks\OneDrive\Documents\Bitbucket\MCRay-Tracing\examples\verse2020\ultrasound\partial_spine_pcd\pcd_image_0000.txt")
points = data[:, 0:3]
normals = data[:, 3:6]
labels = data[:, 6].astype(np.int32)

# === 2. Assign colors from segmentation labels ===
cmap = plt.get_cmap("tab20")  # Colormap with 20 colors
colors = cmap(labels % 20)[:, :3]  # Ignore alpha channel

# === 3. Create PointCloud in Open3D ===
pcd = o3d.geometry.PointCloud()
pcd.points = o3d.utility.Vector3dVector(points)
pcd.normals = o3d.utility.Vector3dVector(normals)
pcd.colors = o3d.utility.Vector3dVector(colors)

# with open("pointcloud_.obj", "w") as f:
#     for p, c in zip(points, colors):
#         r, g, b = (c * 255).astype(int)
#         f.write(f"v {p[0]} {p[1]} {p[2]} {r} {g} {b}\n")

# # === 4. Visualize ===
# o3d.visualization.draw_geometries([pcd])



# Visualize with normals
o3d.visualization.draw_geometries(
    [pcd],
    point_show_normal=False,
    window_name='Point Cloud with Normals',
    width=800,
    height=600,
    mesh_show_back_face=True
)
