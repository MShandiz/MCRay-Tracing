# -*- coding: utf-8 -*-
"""
Created on Wed Jul 23 23:20:00 2025

@author: moaks
"""

import os
import numpy as np
import plotly.graph_objects as go
from PIL import Image
import base64
from io import BytesIO
from plotly.offline import plot
import cv2  # for contour extraction
import trimesh
from scipy.spatial.transform import Rotation as R

import open3d as o3d
from sklearn.neighbors import NearestNeighbors

# --- Configuration ---
image_folder = r'C:\Users\moaks\OneDrive\Documents\Bitbucket\MCRay-Tracing\examples\verse2020\ultrasound\SSM_0000\labels'          # <-- UPDATE THIS
csv_path = r"C:\Users\moaks\OneDrive\Documents\Bitbucket\MCRay-Tracing\examples\verse2020\ultrasound\SSM_0000\probe_transforms.csv"      # <-- UPDATE THIS
image_prefix = 'label_image_'
image_suffix = '.png'


# --- Load matrices ---
matrices = np.loadtxt(csv_path, delimiter=',')

fig = go.Figure()




def interpolate_upsample_PCD(points, target_n=4096, k=2):
    """
    Interpolates a point cloud to reach exactly `target_n` points by interpolating
    only in the Z direction between nearest neighbors.

    Args:
        points (np.ndarray): Input point cloud (N, 3), where N < target_n
        target_n (int): Desired number of points
        k (int): Number of nearest neighbors to consider (default: 2)

    Returns:
        np.ndarray: Interpolated point cloud (target_n, 3)
    """
    current_n = points.shape[0]
    if current_n >= target_n:
        return points[:target_n]

    # Nearest neighbor search
    nbrs = NearestNeighbors(n_neighbors=k+1, algorithm='auto').fit(points)
    distances, indices = nbrs.kneighbors(points)

    interpolated_points = []
    needed = target_n - current_n

    for _ in range(needed):
        # Pick random base point
        base_idx = np.random.randint(0, current_n)
        base_point = points[base_idx]

        # Choose a neighbor
        neighbor_idx = np.random.choice(indices[base_idx][1:])  # skip self
        neighbor_point = points[neighbor_idx]

        # Interpolate only Z
        alpha = np.random.uniform(0, 1)
        z_interp = base_point[2] * (1 - alpha) + neighbor_point[2] * alpha

        # Keep X and Y from base_point
        new_point = np.array([base_point[0], base_point[1], z_interp])
        interpolated_points.append(new_point)

    interpolated_points = np.array(interpolated_points)
    upsampled = np.vstack([points, interpolated_points])
    
    return upsampled















def threshold_segment(img, threshold=128):
    """Simple binary thresholding"""
    return (img > threshold).astype(np.uint8)

# def process_slice(slice_image, x_grid, y_grid, z_grid):
#     """Extract contour vertices from image and map to 3D"""
#     binary_slice = threshold_segment(slice_image, threshold=0)
#     contours, _ = cv2.findContours(binary_slice, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

#     contour_traces = []
#     for contour in contours:
#         if len(contour) < 3:
#             continue  # skip small blobs

#         xs, ys, zs = [], [], []
#         for point in contour[:, 0, :]:
            
#             # px, py = point[0], point[1]
#             px, py = int(round(point[0])), int(round(point[1]))
            
#             # Clamp to bounds
#             px = np.clip(px, 0, slice_image.shape[1] - 1)
#             py = np.clip(py, 0, slice_image.shape[0] - 1)
            
#             real_x = x_grid[py, px]
#             real_y = y_grid[py, px]
#             real_z = z_grid[py, px]
#             xs.append(real_x)
#             ys.append(real_y)
#             zs.append(real_z)

#         trace = go.Scatter3d(
#             x=xs, y=ys, z=zs,
#             mode='lines',
#             line=dict(color='red', width=3),
#             showlegend=False
#         )
#         contour_traces.append(trace)
    
#     return contour_traces


# def extract_contour_points(slice_image, x_grid, y_grid, z_grid):
#     binary_slice = threshold_segment(slice_image, threshold=0)
#     contours, _ = cv2.findContours(binary_slice, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

#     xs, ys, zs = [], [], []

#     for contour in contours:
#         if len(contour) < 3:
#             continue
#         for point in contour[:, 0, :]:
#             px, py = int(round(point[0])), int(round(point[1]))
#             px = np.clip(px, 0, slice_image.shape[1] - 1)
#             py = np.clip(py, 0, slice_image.shape[0] - 1)
#             xs.append(x_grid[py, px])
#             ys.append(y_grid[py, px])
#             zs.append(z_grid[py, px])
#     return xs, ys, zs


def extract_contour_points_multiclass(slice_image, x_grid, y_grid, z_grid):
    unique_labels = np.unique(slice_image)
    unique_labels = unique_labels[unique_labels != 0]  # Skip background if 0 is background

    xs, ys, zs, labels = [], [], [], []

    for label in unique_labels:
        # Create a binary mask for the current label
        binary_slice = np.uint8(slice_image == label) * 255

        # Extract contours for this class
        contours, _ = cv2.findContours(binary_slice, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        for contour in contours:
            if len(contour) < 3:
                continue
            for point in contour[:, 0, :]:
                px, py = int(round(point[0])), int(round(point[1]))
                px = np.clip(px, 0, slice_image.shape[1] - 1)
                py = np.clip(py, 0, slice_image.shape[0] - 1)

                xs.append(x_grid[py, px])
                ys.append(y_grid[py, px])
                zs.append(z_grid[py, px])
                labels.append(label)  # Save the class label

    return np.array(xs), np.array(ys), np.array(zs), np.array(labels)




def get_image_plane(image_path, matrix, image_size=1.0):
    
    target_size = (125, 100)  # Resize to this resolution (width, height)

    if not os.path.exists(image_path):
        raise FileNotFoundError(f"Image not found: {image_path}")
    
    img = Image.open(image_path).convert('L').resize(target_size, Image.NEAREST)
    
    img_np = np.array(img)
    height, width = img_np.shape


    # from MCRay_Tracing repo, rfimage.h
    ratio = 0.385
    scaling = 0.1
    resize= 500/125
    
    
    transducer_amplitude = np.pi/3 #60  degree
    transducer_radius = 30
    transducer_pose_to_image= (transducer_radius * 2 * np.cos(transducer_amplitude/2)) * scaling

    pixel_spacing = scaling * resize * ratio

    x_coords = (np.arange(width) - width / 2) * pixel_spacing 
    y_coords = - (np.arange(height) + height / 2) * pixel_spacing + transducer_pose_to_image



    # # Create 2D grid in image plane coordinates (centered at origin)
    # y_coords = np.linspace(-image_size / 2, image_size / 2, height)
    # x_coords = np.linspace(-image_size / 2, image_size / 2, width)
    xv, yv = np.meshgrid(x_coords, y_coords)
    zv = np.zeros_like(xv)

    # Stack to shape (H*W, 4) in homogeneous coordinates
    coords = np.stack([xv, yv, zv, np.ones_like(xv)], axis=-1)  # shape (H, W, 4)




    # Extract the 3x3 rotation matrix
    rotation_matrix = matrix[:3, :3]
    
    # Create a Rotation object
    r = R.from_matrix(rotation_matrix)
    
    # Extract Euler angles (you can specify the order, e.g., 'xyz', 'zyx', etc.)
    euler_angles = r.as_euler('xyz', degrees=True)  # Change to radians=False if you want radians
    
    print("Euler angles (degrees):", euler_angles)





    # Apply transformation matrix to each point
    coords_world = coords @ matrix.T  # (H, W, 4)
    xw = coords_world[..., 0]
    yw = coords_world[..., 1]
    zw = coords_world[..., 2]
    
    

    return xw, yw, zw, img_np







bone_mesh = trimesh.load_mesh(r"C:\Users\moaks\OneDrive\Documents\Bitbucket\MCRay-Tracing\examples\verse2020\labels\MESHES_OBJ\frame_0000_scale.obj")



# Accumulators for point cloud
accum_xs, accum_ys, accum_zs, accum_lbl = [], [], [], []
# save_every_n = 2  # adjust as needed
output_folder = "point_cloud_batches"
os.makedirs(output_folder, exist_ok=True)


# --- Loop over all images ---
for i, flat_matrix in enumerate(matrices):
    image_name = f"{image_prefix}{i}{image_suffix}"
    image_path = os.path.join(image_folder, image_name)

    if not os.path.exists(image_path):
        continue

    matrix = flat_matrix.reshape(4, 4)
    xw, yw, zw, img_np = get_image_plane(image_path, matrix)

    fig.add_surface(
        x=xw,
        y=yw,
        z=zw,
        surfacecolor=img_np,
        colorscale='gray',
        cmin=0, cmax=1,
        opacity=0.65,
        showscale=False,
    )
    
    
    fig.add_trace(go.Mesh3d(
        x=bone_mesh.vertices[:, 0],  # X coordinates of vertices
        y=bone_mesh.vertices[:, 1],  # Y coordinates of vertices
        z=bone_mesh.vertices[:, 2],  # Z coordinates of vertices
        i=bone_mesh.faces[:, 0],     
        j=bone_mesh.faces[:, 1],     
        k=bone_mesh.faces[:, 2],
        opacity=1.0,      # Opacity of the mesh
        color='silver',  # Color of the mesh
        colorscale='Gray', 
        showlegend=False,
        showscale=False)
    )
            
    
    
    # # Extract + map contours
    # slice_z = np.mean(zw)  # or just zw[0,0] since it's constant
    # contour_traces = process_slice((img_np ).astype(np.uint8), xw, yw, zw)
    # for trace in contour_traces:
    #     fig.add_trace(trace)

    #     print(f"Added: {image_name}")
    

    
    # Extract points from contours
    xs, ys, zs, lbl = extract_contour_points_multiclass(img_np.astype(np.uint8), xw, yw, zw)
    accum_xs.extend(xs)
    accum_ys.extend(ys)
    accum_zs.extend(zs)
    accum_lbl.extend(lbl)

    # Display in 3D (optional)
    point_cloud_trace = go.Scatter3d(
        x=xs, y=ys, z=zs,
        mode='markers',
        marker=dict(size=2, color='blue', opacity=0.8),
        name=f'Slice {i}'
    )
    fig.add_trace(point_cloud_trace)

    # Save every n slices
    # if (i + 1) % save_every_n == 0:
points_np = np.column_stack((accum_xs, accum_ys, accum_zs))  # shape (N, 3)



# Create Open3D point cloud
pcd = o3d.geometry.PointCloud()
pcd.points = o3d.utility.Vector3dVector(points_np)

# Estimate normals (you can adjust search radius or k-nearest neighbors)
pcd.estimate_normals(search_param=o3d.geometry.KDTreeSearchParamKNN(knn=50))

# Optionally orient the normals consistently
pcd.orient_normals_consistent_tangent_plane(k=1000)

# Access normals as a NumPy array
normals = np.asarray(pcd.normals)



# Convert accumulated lists to a 2D NumPy array with shape (N, 4)
data = np.column_stack((points_np, normals, accum_lbl))

# Save to a .txt file
np.savetxt('partial_spine_pcd.txt', data, fmt='%.4f', delimiter='\t', comments='')



# Upsample if needed
if points_np.shape[0] < 4096:
    points_np = interpolate_upsample_PCD(points_np)

# # --- Normalize Point Cloud ---
# centroid = np.mean(points_np, axis=0)
# points_np -= centroid  # Center at origin

# max_dist = np.max(np.linalg.norm(points_np, axis=1)) * 2
# points_np /= max_dist  # Scale to unit sphere

# # --- Save normalized point cloud and metadata ---
# output_path = os.path.join(output_folder, f"point_cloud_batch_{i+1}.npz")
# np.savez(output_path, points=points_np, centroid=centroid, scale=max_dist)


# Create point cloud object
pcd = o3d.geometry.PointCloud()
pcd.points = o3d.utility.Vector3dVector(points_np)  # points_np shape: (N, 3)
# Save to .ply
o3d.io.write_point_cloud("output_point_cloud.ply", pcd)

# print(f"Saved: {output_path}")

# Clear for next batch
accum_xs, accum_ys, accum_zs = [], [], []






# --- Plot layout ---
fig.update_layout(
    scene=dict(
        xaxis_title='X',
        yaxis_title='Y',
        zaxis_title='Z',
        aspectmode='data'
    ),
    title="3D Image Poses (Image as Planes in 3D)",
)


plot(fig)
fig.show()
