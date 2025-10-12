# -*- coding: utf-8 -*-
"""
Created on Wed Oct  8 07:31:16 2025

@author: moaks
"""

import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import pandas as pd

# Load CSV
df = pd.read_csv(r"probe_transforms.csv", header=None)

data = df.to_numpy(dtype=np.float64)

# Setup plot
fig = plt.figure(figsize=(10, 10))
ax = fig.add_subplot(111, projection='3d')

# Axis vectors (homogeneous)
axis_length = 0.05
origin = np.array([0, 0, 0, 1])
x_vec = np.array([axis_length, 0, 0, 0])  # don't make it homogeneous for direction
y_vec = np.array([0, axis_length, 0, 0])
z_vec = np.array([0, 0, axis_length, 0])

# Store all origin points for scaling
all_origins = []

# Plot every Nth transformation
for row in data[::30]:
    mat = row.reshape((4, 4))

    # Transform origin
    origin_world = mat @ origin
    all_origins.append(origin_world[:3])

    # Get axes directions transformed (without adding translation)
    x_end = (mat @ np.hstack([x_vec[:3], 0]))[:3] + origin_world[:3]
    y_end = (mat @ np.hstack([y_vec[:3], 0]))[:3] + origin_world[:3]
    z_end = (mat @ np.hstack([z_vec[:3], 0]))[:3] + origin_world[:3]

    # Plot each axis
    ax.plot([origin_world[0], x_end[0]],
            [origin_world[1], x_end[1]],
            [origin_world[2], x_end[2]], c='r', linewidth=1.5)
    ax.plot([origin_world[0], y_end[0]],
            [origin_world[1], y_end[1]],
            [origin_world[2], y_end[2]], c='g', linewidth=1.5)
    ax.plot([origin_world[0], z_end[0]],
            [origin_world[1], z_end[1]],
            [origin_world[2], z_end[2]], c='b', linewidth=1.5)

# Set equal axis scale
all_origins = np.array(all_origins)
mins = all_origins.min(axis=0)
maxs = all_origins.max(axis=0)
ranges = maxs - mins
max_range = np.max(ranges)

mid_x = (maxs[0] + mins[0]) / 2
mid_y = (maxs[1] + mins[1]) / 2
mid_z = (maxs[2] + mins[2]) / 2

# Set limits to be equal in all directions
ax.set_xlim(mid_x - max_range / 2, mid_x + max_range / 2)
ax.set_ylim(mid_y - max_range / 2, mid_y + max_range / 2)
ax.set_zlim(mid_z - max_range / 2, mid_z + max_range / 2)

ax.set_box_aspect([1, 1, 1])  # Force aspect ratio

# Labels
ax.set_xlabel('X')
ax.set_ylabel('Y')
ax.set_zlabel('Z')
ax.set_title('Properly Scaled Coordinate Frames')
ax.view_init(elev=30, azim=45)

plt.tight_layout()
plt.show()