# -*- coding: utf-8 -*-
"""
Created on Thu Oct  9 07:43:17 2025

@author: moaks
"""

import numpy as np
from scipy.interpolate import splprep, splev
import matplotlib.pyplot as plt

# Example: your original points, shape (N, 3)
points = np.array([
    [ -0.0617293, 5.711854800000001, 33.0201284 ],
    [ -0.032413199999999996, 6.3692007, 31.638922700000002 ],
    [ -0.09175080000000001, 6.5670943, 29.5741653 ],
    [ 0.0642838, 6.7975222, 28.338833899999997 ],
    [ -0.005249800000000001, 7.7770948, 27.3050998 ],
    [ -0.15875140000000001, 9.0559419, 26.2353795 ],
    [ -0.0049315, 10.1108365, 24.4078452 ],
    [ 0.0068087, 11.3906451, 22.440628200000003 ],
    [ -0.0090992, 12.188930800000001, 20.117103 ],
    [ 0.0080036, 12.647575000000002, 18.2116109 ],
    [ -0.009916300000000001, 13.046392600000003, 15.375995700000002 ],
    [ -0.0018472, 13.232778200000002, 12.7979464 ],
    [ 0.0059008, 13.2756665, 10.2634681 ],
    [ 0.013607300000000001, 12.9313154, 7.9074957 ],
    [ 0.0081548, 12.7447678, 5.777470300000001 ],
    [ -0.0049727, 12.2642977, 3.7269086000000002 ],
    [ 0.0030767, 11.685645300000001, 1.7804193000000001 ],
    [ 0.00042090000000000004, 11.335307499999999, 0.3159286 ],
    [ -0.0025541, 11.0528387, -2.0069861 ],
    [ -0.0014295000000000002, 10.737215, -4.5735678 ],
    [ -0.0030559000000000003, 10.7501721, -6.7692934 ],
    [ -8.8e-06, 10.8047576, -9.1849827 ],
    [ 0.0007274, 10.4813145, -11.5393699 ],
    [ -0.0004722, 10.366960200000001, -13.656268600000002 ]
])

# Step 1: Prepare the data (separate x, y, z)
x, y, z = points[:, 0], points[:, 1], points[:, 2]

# Step 2: Fit a parametric spline to the data
# s=0 for interpolation, increase for smoothing
tck, u = splprep([x, y, z], s=6)

# Step 3: Define new parameter values for resampling
# For example, 100 evenly spaced points between 0 and 1
u_fine = np.linspace(0, 1, 50)

# Step 4: Evaluate the spline at the new parameter values
x_fine, y_fine, z_fine = splev(u_fine, tck)

# Resampled smooth points
smoothed_points = np.vstack([x_fine, y_fine, z_fine]).T

# Optional: visualize
fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')
ax.plot(x, y, z, 'ro-', label='Original Points')
ax.plot(x_fine, y_fine, z_fine, 'b-', label='Smoothed Curve')
ax.legend()
plt.show()