import numpy as np
import trimesh
import json


def intersect_triangle_with_plane_x(v0, v1, v2, plane_x):
    """
    Intersect triangle with plane X = plane_x.
    Returns two intersection points if the triangle crosses the plane.
    """
    intersections = []
    verts = [v0, v1, v2]
    for i in range(3):
        a = verts[i]
        b = verts[(i + 1) % 3]
        if (a[0] - plane_x) * (b[0] - plane_x) < 0:  # edge crosses X=plane_x
            t = (plane_x - a[0]) / (b[0] - a[0])
            point = a + t * (b - a)
            intersections.append(point)
    return intersections if len(intersections) == 2 else None



# --- Parameters ---
slice_x = 0.0       # ZX-plane at this Y-value
z1 = -187.0          # Minimum Z
z2 = 400.0           # Maximum Z
step_mm = 30.0       # Step size in mm

obj_path = r"C:\Users\moaks\OneDrive\Documents\Bitbucket\MCRay-Tracing\examples\verse2020\labels\MESHES_OBJ\verse631\skin.obj"

# Load the mesh from an OBJ file
mesh = trimesh.load(obj_path, force='mesh')

# For each face, check if all 3 vertices are in negative Y
mask = []


for face in mesh.faces:
    v0, v1, v2 = mesh.vertices[face]
    if not (v0[1] < 0 and v1[1] < 0 and v2[1] < 0):  # Keep if any vertex is Y >= 0
        mask.append(True)
    else:
        mask.append(False)

# Apply the mask to keep only wanted faces
filtered_faces = mesh.faces[mask]

# Create new mesh with filtered faces
cleaned_mesh = trimesh.Trimesh(vertices=mesh.vertices, faces=filtered_faces)



# Collect intersection segments
intersection_points = []

for face in cleaned_mesh.faces:
    v0, v1, v2 = cleaned_mesh.vertices[face]
    result = intersect_triangle_with_plane_x(v0, v1, v2, slice_x)
    if result:
        intersection_points.extend(result)

# Convert to numpy array
intersection_points = np.array(intersection_points)

# Filter by Z and positive X (optional, or remove if not needed)
filtered_points = [p for p in intersection_points if z1 <= p[2] <= z2 and p[0] > 0]

# Sort by Z and subsample every step_mm
filtered_points = sorted(filtered_points, key=lambda p: p[2])
sampled_points = []
last_z = None

for p in filtered_points:
    if last_z is None or abs(p[2] - last_z) >= step_mm:
        sampled_points.append(p)
        last_z = p[2]


scale = 0.1
sampled_points = np.array(sampled_points) * scale + [0.0, 5.0, 0] 

# Sort by Z descending
sampled_points_sorted = sorted(sampled_points, key=lambda p: p[2], reverse=True)

# Convert to list of lists
sampled_points_list = [p.tolist() for p in sampled_points_sorted]

print(json.dumps(sampled_points_list, indent=2))

