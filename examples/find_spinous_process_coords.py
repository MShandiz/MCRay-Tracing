import nibabel as nib
import numpy as np
import json

def find_spinous_process_coordinates(label_volume, affine):
    labels = np.unique(label_volume)
    labels = labels[labels != 0]  # Exclude background

    spinous_process_coords_mm  = {}

    for label in labels:
        # Get all voxel indices where this label is present
        coords = np.argwhere(label_volume == label)

        # Find the voxel with the maximum Y (posterior-most in axial slice)
        max_y_idx = np.argmin(coords[:, 1])  # Y is the second axis (Z, Y, X)
        voxel_coord = coords[max_y_idx]
        
        voxel_coord_zyx = np.array([voxel_coord[0], voxel_coord[1], voxel_coord[2], 1])
        real_world_coord = affine @ voxel_coord_zyx  # Apply affine transformation
        

        # ✅ Negate X and Y to mirror mesh
        real_world_coord[0] *= -1  # negate X
        real_world_coord[1] *= -1  # negate Y
        
    
        scale = 0.1 # because of scaling in MCRay-Tracing
        spinous_process_coords_mm[label] =( real_world_coord[:3] * scale) + [3, 7.0, 0] # shift 3 cm in y direction because of skin

    return spinous_process_coords_mm


def format_spinous_coords_for_printing(spinous_process_coords_mm):
    # Sort by label if you want consistent output order
    sorted_coords = [
        list(spinous_process_coords_mm[label])
        for label in sorted(spinous_process_coords_mm.keys())
    ]

    # Pretty-print as JSON-style array
    print(json.dumps(sorted_coords, indent=2))

# Load the two label volumes
label_path = r"C:\Users\moaks\OneDrive\Documents\Bitbucket\MCRay-Tracing\examples\verse2020\labels\spines2\sub-verse631_0000.nii.gz"

img = nib.load(label_path)
label_volume = img.get_fdata()
affine = img.affine  # 4x4 matrix

spinous_coords_mm = find_spinous_process_coordinates(label_volume, affine)

format_spinous_coords_for_printing(spinous_coords_mm)


