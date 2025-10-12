# -*- coding: utf-8 -*-
"""
Created on Thu Jul 10 07:39:50 2025

@author: moaks
"""

import nibabel as nib
import numpy as np
from skimage import measure
import pyvista as pv
import os

def nifti_to_vtk_all_labels(nifti_path, output_dir):
    # Load NIfTI image
    img = nib.load(nifti_path)
    data = img.get_fdata()
    affine = img.affine

    # Find all unique labels except background (assumed 0)
    labels = np.unique(data)
    labels = labels[labels != 0]  # skip background

    print(f"Found labels: {labels}")

    os.makedirs(output_dir, exist_ok=True)

    for label_value in labels:
        print(f"Processing label: {label_value}")
        binary_mask = (data == label_value).astype(np.uint8)

        if binary_mask.sum() == 0:
            print(f"⚠️  No voxels found for label {label_value}, skipping.")
            continue

        # Extract surface with marching cubes
        verts, faces, normals, _ = measure.marching_cubes(np.squeeze(binary_mask), level=0.5)

        # Convert to world coordinates
        verts_hom = np.c_[verts, np.ones(len(verts))]  # Add 1 for affine transform
        verts_world = (affine @ verts_hom.T).T[:, :3]
        
        
        # ✅ Negate X and Y to mirror mesh
        verts_world[:, 0] *= -1  # negate X
        verts_world[:, 1] *= -1  # negate Y

        # Convert faces for PyVista
        faces_pv = np.hstack([[3] + list(face) for face in faces]).astype(np.int32)

        # Create PyVista mesh and save
        mesh = pv.PolyData(verts_world, faces_pv)
        mesh.compute_normals(inplace=True)

        vtk_filename = os.path.join(output_dir, f"Verteb_{int(label_value)}.vtk")
        mesh.save(vtk_filename)
        print(f"✅ Saved VTK: {vtk_filename}")
    

# Example usage
nifti_path = r"C:\Users\moaks\OneDrive\Documents\Bitbucket\MCRay-Tracing\examples\verse2020\labels\spines2\sub-verse631_0000.nii.gz"
output_dir  = r"C:\Users\moaks\OneDrive\Documents\Bitbucket\MCRay-Tracing\examples\verse2020\labels\MESHES_VTK\verse631"


nifti_to_vtk_all_labels(nifti_path, output_dir)