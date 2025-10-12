# -*- coding: utf-8 -*-
"""
Created on Fri Jul 11 07:44:57 2025

@author: moaks
"""

import nibabel as nib
import numpy as np
import os
from scipy.ndimage import binary_dilation



def mask_label_with_label(label_path_a, label_path_b):
    # Load label images
    label_a_img = nib.load(label_path_a)
    label_b_img = nib.load(label_path_b)

    label_a = label_a_img.get_fdata()
    label_b = label_b_img.get_fdata()

    # Ensure same shape
    if label_a.shape != label_b.shape:
        raise ValueError("Label volumes must have the same shape.")

    # Mask A with B (zero out A wherever B is zero)
    masked = np.where(label_b != 0, label_a, 0)

    # Save masked result
    masked_img = nib.Nifti1Image(masked.astype(np.uint8), affine=label_a_img.affine)
    # nib.save(masked_img, output_path)

    print(f"✅ Masked label saved to: {output_path}")
    return masked_img



def subtract_label_overlap(label_1_img, label_path_2, output_path, dilation_iters=0):
    # Load both label volumes
    # label_1_img = nib.load(label_path_1)
    label_2_img = nib.load(label_path_2)

    label_1_data = label_1_img.get_fdata()
    label_2_data = label_2_img.get_fdata()

    # Check for shape mismatch
    if label_1_data.shape != label_2_data.shape:
        raise ValueError("Label volumes must have the same shape.")

    # Find voxels where label 2 is non-zero (i.e., overlapping regions)
    overlap_mask = label_2_data != 0
    
    
    # Apply dilation if requested
    if dilation_iters > 0:
        overlap_mask = binary_dilation(overlap_mask, iterations=dilation_iters)
        
    
    

    # Replace overlapping voxels in label 1 with zero
    label_1_data[overlap_mask] = 0

    # Save the modified label 1 volume
    output_img = nib.Nifti1Image(label_1_data.astype(np.uint8), affine=label_1_img.affine)
    nib.save(output_img, output_path)
    print(f"✅ Overlap removed. Saved result to: {output_path}")
    
    
    
    
    
label_path_1 = r"C:\Users\moaks\OneDrive\Documents\Bitbucket\MCRay-Tracing\examples\ircad11\3Dircadb2.2\LABELLED_DICOM.nii.gz"
bone_mask = r"C:\Users\moaks\OneDrive\Documents\Bitbucket\MCRay-Tracing\examples\ircad11\3Dircadb2.2\bone_mask.nii.gz"

label_path_2 = r"C:\Users\moaks\OneDrive\Documents\Bitbucket\MCRay-Tracing\examples\ircad11\3Dircadb2.2\Spine_Labels_seg.nii.gz"
output_path = r"C:\Users\moaks\OneDrive\Documents\Bitbucket\MCRay-Tracing\examples\ircad11\3Dircadb2.2\bone_label_spine_subtracted.nii.gz"


bone_label = mask_label_with_label(label_path_1, bone_mask)

subtract_label_overlap(bone_label, label_path_2, output_path, dilation_iters=7)