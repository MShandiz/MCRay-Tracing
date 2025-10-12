# -*- coding: utf-8 -*-
"""
Created on Tue Jul 15 07:32:45 2025

@author: moaks
"""

import nibabel as nib
import numpy as np

# Load the two label volumes
label1_path = r"C:\Users\moaks\OneDrive\Documents\Bitbucket\MCRay-Tracing\examples\verse2020\labels\skins\sub-verse631_skin.nii"
label2_path = r"C:\Users\moaks\OneDrive\Documents\Bitbucket\MCRay-Tracing\examples\verse2020\labels\spines2\sub-verse631_0000.nii.gz"

label1_img = nib.load(label1_path)
label2_img = nib.load(label2_path)

label1_data = np.squeeze(label1_img.get_fdata()).astype(np.int32)
label2_data = np.squeeze(label2_img.get_fdata()).astype(np.int32)

# Combine: default to label1, overwrite with label2 wherever label2 is non-zero
combined_data = np.where(label2_data != 0, label2_data, label1_data)

# Save the combined result
combined_img = nib.Nifti1Image(combined_data, affine=label1_img.affine, header=label1_img.header)
nib.save(combined_img, r"C:\Users\moaks\OneDrive\Documents\Bitbucket\MCRay-Tracing\examples\verse2020\labels\merged_spine_skin\sub-verse631_0000.nii.gz")

print("✅ Combined label volume saved as 'combined_labels.nii.gz'")