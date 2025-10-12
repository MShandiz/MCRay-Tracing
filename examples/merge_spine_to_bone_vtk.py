# -*- coding: utf-8 -*-
"""
Created on Fri Jul 11 07:19:57 2025

@author: moaks
"""

import os

import pyvista as pv

# Load the two meshes (ensure they are surface meshes)


main_dir = r'C:\Users\moaks\OneDrive\Documents\Bitbucket\MCRay-Tracing\examples\ircad11\3Dircadb2.2\MESHES_VTK2'


mesh_a = pv.read( os.path.join(main_dir,"bone.vtk") )


mesh_12 = pv.read(os.path.join(main_dir,"verteb_12.vtk"))



# Ensure both are surface meshes
mesh_a = mesh_a.extract_surface()

# mesh_1 = mesh_1.extract_surface()
# mesh_2 = mesh_2.extract_surface()
# mesh_3 = mesh_3.extract_surface()
# mesh_4 = mesh_4.extract_surface()
# mesh_5 = mesh_5.extract_surface()
# mesh_6 = mesh_6.extract_surface()
# mesh_7 = mesh_7.extract_surface()
# mesh_8 = mesh_8.extract_surface()
# mesh_9 = mesh_9.extract_surface()
# mesh_10 = mesh_10.extract_surface()
# mesh_11 = mesh_11.extract_surface()
mesh_12 = mesh_12.extract_surface()
# mesh_13 = mesh_13.extract_surface()
# mesh_14 = mesh_14.extract_surface()
# mesh_15 = mesh_15.extract_surface()
# mesh_16 = mesh_16.extract_surface()
# mesh_17 = mesh_17.extract_surface()
# mesh_18 = mesh_18.extract_surface()
# mesh_19 = mesh_19.extract_surface()
# mesh_20 = mesh_20.extract_surface()
# mesh_21 = mesh_21.extract_surface()
# mesh_22 = mesh_22.extract_surface()
# mesh_23 = mesh_23.extract_surface()
# mesh_24 = mesh_24.extract_surface()
# mesh_25 = mesh_25.extract_surface()

# Perform Boolean difference: A - B
result = mesh_a.boolean_difference(mesh_12, progress_bar=True)

# Save result
result.save(os.path.join(main_dir,"subtracted_mesh.vtk"))
print("✅ Subtracted mesh saved as 'subtracted_mesh.vtk'")