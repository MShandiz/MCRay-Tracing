# -*- coding: utf-8 -*-
"""
Created on Thu May  1 06:33:43 2025

@author: moaks
"""

import os
import glob
import random
import pyvista as pv
import open3d as o3d

def random_color():
    return [random.random(), random.random(), random.random()]

def load_vtk_and_convert_to_open3d_mesh(file_path):
    mesh = pv.read(file_path)
    mesh = mesh.extract_surface()  # ensure it's surface mesh
    vertices = mesh.points
    faces = mesh.faces.reshape((-1, 4))[:, 1:]  # skip face length
    
    open3d_mesh = o3d.geometry.TriangleMesh()
    open3d_mesh.vertices = o3d.utility.Vector3dVector(vertices)
    open3d_mesh.triangles = o3d.utility.Vector3iVector(faces)
    
    # Apply smoothing (try increasing iterations for stronger effect)
    open3d_mesh = open3d_mesh.filter_smooth_simple(number_of_iterations=100)
    
    open3d_mesh.paint_uniform_color(random_color())
    open3d_mesh.compute_vertex_normals()
    return open3d_mesh

def display_all_vtk_meshes_in_folder(folder_path):
    vtk_files = glob.glob(os.path.join(folder_path, "*.vtk"))
    mesh_list = []

    for vtk_file in vtk_files:
        try:
            mesh = load_vtk_and_convert_to_open3d_mesh(vtk_file)
            mesh_list.append(mesh)
        except Exception as e:
            print(f"Failed to load {vtk_file}: {e}")

    o3d.visualization.draw_geometries(mesh_list)

# Example usage
#display_all_vtk_meshes_in_folder(r"C:\Users\moaks\OneDrive\Documents\Bitbucket\MCRay-Tracing\examples\ircad11\3Dircadb2.2\MESHES_VTK")  # Change to your folder
display_all_vtk_meshes_in_folder(r"C:\Users\moaks\OneDrive\Documents\Bitbucket\MCRay-Tracing\examples\verse2020\labels\MESHES_VTK\verse642") 
# display_all_vtk_meshes_in_folder(r"C:\Users\moaks\OneDrive\Documents\Bitbucket\MCRay-Tracing\examples\ircad11\3Dircadb1.11\MESHES_VTK") 