# -*- coding: utf-8 -*-
"""
Created on Thu May  1 06:20:20 2025

@author: moaks
"""

import os
import vtk


def vtk_to_obj(input_path, output_path, reduction=0.5, smoothing_iterations=20):
    # Read VTK file
    reader = vtk.vtkPolyDataReader()
    reader.SetFileName(input_path)
    reader.Update()

    polydata = reader.GetOutput()

    if polydata.GetNumberOfPoints() == 0:
        print(f"[WARNING] No points in {input_path}, skipping.")
        return

    # Step 1: Smooth the mesh
    smoother = vtk.vtkSmoothPolyDataFilter()
    smoother.SetInputData(polydata)
    smoother.SetNumberOfIterations(smoothing_iterations)
    smoother.SetRelaxationFactor(0.1)
    smoother.FeatureEdgeSmoothingOff()
    smoother.BoundarySmoothingOn()
    smoother.Update()

    # Step 2: Simplify (decimate) the mesh
    decimate = vtk.vtkDecimatePro()
    decimate.SetInputData(smoother.GetOutput())
    decimate.SetTargetReduction(reduction)  # e.g., 0.5 = reduce by 50%
    decimate.PreserveTopologyOn()
    decimate.Update()

    simplified = decimate.GetOutput()

    # Step 3: Remove normals to avoid 'v//vn'
    simplified.GetPointData().SetNormals(None)
    simplified.GetCellData().SetNormals(None)
    simplified.GetPointData().Initialize()
    simplified.GetCellData().Initialize()

    # Step 4: Write to OBJ (just v and f)
    writer = vtk.vtkOBJWriter()
    writer.SetFileName(output_path)
    writer.SetInputData(simplified)
    writer.Update()
    writer.Write()

    print(f"[OK] Converted and simplified: {input_path} → {output_path}")

def convert_vtk_folder_to_obj(folder_path, output_dir):
    if not os.path.exists(output_dir):
        os.makedirs(output_dir)

    for root, dirs, files in os.walk(folder_path):
        for file in files:
            if file.endswith(".vtk"):
                input_file = os.path.join(root, file)
                output_file = os.path.join(output_dir, os.path.splitext(file)[0] + ".obj")
                vtk_to_obj(input_file, output_file)


# Example usage
if __name__ == "__main__":
    input_folder = r"C:\Users\moaks\OneDrive\Documents\Bitbucket\MCRay-Tracing\examples\verse2020\labels\MESHES_VTK\verse631"
    output_folder = r"C:\Users\moaks\OneDrive\Documents\Bitbucket\MCRay-Tracing\examples\verse2020\labels\MESHES_OBJ\verse631"
    convert_vtk_folder_to_obj(input_folder, output_folder)
