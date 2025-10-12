# -*- coding: utf-8 -*-
"""
Created on Thu May  1 06:29:14 2025

@author: moaks
"""

import vtk
import os
import glob
import random

def load_vtk_files(folder_path):
    vtk_files = glob.glob(os.path.join(folder_path, '*.vtk'))
    return vtk_files

def random_color():
    return [random.random() for _ in range(3)]

def read_and_display_vtk_meshes(folder_path):
    vtk_files = load_vtk_files(folder_path)

    renderer = vtk.vtkRenderer()
    render_window = vtk.vtkRenderWindow()
    render_window.AddRenderer(renderer)
    interactor = vtk.vtkRenderWindowInteractor()
    interactor.SetRenderWindow(render_window)

    for file in vtk_files:
        # Read .vtk file
        reader = vtk.vtkPolyDataReader()
        reader.SetFileName(file)
        reader.Update()

        # Smooth the mesh using vtkSmoothPolyDataFilter
        smoother = vtk.vtkSmoothPolyDataFilter()
        smoother.SetInputConnection(reader.GetOutputPort())
        smoother.SetNumberOfIterations(30)         # You can adjust this
        smoother.SetRelaxationFactor(0.1)          # Controls the smoothness
        smoother.FeatureEdgeSmoothingOff()
        smoother.BoundarySmoothingOn()
        smoother.Update()

        # Mapper
        mapper = vtk.vtkPolyDataMapper()
        mapper.SetInputConnection(smoother.GetOutputPort())

        # Actor with random color
        actor = vtk.vtkActor()
        actor.SetMapper(mapper)
        actor.GetProperty().SetColor(random_color())
        renderer.AddActor(actor)

    renderer.SetBackground(0.1, 0.1, 0.1)
    render_window.Render()
    interactor.Start()

# Example usage
# read_and_display_vtk_meshes(r"C:\Users\moaks\OneDrive\Documents\Bitbucket\MCRay-Tracing\examples\ircad11\3Dircadb2.1\3Dircadb2.1\MESHES_VTK")  # Replace with your folder path
# read_and_display_vtk_meshes(r"C:\Users\moaks\OneDrive\Documents\Bitbucket\MCRay-Tracing\examples\ircad11\3Dircadb2.2\displayMeshes")

read_and_display_vtk_meshes(r"C:\Users\moaks\OneDrive\Documents\Bitbucket\MCRay-Tracing\examples\verse2020\labels\MESHES_VTK\verse631")