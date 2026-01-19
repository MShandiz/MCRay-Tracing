# -*- coding: utf-8 -*-
"""
Created on Fri Sep 26 07:48:08 2025

@author: moaks
"""

############# 
# Run this code to  creaste path for probe movement along the spine curve + skin + gel distance

import sys
import json



def get_vertices_from_obj(obj_file_path, indices, first_index, last_index,  scale, offset_dist_for_skin_gel):
    vertices = []

    # Read the .obj file and store vertex positions
    with open(obj_file_path, 'r') as f:
        for line in f:
            if line.startswith('v '):
                parts = line.strip().split()
                x, y, z = map(float, parts[1:])
                vertices.append([scale * x, scale * (y + offset_dist_for_skin_gel), scale * z])

    # Extract only the vertices with given indices
    selected_vertices = [vertices[i] for i in indices]
    
    highest_point = [selected_vertices[0][0] , selected_vertices[0][1] ,vertices[first_index][2]]
    lowest_point = [selected_vertices[-1][0] , selected_vertices[-1][1] ,vertices[last_index][2]]
    
    
    selected_vertices = [highest_point] + selected_vertices + [lowest_point]

    return selected_vertices




# Example usage
def process_file(file_path):

    offset_dist_for_skin_gel = 80
    scale = 0.1 # scale from MC_ray tracing .scene file
    
    # obj_file = r"C:\Users\moaks\OneDrive\Documents\Bitbucket\spine_model\code\output_meshes\frame_0000.obj"
    
    
    first_index= 121888 # highest point in z direction
    last_index= 2719 # lowest point in z direction
        
    
    indices = [123139, 117094, 112309, 109245, 99149, 95562, 87967, 80301, 
     75881, 69474, 63874, 58416, 52063, 45696, 43022, 38185, 34250, 32193,
    26916, 22240, 16639, 11857, 6947, 2766] # Replace with your actual indices (0-based)
    
    result = get_vertices_from_obj(file_path, indices, first_index, last_index, scale, offset_dist_for_skin_gel)
    
    
    
    # Print in the desired format
    print("[")
    for i, v in enumerate(result):
        comma = "," if i < len(result) - 1 else ""
        print(f" [ {v[0]}, {v[1]}, {v[2]} ]{comma}")
    print("]")


    return result



if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("No file path provided", file=sys.stderr)
        sys.exit(1)

    file_path = sys.argv[1]
    result = process_file(file_path)

    # Output as JSON string to stdout so C++ can read it
    # print(json.dumps(result))

