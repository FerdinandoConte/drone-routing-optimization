import matplotlib.pyplot as plt
import itertools
from typing import List, Tuple
from .models import Point

def visualize_results(coords: List[Point], trips: List[List[int]]):
    """Creates a 3D visualization of the drone paths."""
    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection='3d')
    
    # Plot Points
    xs = [p.x for p in coords[1:]]
    ys = [p.y for p in coords[1:]]
    zs = [p.z for p in coords[1:]]
    ax.scatter(xs, ys, zs, c='k', s=5, alpha=0.3, label='Points')
    
    # Plot Base
    ax.scatter([coords[0].x], [coords[0].y], [coords[0].z], 
               c='r', s=100, marker='^', label='Base')

    colors = itertools.cycle(['r', 'g', 'b', 'c', 'm', 'y', 'orange', 'purple'])
    for i, path in enumerate(trips):
        tx = [coords[n].x for n in path]
        ty = [coords[n].y for n in path]
        tz = [coords[n].z for n in path]
        ax.plot(tx, ty, tz, c=next(colors), linewidth=1.5, label=f'Trip {i+1}')

    ax.set_xlabel('X (m)')
    ax.set_ylabel('Y (m)')
    ax.set_zlabel('Z (m)')
    ax.set_title("Drone Routing Solution")
    plt.show()
