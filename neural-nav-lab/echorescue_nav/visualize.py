"""Headless 3D trajectory rendering; no simulator display required."""
import os
os.environ.setdefault("MPLCONFIGDIR", "/tmp/echorescue-matplotlib")
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d.art3d import Poly3DCollection


def frame(env, destination=None):
    fig = plt.figure(figsize=(9, 6))
    ax = fig.add_subplot(111, projection="3d")
    scene=getattr(env,'scene',None)
    family=getattr(scene,'family',None) if not isinstance(scene,dict) else scene.get('family')
    display_boxes=env.boxes[6:] if family else env.boxes
    for lo, hi in display_boxes:
        if np.any(hi - lo > env.size + .3):
            continue
        x, y, z = lo
        X, Y, Z = hi
        vertices = np.array([[x,y,z],[X,y,z],[X,Y,z],[x,Y,z],[x,y,Z],[X,y,Z],[X,Y,Z],[x,Y,Z]])
        faces = [[vertices[i] for i in indices] for indices in
                 ([0,1,2,3], [4,5,6,7], [0,1,5,4], [2,3,7,6], [1,2,6,5], [0,3,7,4])]
        ax.add_collection3d(Poly3DCollection(faces, alpha=.25 if family else .12, facecolor="tomato" if family else "slategray", edgecolor="gray"))
    path = np.array(env.path)
    ax.plot(*path.T, color="royalblue", label="flight path")
    if family:
        ax.scatter(*path[0],color="gold",edgecolor="black",s=65,label="start")
        ax.plot(*np.array([path[0],env.goal]).T,color="teal",linestyle="--",alpha=.6,label="direct route")
    ax.scatter(*env.pos, color="blue", s=55)
    ax.scatter(*env.goal, color="green", marker="*", s=180, label="goal")
    ax.set(xlim=(0, 10), ylim=(0, 10), zlim=(0, 4), xlabel="x (m)", ylabel="y (m)", zlabel="z (m)",
           title=f"EchoRescue | {family or ('level '+str(env.level))} | step {env.steps}")
    ax.legend()
    fig.tight_layout()
    fig.canvas.draw()
    result = np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()
    if destination:
        fig.savefig(destination, dpi=140)
    plt.close(fig)
    return result
