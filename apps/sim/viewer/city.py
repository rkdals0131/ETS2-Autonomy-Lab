"""Observe the simulator's current policy request and response in the drive axle frame."""
from collections import deque
from pathlib import Path

import numpy as np

from traj import scorer, v3_teacher
from .figure import Figure


class City:
    def __init__(self, stack, args):
        folder = Path(args.log).parent
        title = folder.name.split("__")[0].replace("s42-sd-", "").replace("s47-sd-", "")
        self.figure = Figure(stack, folder, title + "   /   V3", args.view_speed,
                             args.view == "capture", 10, [50,100])
        self.history = deque(maxlen=50)

    def show(self, scene, answer):
        ego = scene["ego"]
        x,y,h = scene["pose"]
        self.history.append([x,y])
        c,s = np.cos(h), np.sin(h)
        past = (np.asarray(self.history)-[x,y]) @ np.array([[c,-s],[s,c]])
        lines = []
        for lane in scene["lanes"]:
            points = np.asarray(lane["pts"])
            if len(points)>1 and np.min(np.linalg.norm(points,axis=1))<58:
                lines.append((0,points))
        lines.extend([(1,scene["route"]), (5,past), (2,np.asarray(answer["traj"])[1:,1:3])])
        arrays = scorer.scoring_inputs(scene,v3_teacher.GRID)
        centers, yaws, half = scorer.ego_boxes(np.zeros((1,1,4)), [0.], arrays)
        boxes = [(i+1,*xy,a,2*l,2*w) for i,(xy,a,(l,w)) in
                 enumerate(zip(centers[0,0],yaws[0,0],half))]
        boxes.extend((0,x,y,a,l,w) for x,y,a,_,l,w,*_ in scene["objects"])
        self.figure.show(scene["t"],ego["v"],ego["steer"],0,lines,boxes)
