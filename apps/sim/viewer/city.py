"""Observe the simulator's current policy request and response in the drive axle frame."""
from collections import deque

import numpy as np

from traj import scorer
from traj.scene import Grid
from .figure import Figure


class City:
    def __init__(self, stack, args):
        self.figure = Figure(stack, args)
        self.history = deque(maxlen=50)

    def reset(self, folder):
        self.history.clear()
        self.figure.reset(folder)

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
                lines.append(points)
        lines.extend([scene["route"], past, np.asarray(answer["traj"])[1:,1:3]])
        arrays = scorer.scoring_inputs({"v": scene["v"], "ego": ego}, Grid(route_chunks=16, obj_route=True, past=2.))
        centers, yaws, half = scorer.ego_boxes(np.zeros((1,1,4)), [0.], arrays)
        boxes = [(i+1,*xy,a,2*l,2*w) for i,(xy,a,(l,w)) in
                 enumerate(zip(centers[0,0],yaws[0,0],half))]
        boxes.extend((0,x,y,a,l,w) for x,y,a,_,l,w,*_ in scene["objects"])
        distance, light = min(((d, state) for d, state, *_ in scene.get("lights", ())
                               if d >= 0 and state is not None), default=(0., -1))
        controls = answer.get("controls") or {}
        gauges = dict(a=ego.get("a"))
        for key in ("steer", "accel"):
            if controls.get(key):
                gauges["cmd_"+key] = float(controls[key][0])
        self.figure.show(scene["t"], ego["v"], ego["steer"], ego.get("lever", 0),
                                light, distance, lines, boxes, gauges)
