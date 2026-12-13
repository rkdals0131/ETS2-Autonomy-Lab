"""PlanT 2.0 final_1 on C7 scenes, using the upstream network and a local CARLA input adapter."""
from pathlib import Path
import sys

import numpy as np
from PIL import Image, ImageDraw
import torch
from omegaconf import OmegaConf

from .scene import route_project

ROOT = Path(__file__).resolve().parents[1] / "runs/plant"


def load(device="cuda"):
    sys.path.insert(0, str(ROOT / "plant2"))
    from PlanT.model import HFLM
    cfg = OmegaConf.create({"model": OmegaConf.load(ROOT / "plant2/PlanT/config/model/PlanT.yaml")})
    cfg.model.network.hf_checkpoint = str(ROOT / "bert-medium")
    net = HFLM(cfg.model.network, cfg)
    net.load_state_dict(torch.load(ROOT / "weights.pt", map_location="cpu", weights_only=True))
    return net.eval().to(device)


def road_image(lanes):
    image = Image.new("L", (128, 128))
    draw = ImageDraw.Draw(image)
    edges = []
    for lane in lanes:
        p = np.asarray(lane["pts"])
        if len(p) < 2:
            continue
        pixels = 64 - 2*p[:, ::-1]
        half = lane["width_m"]
        draw.line(list(map(tuple, pixels)), fill=1, width=round(2*half), joint="curve")
        h = np.arctan2(*np.diff(p, axis=0).T[::-1])
        normals = np.stack((-np.cos(h), np.sin(h)), 1)
        for sign in (-1, 1):
            edges.append(pixels + sign*half*np.vstack([normals, normals[-1]]))
    for edge in edges:
        draw.line(list(map(tuple, edge)), fill=3)
    colors = np.array([[.485, .456, .406], [.25, .25, .75], [.485, .456, .406], [.75, .25, .25]], np.float32)
    return colors[np.asarray(image)].transpose(2, 0, 1)


def inputs(d):
    path = np.asarray(d["route"])
    s = np.r_[0., np.linalg.norm(np.diff(path, axis=0), axis=1).cumsum()]
    s -= route_project([[0., 0.]], path)[0][0]

    def point(at):
        return np.interp(at, s, path[:, 0]), -np.interp(at, s, path[:, 1])

    route = np.stack(point(2.5 + np.arange(20)), 1)
    objects = [[1, x, -y, -np.degrees(yaw), v*3.6, width, length]
               for x, y, yaw, v, length, width, *_ in d["objects"]
               if (x/(2 if x > 0 else 1))**2 + y*y <= 50**2]
    for dist, state, _ in d.get("lights", []):
        if 0 <= dist < 30 and state in (1, 2, 4):
            objects.append([5, *point(dist), 0., 0., 3., 3.])
    limit = d["ego"].get("speed_limit", -1)
    speed_class = np.argmin(np.abs(np.array([50, 80, 100, 120]) - limit*3.6))
    return objects, route, speed_class, road_image(d["lanes"])


def batch(samples, device):
    objects, routes, limits, images = zip(*samples)
    idx = np.zeros((len(samples), max(map(len, objects))), dtype=np.int64)
    rows = [[0.]*7]
    for i, obj in enumerate(objects):
        idx[i, :len(obj)] = np.arange(len(rows), len(rows)+len(obj))
        rows.extend(obj)
    return dict(x_objs=torch.tensor(rows, dtype=torch.float32, device=device),
                idxs=torch.as_tensor(idx, device=device), y_objs=None,
                route_original=torch.as_tensor(np.asarray(routes), dtype=torch.float32, device=device),
                speed_limit=torch.as_tensor(np.asarray(limits), device=device),
                BEV=torch.as_tensor(np.asarray(images), device=device))


class PlanT:
    def __init__(self, device="cuda"):
        torch.set_num_threads(1)
        self.net = load(device)
        self.device = device

    @torch.inference_mode()
    def __call__(self, d):
        path, wps, _ = self.net(batch([inputs(d)], self.device))[2]
        xy = path[0].cpu().numpy().astype(float)
        xy[:, 1] *= -1
        speed = float((wps[0, 3]-wps[0, 2]).norm()*4)
        if not np.isfinite(xy).all() or not np.isfinite(speed):
            raise ValueError("nonfinite PlanT prediction")
        if speed == 0:
            return {"traj": [[.5, 0., 0., 0., 0.]]}
        delta = np.diff(xy, axis=0, prepend=[[0., 0.]])
        times = np.cumsum(np.linalg.norm(delta, axis=1)) / speed
        yaw = np.arctan2(delta[:, 1], delta[:, 0])
        return {"traj": np.column_stack([times, xy, yaw, np.full(len(xy), speed)]).tolist()}
