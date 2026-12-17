"""Road constraints for offline supervision of continuous truck plans."""
import numpy as np
import torch

from mppi import road


def limits(scene, distance):
    """Posted/zone and set speed in m/s at drive-axle route distances."""
    ego = scene["ego"]
    events = sorted((d - road.LIMIT_SDK_LEAD_M, v) for d, v, *_ in scene.get("speed_limits", []))
    posted = np.array([ego.get("speed_limit", -1.)] + [v for _, v in events])
    posted = posted[np.searchsorted([d for d, _ in events], distance, side="right")]
    return np.minimum(ego["set_speed"], np.where(posted > 0, posted, np.inf))


def project(pf, xy):
    """Project onto local tangents of the nearest metre stations without a dense raster."""
    p = torch.as_tensor(xy, dtype=torch.float32).reshape(-1, 2)
    line = torch.as_tensor(pf.xy, dtype=p.dtype)
    i = torch.cat([torch.cdist(chunk, line).argmin(1) for chunk in p.split(4096)]).numpy()
    i = i.reshape(xy.shape[:-1])
    dx, dy = np.moveaxis(np.asarray(xy) - pf.xy[i], -1, 0)
    c, s = np.cos(pf.heading[i]), np.sin(pf.heading[i])
    return pf.s[i] + c*dx + s*dy, c*dy - s*dx, c, s
