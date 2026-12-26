"""motion_model shared scene encoder, proposal generator, conditional traffic and action scorer."""
import torch
from torch import nn
import torch.nn.functional as F

from bev.agent_net import RelAttn, CrossAttnLayer, rel_edges, nearest
from .scorer import total_score, multi_exit, exit_credit
from . import scorer
from sim_world import dynamics as P

D, K, N, M, T = 128, 16, 12, 3, 16


def embed(size):
    return nn.Sequential(nn.Linear(size, D), nn.LayerNorm(D), nn.GELU(), nn.Linear(D, D))


def take(data, index):
    b = torch.arange(len(data), device=data.device)
    return data[b.view(-1, *([1]*(index.ndim-1))), index]


def local(vec, angle):
    c, s = angle.cos(), angle.sin()
    x, y = vec.unbind(-1)
    return torch.stack((c*x+s*y, c*y-s*x), -1)


def graph(dst, src, mask, k, edge):
    d2 = (dst[:, :, None, :2]-src[:, None, :, :2]).square().sum(-1)
    dist, ids = nearest(d2.masked_fill(~mask[:, None], torch.inf), k)
    rel = rel_edges(dst, take(src, ids))
    return ids, edge(rel.to(edge.weight.dtype)), dist.isfinite()


def attend(layer, q, kv, edges):
    ids, bias, mask = edges
    h = layer(q[:, :, None], take(kv, ids)+bias, mask).squeeze(2)
    return torch.where(mask.any(-1, keepdim=True), h, q)


class Encoder(nn.Module):
    def __init__(self):
        super().__init__()
        self.ego = embed(50+80+16)
        self.body = embed(10)
        self.agent = embed(55+12)
        self.lane = embed(110+10)
        self.signal = embed(12+5)
        self.edge = nn.Linear(5, D)
        self.layers = nn.ModuleList(nn.ModuleList(RelAttn(D) for _ in range(3)) for _ in range(4))
        self.norm = nn.LayerNorm(D)

    def forward(self, o):
        dtype = self.edge.weight.dtype
        poses = o["poses"].float()
        a, b = poses[:, :37], poses[:, 37:]
        prev = o["prev_valid"]
        if self.training:
            prev = prev * (torch.rand_like(prev[:, :1]) >= .25)
        plan = o["prev_plan"] * prev[..., None]
        plan = torch.cat((plan[..., :2]/50, plan[..., 2:4], plan[..., 4:]/20), -1)
        ego = self.ego(torch.cat((o["ego_hist"].flatten(1), plan.flatten(1), prev), -1).to(dtype))
        rig = o["rig_bodies"]
        x = o["agents"]
        # History is local to the current actor. No absolute orientation in the token.
        angle = a[:, 5:, 2:3]
        hist = torch.cat((local(x[..., :2]-x[:, :, -1:, :2], angle)/10,
                          local(x[..., 2:4], angle), x[..., 4:5]/10, x[..., 5:7],
                          local(x[..., 7:9], angle)/10, local(x[..., 9:], angle)), -1)
        agents = self.agent(torch.cat(((hist*x[..., 6:7]).flatten(2), o["agent_attr"]), -1).to(dtype))
        actors = torch.cat((ego[:, None], self.body(rig.to(dtype)), agents), 1)
        amask = torch.cat((o["ego_hist"][:, -1:, 9], rig[..., 9], x[:, :, -1, 6]), 1).bool()
        lane = o["map"]
        yaw = b[:, :96, 2:3]
        points = torch.cat((local(lane[..., :2]-b[:, :96, None, :2], yaw)/10,
                            local(lane[..., 2:4], yaw), lane[..., 4:5]/4,
                            lane[..., 5:9]/30, lane[..., 9:]), -1)
        roads = self.lane(torch.cat((points.flatten(2), o["map_attr"]), -1).to(dtype))
        kind = o["signal_type"]
        types = kind[..., None] == torch.arange(1, 6, device=x.device)
        signals = self.signal(torch.cat((o["signals"].clamp(-300, 300), types), -1).to(dtype))
        roads = torch.cat((roads, signals), 1)
        bmask = torch.cat((lane[:, :, 0, 4] > 0, kind > 0), 1)
        ab = graph(a, b, bmask, 16, self.edge)
        bb = graph(b, b, bmask, 8, self.edge)
        aa = graph(a, a, amask, 12, self.edge)
        for to_map, map_self, interact in self.layers:
            actors = attend(to_map, actors, roads, ab)
            roads = attend(map_self, roads, roads, bb)
            actors = attend(interact, actors, actors, aa)
        return self.norm(torch.cat((actors, roads), 1)), torch.cat((amask, bmask), 1)


class World(nn.Module):
    """Shared across K. A candidate is a query, never a key of other candidates."""
    def __init__(self):
        super().__init__()
        self.plan = embed(5*T)
        self.absent = nn.Parameter(torch.zeros(D))
        self.edge = nn.Linear(5, D)
        self.decode = nn.ModuleList(RelAttn(D) for _ in range(2))
        self.head = nn.Sequential(nn.LayerNorm(D), nn.Linear(D, D*2), nn.GELU(),
                                  nn.Linear(D*2, M*(T*4+1)))
        nn.init.normal_(self.head[-1].weight, std=.005)
        nn.init.zeros_(self.head[-1].bias)
        self.register_buffer("times", torch.arange(1, T+1)*.5)
        self.register_buffer("accel", torch.tensor([-1., 0., 1.])[:, None])

    def forward(self, o, enc, ids, paths, present):
        scene, mask = enc
        pose = o["poses"].float()
        p = take(pose, ids+5)
        angle = p[..., 2]
        v = take(o["agents"][:, :, -1, 4], ids)
        active = take(mask, ids+5)
        t = self.times.float()
        # [batch, actor, K, time, 5] in the other vehicle's local frame.
        xy = local(paths[:, None, :, :, :2]-p[:, :, None, None, :2], angle[..., None, None])
        h = paths[:, None, :, :, 2]-angle[..., None, None]
        speed = paths[:, None, :, :, 3].expand_as(h)
        f = torch.cat((xy/50, h.cos()[..., None], h.sin()[..., None], speed[..., None]/20), -1)
        cond = self.plan(f.flatten(-2).to(self.edge.weight.dtype))
        cond = torch.where(present[:, None, :, None], cond, self.absent.to(cond.dtype))
        q = take(scene, ids+5)[:, :, None] + cond
        kv, valid = [], []
        for start, end, k in ((0, 37, 12), (37, 157, 16)):
            idx, bias, keep = graph(p, pose[:, start:end], mask[:, start:end], k, self.edge)
            kv.append(take(scene[:, start:end], idx)+bias)
            valid.append(keep)
        keys, use = torch.cat(kv, 2), torch.cat(valid, 2)
        for layer in self.decode:
            q = layer(q, keys, use)
        out = self.head(q).float().transpose(1, 2).unflatten(-1, (M, 1+4*T))
        logits, params = out[..., 0], out[..., 1:].unflatten(-1, (T, 4))
        # Integrate local velocity residuals around braking, coasting and acceleration.
        forward = (v[:, None, :, None, None]+self.accel.float()*t).clamp_min(0)
        vel = params[..., :2]*3 + torch.stack((forward, torch.zeros_like(forward)), -1)
        vel = local(vel, -angle[:, None, :, None, None])
        pred = p[:, None, :, None, None, :2] + vel.cumsum(-2)*.5
        log_std = (params[..., 2:]+t.log()[:, None]).clamp(-4, 5)
        future = torch.cat((pred, vel, log_std), -1)
        return future*active[:, None, :, None, None, None], logits, active


class Forecast(nn.Module):
    """Stage A+C checkpoint namespace, shared without remapping by the full policy."""
    def __init__(self):
        super().__init__()
        self.encoder = Encoder()
        self.world = World()

    def forward(self, o, paths, present):
        return self.forecast(o, paths, present)

    def forecast(self, o, paths, present):
        # K=1 pretraining and open-loop metrics cover every TrafficNet target.
        # Actor queries are independent, so evaluate all slots in parallel.
        ids = torch.arange(31, device=paths.device).expand(len(paths), -1)
        return self.world(o, self.encoder(o), ids, paths, present)[:2]


@torch.no_grad()
@torch.autocast("cuda", enabled=False)
def relevant(o, paths=None):
    """Rank actors by simultaneous proximity to any candidate, including lead clearance."""
    x = o["agents"][:, :, -1].float()
    pos, direction = x[..., :2], x[..., 2:4]
    v0 = x[..., 4:5].clamp_min(0)
    a0 = x[..., 5:6].clamp(-4, 3)
    active = x[..., 6].bool()
    v_e = o["ego_hist"][:, -1, 3].float().clamp_min(0)
    t = torch.arange(1, 9, device=pos.device, dtype=torch.float32)
    cap = v0.clamp_min(14.)
    ts = (v0 / (-a0).clamp_min(1e-3)).clamp(0, 8)
    tc = ((cap-v0) / a0.clamp_min(1e-3)).clamp(0, 8)
    travel = v0*t + .5*a0*t*t
    brake = torch.where(t < ts, travel, .5*v0*ts)
    accel = torch.where(t < tc, travel, v0*tc + .5*a0*tc*tc + cap*(t-tc))
    dist = torch.where(a0 < -1e-4, brake, torch.where((a0 > 1e-4) & (v0 < cap), accel, v0*t))
    straight = pos[:, :, None] + direction[:, :, None]*dist[..., None]

    ref = o["corridor"].float() if "corridor" in o else None
    if paths is not None:
        step = 10 if paths.size(2) == 80 else 2
        ego_xy = paths[:, :, step-1::step, :2].float()
    else:
        cruise = v_e[:, None]*t
        s = torch.stack((torch.zeros_like(cruise), (cruise-t*t).clamp_min(0),
                         cruise, cruise+.6*t*t), 1)
        ego_xy = (take(ref[..., :2], station(ref, s).round().long()) if ref is not None
                  else torch.stack((s, torch.zeros_like(s)), -1))

    def closest(xy):
        return (xy[:, :, None]-ego_xy[:, None]).norm(dim=-1).amin((-1, -2))

    distance = closest(straight)
    if ref is not None:
        s_ag, d_ag = project(ref, pos)
        tangent = take(ref[..., 2:4], station(ref, s_ag).round().long())
        dot = (tangent*direction).sum(-1)
        sign = torch.where(dot >= 0, 1., -1.)
        on_corr = (d_ag.abs() <= 14.) & (dot.abs() > .5)
        s_fut = s_ag[..., None] + sign[..., None]*dist
        at = take(ref[..., :4], station(ref, s_fut).round().long())
        normal = torch.stack((-at[..., 3], at[..., 2]), -1)
        curved = at[..., :2] + d_ag[..., None, None]*normal
        distance = torch.where(on_corr, torch.minimum(distance, closest(curved)), distance)
    else:
        s_ag, d_ag = pos.unbind(-1)

    margin = o["agent_attr"][..., 0].float()*.5 + 3.
    score = torch.minimum(pos.norm(dim=-1)-margin, distance-margin)
    need = scorer.GAP_M + scorer.GAP_S*v_e[:, None] + margin + 5.
    width = scorer.EGO_WIDTH_M/2 + o["agent_attr"][..., 1].float()/2 + 1.
    lead = (s_ag > 0) & (s_ag < need) & (d_ag.abs() < width)
    score = torch.where(lead, torch.minimum(score, s_ag-need), score)
    return nearest(score.masked_fill(~active, torch.inf), N)[1]


def project(corridor, xy):
    """Metre tangent projection shared with the teacher, with arbitrary query dimensions."""
    # At 10 Hz four bodies produce 20,736 corner queries per scene.
    # Retain only the nearest indices between tiles, never the full distance matrix.
    queries = xy.flatten(1, -2)
    idx = torch.cat([torch.cdist(tile, corridor[..., :2]).argmin(-1)
                     for tile in queries.split(K * (CFG.horizon + 1) * 4, dim=1)], dim=1)
    at = take(corridor[..., :5], idx.view(xy.shape[:-1]))
    dx, dy = (xy-at[..., :2]).unbind(-1)
    c, s = at[..., 2], at[..., 3]
    return at[..., 4]+c*dx+s*dy, c*dy-s*dx


def station(corridor, progress):
    return (progress-corridor[:, 0, 4].view(-1, *([1]*(progress.ndim-1)))).clamp(0, corridor.size(1)-1)


def interpolate(values, index):
    i = index.long()
    return torch.lerp(take(values, i), take(values, (i+1).clamp_max(values.size(1)-1)), index-i)


CFG = P.Config()
RIG = P.R.RigModel(front_per_unit=P.WHEEL_PER_APPLIED, second_wheelbase_m=1.)


@torch.autocast("cuda", enabled=False)
def rollout(o, commands, articulated=True):
    """Both sources use [front wheel rate rad/s, requested m/s²]. Applied steer is for the tracker."""
    b, n = commands.shape[:2]
    r, state = o["rig_bodies"], o["ego_hist"][:, -1]
    def spec(j, f):
        return r[:, j, f:f+1].expand(-1, n).reshape(-1)
    init = tuple(state[:, j:j+1].expand(-1, n).reshape(-1, 1) for j in (6, 3, 4))
    zero = torch.zeros_like(init[0])
    s0 = (zero, zero, zero, spec(1, 8), spec(3, 8))
    dims = (spec(1, 6), spec(1, 7).clamp_min(.1), RIG.wheelbase_m,
            RIG.wheelbase_per_rad2, spec(3, 6), spec(3, 7).clamp_min(.1))
    states, v, _, angle = P.rollout(CFG, RIG, s0, init, commands.flatten(0, 1), articulated, dimensions=dims)
    paths = torch.cat((states[..., :3], v[..., None]), -1).view(b, n, 80, 4)
    if articulated:
        hitch = states[..., 3:].view(b, n, 80, 2)*r[:, None, None, 1::2, 9]
        paths = torch.cat((paths, hitch), -1)
    return paths, angle.view(b, n, 80)


class Proposal(nn.Module):
    """GPU coupled decoder: lateral offsets at reached stations and bounded acceleration requests."""
    legacy_tracker = False

    def __init__(self):
        super().__init__()
        self.queries = nn.Parameter(torch.randn(K, D)*.1)
        self.road_embed = embed(16)
        self.cross, self.modes = CrossAttnLayer(D), CrossAttnLayer(D)
        self.knots = nn.Linear(D, 16)
        self.register_buffer("side", torch.tensor([0., 1., -1.]*5+[0.]))
        self.register_buffer("accel", torch.tensor([-3., -1., 0., .5, 1.2]).repeat_interleave(3))

    def lateral_profile(self, ref, at, residual):
        b = len(ref)
        seconds = torch.arange(1, 9, device=ref.device)
        u = (seconds/4).clamp_max(1.)
        left, right = at[..., 8], at[..., 9]
        side = self.side[None, :, None]
        lane = torch.where(side > 0, left, right)
        _, d0 = project(ref, ref.new_zeros(b, 1, 2))
        d0 = d0[:, :, None]
        target = torch.where(side == 0, 0., torch.where(lane != 0, lane, side*.6))
        # Keep the original operation order at zero offset, including FP32 rounding.
        lateral = d0 + (target-d0)*u.square()*(3-2*u) + residual
        dense = F.interpolate(torch.cat((d0.expand(-1, K, -1), lateral), -1),
                              size=81, mode="linear", align_corners=True)
        return lateral, dense

    def requests(self, o, residual):
        cfg = CFG
        state = o["ego_hist"][:, -1]
        b = len(state)
        v = state[:, 3:4]
        gap = (o["corridor_meta"][:, 1:2]-cfg.accel_lag_s*v-cfg.stop_margin_m).clamp_min(.1)
        brake = torch.where(o["corridor_meta"][:, 1:2] < 1e4, -v.square()/(2*gap), -v/4)
        accel = torch.cat((self.accel.expand(b, -1), brake), 1)
        request = (accel[..., None]+residual[..., 1]).clamp(cfg.accel_min, cfg.accel_max)
        # The hold anchor may brake or stand still, never request positive acceleration.
        request = torch.cat((request[:, :-1], request[:, -1:].clamp_max(0)), 1)
        return request

    def simulate(self, o, controls, articulated):
        return rollout(o, controls, articulated)

    def forward(self, o, enc, articulated=True):
        scene, mask = enc
        b = len(scene)
        ref = o["corridor"]
        road = self.road_embed(ref.asinh().to(self.queries.dtype))
        scene = torch.cat((scene, road), 1)
        mask = torch.cat((mask, ref[..., 14].bool()), 1)
        h = self.cross(self.queries.expand(b, -1, -1), scene, mask)
        h = self.modes(h, h)
        residual = self.knots(h).float().view(b, K, 8, 2)
        cfg = CFG
        state = o["ego_hist"][:, -1]
        request = self.requests(o, residual)
        req = F.interpolate(torch.cat((request[..., :1], request), -1), size=81,
                            mode="linear", align_corners=True)[..., 1:].flatten(0, 1)
        # Same lag and steering law as tracker_seed, with a batched current-lane reference.
        controls = torch.stack((torch.zeros_like(req), req), -1)
        speed = rollout(o, controls.view(b, K, 80, 2), False)[0][..., 3].flatten(0, 1)
        s = speed.cumsum(1)*cfg.dt
        at = take(ref, station(ref, s.view(b, K, 80)[..., 9::10]).round().long())
        lateral, dense = self.lateral_profile(ref, at, residual[..., 0])
        knots = torch.stack((lateral, request), -1)
        if (not self.legacy_tracker and speed.is_cuda and torch.is_inference_mode_enabled()
                and P.TRACKER_STEPS == 2 and speed.dtype == torch.float32):
            from .tracker_kernel import track
            rate = track(ref, speed, s, dense, state[:, 6], cfg, RIG, P.PURSUIT_S, P.PURSUIT_MIN_M,
                         P.PURSUIT_TAU_S, P.STEER_RATE_MAX)
        else:
            rate = self.track(ref, speed, s, dense, state, request)
        controls = torch.stack((rate, req), -1).view(b, K, 80, 2)
        paths, angle = self.simulate(o, controls, articulated)
        return knots, paths, controls, angle

    @staticmethod
    def track(ref, speed, s, dense, state, request):
        b, cfg = len(ref), CFG
        ref_xy = ref[..., :2]
        x = y = yaw = torch.zeros_like(request[..., 0])
        delta = state[:, 6:7].expand(-1, K)
        rates = []
        for j in range(0, 80, P.TRACKER_STEPS):
            look = (speed[:, j]*P.PURSUIT_S).clamp_min(P.PURSUIT_MIN_M)
            c, sn = yaw.cos(), yaw.sin()
            aim = torch.stack((x, y), -1)+look.view(b, K, 1)*torch.stack((c, sn), -1)
            d2 = (aim[:, :, None]-ref_xy[:, None]).square().sum(-1)
            at = take(ref, d2.argmin(-1))
            tangent = at[..., 2:4]
            point = at[..., :2] + ((aim-at[..., :2])*tangent).sum(-1, keepdim=True)*tangent
            ahead = (s < (s[:, j]+look)[:, None]).sum(1).clamp_max(79)
            offset = dense.flatten(0, 1).gather(1, ahead[:, None]+1).view(b, K)
            dx = point[..., 0] - x - tangent[..., 1]*offset
            dy = point[..., 1] - y + tangent[..., 0]*offset
            goal = torch.atan2(2*RIG.wheelbase_m*(c*dy-sn*dx), (dx.square()+dy.square()).clamp_min(.01))
            rate = ((goal-delta)/P.PURSUIT_TAU_S).clamp(-P.STEER_RATE_MAX, P.STEER_RATE_MAX)
            if j < round(cfg.steer_delay_s/cfg.dt):
                rate = torch.zeros_like(rate)
            rates.append(rate)
            delta = (delta+rate*(cfg.dt*P.TRACKER_STEPS)).clamp(-RIG.front_max(), RIG.front_max())
            ds = speed[:, j:j+P.TRACKER_STEPS].sum(-1).view(b, K)*cfg.dt
            dyaw = P.R.curvature(delta, RIG)*ds
            x, y = x+ds*(yaw+dyaw/2).cos(), y+ds*(yaw+dyaw/2).sin()
            yaw = yaw+dyaw
        return torch.stack(rates, -1).flatten(0, 1).repeat_interleave(P.TRACKER_STEPS, -1)


def footprints(paths, rig):
    """Four oriented boxes, including the chassis on the lead trailer's pin."""
    def axis(a):
        return torch.stack((a.cos(), a.sin()), -1)
    def pins(origin, heading):
        lead = origin - rig[:, None, None, 1, 6:7]*heading[..., 0, :]
        tail = lead - (rig[:, None, None, 1, 7:8]+rig[:, None, None, 3, 6:7])*heading[..., 1, :]
        return torch.stack((origin, lead, lead, tail), -2)
    base = paths[..., 2]
    first = base-paths[..., 4]
    yaw = torch.stack((base, first, first, first-paths[..., 5]), -1)
    current = rig[:, None, None]
    offset = current[..., :2] - pins(torch.zeros_like(current[..., 0, :2]), current[..., 2:4])
    length = (offset*current[..., 2:4]).sum(-1, keepdim=True)
    heading = axis(yaw)
    centers = pins(paths[..., :2], heading)+length*heading
    return centers, yaw


def box_separation(delta, a, b, half, rig):
    """Signed separation on both rectangles' axes, minimum over attached bodies."""
    c, s = (a-b).cos().abs(), (a-b).sin().abs()
    length, width = rig[:, None, None, None, None, :, 4:6].unbind(-1)
    l, w = half.unbind(-1)
    ax, ay = local(delta, a).abs().unbind(-1)
    bx, by = local(delta, b).abs().unbind(-1)
    sep = torch.maximum(torch.maximum(ax-length-c*l-s*w, ay-width-s*l-c*w),
                        torch.maximum(bx-l-c*length-s*width, by-w-s*length-c*width))
    sep = sep.masked_fill(~rig[:, None, None, None, None, :, 9].bool(), 200.).amin(-1)
    return sep


HISTORY_STEP_S = .5


def passing_poses(o, passing, time, xy, angle):
    """Follow a confirmed adjacent lane for the one-second side contact test."""
    ref, attrs = o["corridor"], o["agent_attr"]
    actors = o["agents"][:, :, -1]
    s, offset = project(ref, actors[..., :2])
    lane = take(ref, station(ref, s).round().long())
    cosine = (actors[..., 2:4]*lane[..., 2:4]).sum(-1)
    lateral = (actors[..., 3]*lane[..., 2]-actors[..., 2]*lane[..., 3])*actors[..., 4]
    t = time[:10]
    progress = s[..., None]+t*(cosine*o["agents"][:, :, -1, 4])[..., None]
    at = take(ref, station(ref, progress).round().long())
    side = offset > 0
    adjacent = torch.where(side, lane[..., 8], lane[..., 9])
    target = torch.where(side[..., None], at[..., 8], at[..., 9])
    # Keep the measured drift and the orientation of the other box.
    # If either edge would leave the lane, retain the crossing check.
    d = offset[..., None]+t*lateral[..., None]
    sin = (1-cosine.square()).relu().sqrt()
    half = .5*(sin*attrs[..., 0]+cosine.abs()*attrs[..., 1])
    inside = (offset-adjacent).abs()+half <= lane[..., 5]*.5
    covered = ((at[..., 14] > 0) & (target != 0)
               & ((d-target).abs()+half[..., None] <= at[..., 5]*.5))
    parallel = (passing & (attrs[..., 9] > 0) & (cosine > 0) & (adjacent != 0) & inside
                & (s >= ref[:, :1, 4]) & (lane[..., 14] > 0) & covered.all(-1))
    c, h = at[..., 2:4].unbind(-1)
    c0, h0 = lane[..., 2:4].unbind(-1)
    turn = torch.atan2(h*c0[..., None]-c*h0[..., None], c*c0[..., None]+h*h0[..., None])
    # The inside lane travels a shorter arc than the reference.
    along = progress-at[..., 4]+offset[..., None]*turn
    curved = at[..., :2]+torch.stack((along*c-d*h, along*h+d*c), -1)
    # Elsewhere an overtaker keeps its measured turn. A straight line would
    # take every vehicle on the outside of a bend across the truck.
    history = o["agents"][:, :, -2:]
    (c0, h0), (c1, h1) = history[:, :, 0, 2:4].unbind(-1), history[:, :, 1, 2:4].unbind(-1)
    rate = torch.atan2(h1*c0-c1*h0, c1*c0+h1*h0)/HISTORY_STEP_S
    rate = rate.masked_fill(~(passing & (history[..., 6] > 0).all(-1)), 0.)
    turned = rate[..., None]*t
    chord = angle[..., None]+turned/2
    reach = history[:, :, 1, 4:5]*t*torch.sinc(turned/(2*torch.pi))
    arc = o["agents"][:, :, -1, None, :2]+reach[..., None]*torch.stack((chord.cos(), chord.sin()), -1)
    near = torch.where(passing[..., None, None], arc, xy[..., :10, :])
    near = torch.where(parallel[..., None, None], curved, near)
    yaw = angle[..., None]+torch.where(parallel[..., None], turn, turned)
    far = angle[..., None].expand(-1, -1, time[10:].numel())
    return torch.cat((near, xy[..., 10:, :]), -2), torch.cat((yaw, far), -1)


@torch.no_grad()
def slow_contact(o, paths):
    """Use all observed boxes, independent of learned relevance and predicted lane changes."""
    rig = o["rig_bodies"]
    centers, yaw = footprints(paths, rig)
    now = o["agents"][:, :, -1]
    moving_slowly = now[..., 6].bool() & (now[..., 4].abs() <= 2.)
    # 같은 방향으로 뒤따르는 차는 현재 위치에서 계속 검사한다.
    # 뒤차의 등속 투영만으로 정지한 트레일러를 관통하지 않게 한다.
    rear = rig[..., 0] - (rig[..., 2:4].abs()*rig[..., 4:6]).sum(-1)
    rear = rear.masked_fill(~rig[..., 9].bool(), torch.inf).amin(-1, keepdim=True)
    front = now[..., 0] + (now[..., 2:4].abs()*o["agent_attr"][..., :2]).sum(-1)/2
    half_width = rig[:, :1, 5]
    following = ((front < rear) & (now[..., 7] > 0.) & (now[..., 1].abs() <= half_width)
                 & ((now[..., 1] + 8*now[..., 8]).abs() <= half_width))
    # Around a bend the tractor's lateral axis no longer identifies followers.
    # Only cap the extrapolation of a braking follower behind the trailer,
    # aligned with its centreline and capable of stopping before its tail.
    trailer = rig[:, 1:2]
    dx, dy = (now[..., :2]-trailer[..., :2]).unbind(-1)
    c, s = trailer[..., 2], trailer[..., 3]
    along = c*now[..., 2]+s*now[..., 3]
    lateral = c*dy-s*dx
    gap = -(c*dx+s*dy)-trailer[..., 4]-o["agent_attr"][..., 0]/2
    speed = now[..., 4].float()
    brake = (-now[..., 5].float()).clamp_min(.01)
    stopping = speed/(2*brake)
    bending = (trailer[..., 9].bool() & ~rig[:, 3:4, 9].bool() & (s.abs() > 0)
               & (along > .95) & (lateral.abs() <= trailer[..., 5])
               & (front < rear) & (now[..., 5] < 0) & (speed > 0)
               & (gap > speed*stopping))
    velocity = now[..., 7:9].masked_fill(following[..., None], 0.)
    t = torch.arange(1, paths.size(2)+1, device=paths.device) * .1
    # A vehicle about to stop only covers its stopping distance.
    halting = moving_slowly & (now[..., 5] < -.3)
    travel = torch.where((bending | halting)[..., None], torch.minimum(t, stopping[..., None]), t)
    xy = now[:, :, None, :2] + velocity[:, :, None]*travel[..., None]
    # Fast overtakers are not slow followers. Check near-term side impact
    # until they are clear of the front bumper.
    closing = now[..., 7] - o["ego_hist"][:, -1, 3:4]
    tail = now[..., 0] - (now[..., 2:4].abs()*o["agent_attr"][..., :2]).sum(-1)/2
    passing = (now[..., 6].bool() & (now[..., 4] > 2.) & (tail < rig[:, :1, 0]+rig[:, :1, 4])
               & (now[..., 1].abs() > half_width) & (closing > 0) & (now[..., 2] > 0))

    angle = o["poses"][:, 5:37, 2]
    xy, angle = passing_poses(o, passing, t, xy, angle)
    delta = xy[:, None, :, None, :, None] - centers[:, :, None, None]
    angle = angle[:, None, :, None, :, None]
    half = o["agent_attr"][:, None, :, None, None, None, :2]/2
    sep = box_separation(delta, yaw[:, :, None, None], angle, half, rig)
    # box_separation already reduced the body axis. Drop the singleton mode axis.
    hit = sep.squeeze(-2) <= 0
    return ((hit.any(-1) & moving_slowly[:, None]) |
            (hit[..., :10].any(-1) & passing[:, None])).any(-1)


@torch.no_grad()
def interactions(o, ids, centers, yaw, world, paths):
    """Separating axes of both boxes. Reduce only after testing every body at every time."""
    future, logits, active = world
    other = future[:, :-1]
    prob = logits[:, :-1].softmax(-1)
    rig = o["rig_bodies"]
    half = take(o["agent_attr"][..., :2], ids)[:, None, :, None, None, None]/2
    delta = other[..., None, :2] - centers[:, :, None, None]
    v = other[..., 2:4]
    initial = take(o["poses"][:, 5:37, 2], ids)
    heading = torch.where(v.square().sum(-1) > .01, torch.atan2(v[..., 1], v[..., 0]+1e-7),
                          initial[:, None, :, None, None])
    a = yaw[:, :, None, None]
    b = heading[..., None]
    sep = box_separation(delta, a, b, half, rig)
    sep = sep.masked_fill(~active[:, None, :, None, None], 200.)
    # Evaluate whole trajectories per mode. A broad positional sigma alone is not contact.
    keep = (prob >= .05) | (prob == prob.amax(-1, keepdim=True))
    hit = sep.amin(-1) <= 0
    h = paths[:, :, None, None, :, 2]
    x, y = local(other[..., :2]-paths[:, :, None, None, :, :2], h).unbind(-1)
    c, s = (heading-h).cos().abs(), (heading-h).sin().abs()
    l, w = half.squeeze(-2).unbind(-1)
    gap = x-c*l-s*w-scorer.EGO_FRONT_M
    ahead = (x > 0) & (y.abs() < scorer.EGO_WIDTH_M/2+s*l+c*w) & active[:, None, :, None, None]
    need = scorer.GAP_M + scorer.GAP_S*paths[:, :, None, None, :, 3]
    ratio = torch.where(ahead, gap/need, 1.).amin(-1).clamp(0, 1)
    penalty = torch.where(hit, 1., .8*(1-ratio))
    no_col = 1-(penalty*prob).sum(-1).amax(-1)
    expected = (hit*prob).sum(-1).amax(-1)
    worst = (hit & keep).any((-1, -2)).float()
    sep = sep.masked_fill(~keep[..., None], 200.)
    times = torch.arange(1, T+1, device=sep.device)*.5
    ttc = torch.where(sep <= 0, times, 8.).amin((-1, -2, -3))
    headway = ratio.masked_fill(~keep, 1.).amin((-1, -2))
    v_cond = (prob[..., None] * other[..., 2:4].norm(dim=-1)).sum(-2)
    u_prob = logits[:, -1:].softmax(-1)
    v_uncond = (u_prob[..., None] * future[:, -1:, ..., 2:4].norm(dim=-1)).sum(-2)
    v0 = take(o["agents"][:, :, -1, 4], ids)[:, None, :, None].float()
    a_cond = torch.diff(v_cond, dim=-1, prepend=v0.expand_as(v_cond[..., :1])) / .5
    a_uncond = torch.diff(v_uncond, dim=-1, prepend=v0.expand_as(v_uncond[..., :1])) / .5
    induced = (a_uncond-a_cond).relu().masked_fill(~active[:, None, :, None], 0.).amax((-1, -2))
    return expected, worst, sep.amin((-1, -2, -3)), ttc, induced, headway, no_col


def signal_features(o, progress, speed, end=None):
    meta = o["corridor_meta"]
    goal, line = meta[:, 2:3], meta[:, 4:5]
    crossed = ((progress > 0) & (progress >= line)) | (progress > goal+1.)
    gap = meta[:, 1:2]-(progress if end is None else end)
    braking = speed*CFG.accel_lag_s+speed.square()/(2*CFG.stop_decel)
    return crossed.float(), (braking-(gap-CFG.stop_margin_m).relu()).relu()


def boundary_corners(paths, rig):
    """Step 0 evaluates the fixed tractor envelope, including the initial pose.
    Collision checks continue to use the actual rig dimensions.
    """
    centers, yaw = footprints(paths, rig)
    initial = rig[:, None, None].expand(-1, paths.size(1), -1, -1, -1)
    centers = torch.cat((initial[..., :2], centers), 2)
    c = torch.cat((initial[..., 2], yaw.cos()), 2)
    s = torch.cat((initial[..., 3], yaw.sin()), 2)
    front = torch.stack((c, s), -1)*rig[:, None, None, :, 4:5]
    side = torch.stack((-s, c), -1)*rig[:, None, None, :, 5:6]
    corners = torch.stack([centers+i*front+j*side for i in (-1, 1) for j in (-1, 1)], -2)
    zero = torch.zeros_like(paths[:, :, :1])
    poses = torch.cat((zero, paths), 2)
    a = poses[..., 2]
    axis = torch.stack((a.cos(), a.sin()), -1)
    lateral = torch.stack((-axis[..., 1], axis[..., 0]), -1)
    tractor = torch.stack([poses[..., :2] + x*axis + y*lateral
                           for x in (-scorer.EGO_REAR_M, scorer.EGO_FRONT_M)
                           for y in (-scorer.EGO_WIDTH_M/2, scorer.EGO_WIDTH_M/2)], -2)
    return torch.cat((tractor.unsqueeze(-3), corners[..., 1:, :, :]), -3)


def road_features(o, paths, corners):
    ref = o["corridor"]
    s, offset = project(ref, corners)
    idx = station(ref, s).round().long()
    left, right = take(ref[..., 6:8], idx).unbind(-1)
    present = o["rig_bodies"][:, None, None, :, None, 9].bool()
    signed = torch.maximum(offset-left, right-offset).masked_fill(~present, -torch.inf).amax((-2, -1))
    outside = signed.relu()
    peak = outside[..., 1:].amax(-1)
    recovering = (outside[..., -1] < outside[..., 0]) & (peak <= outside[..., 0])
    edge = torch.where(recovering, outside[..., -1], peak)
    front = s.masked_fill(~present, -torch.inf).amax((-2, -1))[..., 5::5]
    room = o["corridor_meta"][:, None, 0:1]-front
    tail = (paths[..., 4::5, 3].square()/(2*CFG.stop_decel)-room).relu().amax(-1)

    progress, d = project(ref, paths[..., :2])
    idx = station(ref, progress)
    allowed = interpolate(ref[..., 13], idx)
    excess = (paths[..., 3]-allowed).relu().sum(-1)*CFG.dt
    over, stop = signal_features(o, progress.amax(-1), paths[..., -1, 3], progress[..., -1])
    route = route_efficiency(o, progress, d, idx)
    return edge, over, stop, excess, route, tail


def route_efficiency(o, progress, d, idx):
    """Distance credited by the route divided by the integrated speed profile."""
    ref = o["corridor"]
    at = take(ref, idx.round().long())
    branch = ((at[..., 8:10]-d[..., None]).abs()
              .masked_fill((at[..., 8:10] == 0) | (at[..., 11:13] == 0), torch.inf).amin(-1))
    own_on = at[..., 10].bool()
    has_branch = ((at[..., 8:10] != 0) & (at[..., 11:13] != 0)).any(-1)
    half = at[..., 5]*.5
    in_own = own_on & (d.abs() <= half)
    in_branch = branch <= half
    no_route = ~own_on & ~has_branch
    credit = torch.where(in_own | no_route, 1.,
                         torch.where(in_branch, torch.where(own_on, .60, 1.), 0.))
    meta = o["corridor_meta"]
    if meta.shape[1] >= 7:  # Pre-5B archives have no explicit exit requirement.
        delta, deadline = meta[:, 5:6, None], meta[:, 6:7, None]
        multi = multi_exit(delta, deadline)
        target_lane = torch.where(delta > 0, at[..., 9], at[..., 8])
        toward = (target_lane != 0) & ((d-target_lane).abs() <= half)
        step = exit_credit(torch.where, toward, d.abs() <= half, progress, deadline)
        credit = torch.where(multi, step, credit)
    ds = torch.diff(progress, dim=-1, prepend=torch.zeros_like(progress[..., :1]))
    earned = (credit * ds).sum(-1)
    target = interpolate(ref[..., 15], idx).sum(-1)*CFG.dt
    return (earned/target.clamp_min(10.)).clamp(0., 1.)


def physics(o, paths, controls, ids=None, world=None):
    """Batch of arbitrary candidates. Four-channel archives lack articulation only."""
    if paths.shape[-1] == 4:
        replay, _ = rollout(o, controls)
        paths = torch.cat((paths, replay[..., 4:]), -1)
    short = paths[:, :, 4::5]
    rig = o["rig_bodies"]
    centers, yaw = footprints(short, rig)
    if world is None:
        zero = torch.zeros_like(paths[..., 0, 0])
        traffic = zero, zero, zero+200., zero+8., zero, zero+1., zero+1.
    else:
        traffic = interactions(o, ids, centers, yaw, world, short)
    corners = boundary_corners(paths, rig)
    edge, over, stop, excess, progress, tail = road_features(o, paths, corners)
    state = o["ego_hist"][:, None, -1]
    def derivative(x, start):
        return torch.diff(x, dim=-1, prepend=start.expand_as(x[..., :1]))/CFG.dt
    acc = derivative(paths[..., 3], state[..., 3:4])
    d = torch.diff(paths[..., 2], dim=-1, prepend=torch.zeros_like(acc[..., :1]))
    lat = paths[..., 3]*torch.atan2(d.sin(), d.cos())/CFG.dt
    jerk = derivative(acc, state[..., 4:5])
    hold = round(CFG.steer_delay_s/CFG.dt)
    rate = F.pad(controls[..., hold:, 0].clamp(-P.STEER_RATE_MAX, P.STEER_RATE_MAX), (hold, 0))
    wheel = (state[..., 6:7]+(rate*CFG.dt).cumsum(-1)).clamp(-RIG.front_max(), RIG.front_max())
    steer = derivative(wheel, state[..., 6:7])
    valid = o["prev_valid"][:, None, :4]
    err = (short[:, :, :4, :2]-o["prev_plan"][:, None, :4, :2]).norm(dim=-1)
    continuity = (valid*err).sum(-1)/valid.sum(-1).clamp_min(1)
    features = torch.stack((*traffic[:5], edge, over, stop, excess, progress,
                            acc.square().mean(-1), lat.abs().amax(-1), jerk.square().mean(-1),
                            steer.abs().amax(-1), continuity, tail, *traffic[5:]), -1)
    return features


def terminal_features(o, paths):
    """8초 뒤의 속도와 차로 종료 위험, 목적지로 이어지는 구간의 비율을 계산한다."""
    ref = o["corridor"].float()
    end = paths[..., -1, :4].float()
    s, d = project(ref, end[..., :2])
    idx = station(ref, s)
    at = take(ref, idx.round().long())
    cap = interpolate(ref[..., 13], idx)
    ratio = torch.where(cap < .5, 1., end[..., 3]/cap.clamp_min(.5)).clamp(0., 1.5)
    w_end = o["corridor_meta"][:, :1]
    goal = o["corridor_meta"][:, 2:3]
    true_end = (w_end < 200.) & (w_end < goal-15.)
    lane_end_risk = (1.-(w_end-s)/80.).clamp(0., 1.)*true_end.float()
    half = at[..., 5]*.5
    own = at[..., 10].bool() & (d.abs() <= half)
    branch = ((at[..., 8:10] != 0) & at[..., 11:13].bool() &
              ((at[..., 8:10]-d[..., None]).abs() <= half[..., None])).any(-1)
    ahead = s[..., None]+torch.arange(1, 101, device=s.device)
    in_left = (at[..., 8] != 0) & ((d-at[..., 8]).abs() <= half) & (d.abs() > half)
    in_right = (at[..., 9] != 0) & ((d-at[..., 9]).abs() <= half) & (d.abs() > half)
    a_idx = station(ref, ahead).round().long()
    lane_on = torch.where(in_left[..., None], take(ref[..., 11], a_idx),
                          torch.where(in_right[..., None], take(ref[..., 12], a_idx), take(ref[..., 10], a_idx)))
    valid = ahead <= w_end[:, :, None]
    fraction = (lane_on*valid).sum(-1)/valid.float().sum(-1).clamp_min(1.)
    return torch.stack((ratio, lane_end_risk, (own | branch).float(), fraction), -1)


class Scorer(nn.Module):
    def __init__(self):
        super().__init__()
        self.query = embed(T*5)
        self.cross = CrossAttnLayer(D)
        self.phys_head = nn.Sequential(nn.Linear(25, D), nn.GELU(), nn.Linear(D, 9))
        self.scene_head = nn.Sequential(nn.Linear(D+25, D), nn.GELU(), nn.Linear(D, 9))
        self.register_buffer("courtesy_active", torch.tensor(False))
        self.court_gain = nn.Parameter(torch.tensor(0.))
        self.legacy_court = False
        self.register_buffer("value_weight", torch.tensor(0.))
        self.legacy_value = False
        self.value_head = nn.Sequential(nn.Linear(D+4, 64), nn.SiLU(), nn.Linear(64, 1))
        nn.init.zeros_(self.value_head[-1].weight)
        nn.init.zeros_(self.value_head[-1].bias)

    def forward(self, paths, accel_req, enc, features, safety_limits=False, value_weight=None, terminal=None, contact=None):
        x, y, yaw, speed = paths[..., 4::5, :4].unbind(-1)
        sample = torch.stack((x/50, y/50, yaw, speed/20, accel_req[..., 4::5]), -1)
        h = self.cross(self.query(sample.flatten(-2).to(self.query[0].weight.dtype)), *enc)
        edge, over, stop, excess = features[..., 5:9].unbind(-1)
        tail = features[..., 15] > 0
        outside = edge > .05
        drivable = torch.where(outside, (-3*edge).exp(), 1.)*(~tail)
        signal = ((over == 0) & (stop == 0)).float()
        speed_cap = (-.2*excess).exp()
        basis = torch.stack((drivable, tail.float(), outside.float(), signal, speed_cap,
                             features[..., 9], (-.5*features[..., 14]).exp()), -1)
        # Keep the original 23 columns in order. Legacy road caches contain no actors.
        extra = features[..., 16:] if features.size(-1) > 16 else torch.ones_like(features[..., :2])
        # Only v1 used the unconstrained MLP for induced braking. In v2 the
        # residual must be independent of braking for the logit to be monotone.
        induced = features[..., 4:5] if self.legacy_court else torch.zeros_like(features[..., 4:5])
        base = torch.cat((features[..., :4], induced, features[..., 5:16]), -1)
        phys_in = torch.cat((base.asinh(), basis, extra), -1).to(h.dtype)
        scene = torch.cat((h, phys_in), -1)
        logits = self.phys_head(phys_in) + self.scene_head(scene)
        if terminal is not None:
            context = scene if self.legacy_value else h
            value = self.value_head(torch.cat((context, terminal.to(h.dtype)), -1))
            logits = torch.cat((logits[..., :8], value), -1)
        if value_weight is None:
            value_weight = self.value_weight
        y = logits.float().sigmoid()
        court_phys = ((3.-features[..., 4])/2.).clamp(0., 1.)
        court_logit = logits[..., 6].float()-F.softplus(self.court_gain)*(1.-court_phys)
        traffic = enc[1][:, 5:37].any(-1, keepdim=True)
        active_court = y[..., 6] if self.legacy_court else torch.where(traffic, court_logit.sigmoid(), 1.)
        court = torch.where(self.courtesy_active, active_court, torch.where(traffic, 1., y[..., 6]))
        y = torch.cat((y[..., :6], court[..., None], y[..., 7:]), -1)
        safety = y[..., :4]
        if safety_limits:
            clear = torch.ones_like(edge) if contact is None else (~contact).float()
            bound = torch.stack((clear, drivable, signal, speed_cap), -1)
            safety = torch.minimum(safety, bound)
            y = torch.cat((safety, y[..., 4:]), -1)
        # torch.prod's backward synchronizes with the host. Keep the teacher's
        # quality term and multiply the four factors explicitly for CUDA graphs.
        a, b, c, d = safety.unbind(-1)
        quality = total_score(torch.ones_like(safety), y[..., 4:8], y[..., 8], value_weight)
        return y, (a*b*c*d)*quality


def load_trajectory_weights(net, checkpoint):
    state = checkpoint["model"].copy()
    state.setdefault("scorer.courtesy_active", torch.tensor(False))
    net.scorer.legacy_court = "scorer.court_gain" not in state and bool(state["scorer.courtesy_active"])
    state.setdefault("scorer.court_gain", torch.tensor(0.))
    state.setdefault("scorer.value_weight", torch.tensor(0.))
    key = "scorer.value_head.0.weight"
    width = state[key].size(1) if key in state else D+4
    net.scorer.legacy_value = width == D+25+4
    layer = net.scorer.value_head[0]
    if width in (D+4, D+25+4) and width != layer.in_features:
        net.scorer.value_head[0] = nn.Linear(width, 64).to(layer.weight)
    if not any(k.startswith("scorer.value_head.") for k in state):
        state["scorer.value_weight"] = torch.tensor(0.)
        for key, value in net.scorer.value_head.state_dict().items():
            state["scorer.value_head."+key] = value
    for head in ("phys_head", "scene_head"):
        key = f"scorer.{head}.0.weight"
        if state[key].size(1) == getattr(net.scorer, head)[0].in_features-2:
            state[key] = F.pad(state[key], (0, 2))
    net.load_state_dict(state)


class TrajectoryModel(Forecast):
    def __init__(self):
        super().__init__()
        self.proposal = Proposal()
        self.scorer = Scorer()

    def load_forecast(self, checkpoint):
        self.encoder.load_state_dict({k[8:]: v for k, v in checkpoint["model"].items() if k.startswith("encoder.")})
        self.world.load_state_dict({k[6:]: v for k, v in checkpoint["model"].items() if k.startswith("world.")})

    def forward(self, o, safety_limits=False, value_weight=None, empty=False):
        enc = self.encoder(o)
        knots, paths, controls, angle = self.proposal(o, enc)
        ids = world = None
        if not empty:
            ids = relevant(o, paths)
            # Append a masked query to measure induced braking against unconditional traffic.
            candidates = paths[:, :, 4::5, :4]
            queries = torch.cat((candidates, candidates[:, :1]), 1)
            present = (torch.arange(K+1, device=paths.device) < K).expand(len(paths), -1)
            world = self.world(o, enc, ids, queries, present)
        features = physics(o, paths, controls, ids, world)
        heads, scores = self.scorer(paths, controls[..., 1], enc, features, safety_limits, value_weight,
                                    terminal_features(o, paths), slow_contact(o, paths) if safety_limits else None)
        choice = scores.argmax(1)
        applied = torch.stack((angle/P.WHEEL_PER_APPLIED, controls[..., 1]), -1)
        result = dict(knots=knots, paths=paths, controls=controls, features=features, heads=heads,
                      scores=scores, choice=choice, traj=take(paths, choice), selected_controls=take(applied, choice))
        if world is not None:
            result.update(ids=ids, active=world[2], future=world[0][:, :K], logits=world[1][:, :K])
        return result
