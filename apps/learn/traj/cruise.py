"""Longitudinal plan and lane preferences shared by the coupled road planners."""
from functools import lru_cache

import numpy as np
import torch

from .v3 import CFG, interpolate, project, scorer, station, take
from .v3_obs import CRUISE


# Three seconds of signal, a four-second move and time to meet a second gap
# when the first one closes, for every lane still to be crossed.
EXIT_LANE_S = 45.
EXIT_NEAR_M, EXIT_FAR_M = 260., 1500.
# A pass away from the exit side ends before the way back has to begin.
PASS_S = 20.
FOLLOW_BRAKE_MAX = 3.
HISTORY_STEP_S = .5
# Beyond this deceleration the neighbour drops in behind the rig instead.
MERGE_YIELD_MAX, MERGE_YIELD_MIN = 2., .25
MERGE_MOVE_S = 7.
# Quadratic plan over six seconds: weights of the speed error, of the part
# above the bound, of the acceleration and of its rate.
PLAN_STEPS, PLAN_DT, PLAN_ITERATIONS = 12, .5, 16
W_TRACK, W_OVER, W_ACC, W_JERK = 1., 4., .4, 1.2
LEAD_DECEL, COMFORT_BRAKE, STOP_DV = 1.3, 1.2, .6
# Curve bounds ahead of the truck already fall this gently.
PREVIEW_DECEL = .5
# Time and speed difference for falling back past one vehicle.
EXIT_GAP_S, GAP_DV = 4., 2.
# A pass must bring the truck this much faster past the lead within the time.
PASS_LOOK_S, PASS_DV = 10., 2.
# Part of the front distance a gap may lack. The truck opens it after moving in.
GAP_SHORT = .15
WALKING = 2.


def driving(o):
    """Speeds allowed zero to six seconds ahead, the road's limit, the headway and the last request."""
    if "cruise" in o:
        return o["cruise"].split(tuple(CRUISE.values()), -1)
    # Archived observations lack the rules' own inputs.
    ref, now = o["corridor"], o["ego_hist"][:, -1].float()
    ahead = torch.arange(CRUISE["speeds"], device=now.device)*now[:, 3:4].clamp_min(3.)
    return interpolate(ref[..., 15], station(ref, ahead)), ref[:, 30, 15:16], 1.3, now[:, 4:5]


def exit_reach(o, lanes):
    """Distance ahead of an exit where crossing that many lanes has to begin.

    The posted limit keeps the distance stable while the truck queues or brakes.
    """
    pace = o["ego_hist"][:, -1, 3:4].float().maximum(driving(o)[1])
    return (EXIT_LANE_S*lanes*pace).clamp(EXIT_NEAR_M, EXIT_FAR_M), pace


def required_lanes(o):
    """Lanes the route needs crossed now, positive to the right as the lever, zero for none."""
    delta, due = o["corridor_meta"][:, 5:6], o["corridor_meta"][:, 6:7]
    reach, _ = exit_reach(o, delta.abs())
    return torch.where((due >= 0) & (due < reach), delta, 0.)


@lru_cache(maxsize=None)
def plan_matrices(device, dtype):
    """Fixed maps of the unconstrained quadratic problem.

    From a speed goal and the last request to the accelerations, from these to
    speeds and distances, and from the steps to 10 Hz.
    """
    n, dt = PLAN_STEPS, PLAN_DT
    speed = np.tril(np.ones((n, n)))*dt
    distance = np.tril(np.arange(n)[:, None]-np.arange(n)+.5)*dt**2
    rate = np.eye(n)-np.eye(n, k=-1)
    inverse = np.linalg.inv((W_TRACK+W_OVER)*speed.T@speed+W_ACC*np.eye(n)+W_JERK*rate.T@rate/dt**2)
    nodes = np.r_[0., (np.arange(n)+.5)*dt, n*dt+1.5]
    blend = np.stack([np.interp(np.arange(80)*CFG.dt, nodes, row) for row in np.eye(n+2)], 1)[:, :-1]
    return tuple(torch.tensor(x, dtype=dtype, device=device) for x in
                 (inverse@speed.T, inverse[:, 0]*W_JERK/dt**2, speed, distance, (np.arange(n)+1)*dt, blend))


class RoadDemand:
    """Compute once per scene, before proposing or selecting a trajectory."""

    def __init__(self, o):
        ref, meta = o["corridor"], o["corridor_meta"]
        history = o["ego_hist"]
        state = history[:, -1]
        v = state[:, 3:4].float().clamp_min(0.)
        self.speed = v
        self.line = meta[:, 1:2]
        delta, due = meta[:, 5:6], meta[:, 6:7]
        planned = (delta != 0) & (due >= 0)
        side = required_lanes(o).sign()
        self.required = side != 0
        self.near = planned & (due < EXIT_NEAR_M)
        reach, pace = exit_reach(o, delta.abs()+1)
        self.bound = torch.where(planned & (due < reach+PASS_S*pace), delta.sign(), 0.)
        # A reference switch reverses the sign of the lateral offset. Use
        # measured motion and the actual blinker only. Do not import the
        # rule planner's requested or executing lane into the policy.
        past_s, past_d = project(ref, history[..., :2])
        valid = (history[..., 9] > 0) & (past_s >= ref[:, :1, 4])
        lever = state[:, 8:9]
        position = past_d[:, -1:]
        quarter = ref[:, 30, 5:6]*.25
        self.settling = (valid & (past_d*lever > quarter)).any(1, keepdim=True)
        self.crossing = -lever*position > quarter

        # A merge may start outside the lane. Test projected motion in the
        # local tangent frame rather than a rectangle along the ego heading.
        actors = o["agents"][:, :, -1]
        s, offset = project(ref, actors[..., :2])
        lane = take(ref, station(ref, s).round().long())
        cosine = (actors[..., 2:4]*lane[..., 2:4]).sum(-1)
        lateral = (actors[..., 3]*lane[..., 2]-actors[..., 2]*lane[..., 3])*actors[..., 4]
        self.agent_motion = s, offset, lane, cosine, lateral
        speed = actors[..., 4]*cosine
        half_length = o["agent_attr"][..., 0]*.5
        gap = s-half_length-scorer.EGO_FRONT_M
        # Anticipate the front and rear distances in lane_gap.hpp before
        # steering across. Use the measured rig, including the trailer.
        rig = o["rig_bodies"]
        rear = rig[..., 0] - (rig[..., 2:4].abs()*rig[..., 4:6]).sum(-1)
        rear = rear.masked_fill(rig[..., 9] == 0, torch.inf).amin(-1, keepdim=True)
        behind = rear-s-half_length
        speed_diff = v-speed
        front_need = CFG.lead_gap_m+.5*v+3*speed_diff.relu()
        rear_need = CFG.lead_gap_m+3*(-speed_diff).relu()
        cost = (1-torch.maximum(gap/front_need, behind/rear_need)).clamp(0., 1.)
        other_lane = lane[..., 8:10]
        occupied = (offset[..., None]-other_lane).abs() <= (lane[..., 5:6]+o["agent_attr"][..., 1:2])*.5
        occupied &= (other_lane.abs() >= lane[..., 5:6]*.5) & (cosine[..., None] > 0) & (actors[..., 6:7] > 0)
        self.gap_cost = (cost[..., None]*occupied).amax(1)

        # From the adjacent lane, every centreline candidate returns to the
        # reference. Without a signal, hold the present lane until its gap opens.
        # With one, a slow queue can still close the gap: wait for a vehicle beside.
        inside = ((offset.abs() <= (lane[..., 5]+o["agent_attr"][..., 1])*.5)
                  & (cosine > 0) & (actors[..., 6] > 0))
        shortfall = (cost*inside).amax(1, keepdim=True)
        away = position.abs() > ref[:, 30, 5:6]*.5
        blocked = torch.where(lever*position <= 0, shortfall > 0, shortfall >= 1)
        self.hold = torch.where(away & blocked, position.sign(), 0.)

        # Where the neighbour's lane runs into the reference, the rig must have
        # passed it entirely before that point. Otherwise it is the lead now,
        # unless even the strongest following brake cannot drop in behind it.
        beside = ref[..., 8:10]
        joins = (beside != 0) & (beside.abs() < .75*ref[..., 5:6]) & (ref[..., 14:15] > 0)
        after = joins[:, None] & (ref[:, None, :, 4:5] > s[..., None, None])
        join = ref[:, None, :, 4:5].masked_fill(~after, torch.inf).amin(2)
        clear = (s+half_length-rear)/speed_diff.clamp_min(.01)
        conflict = occupied & (join-scorer.EGO_FRONT_M < (v*clear)[..., None])
        # The lane the truck is still in can end too. Leave it a lateral move earlier.
        end = self.lane_end(ref, position)
        own = torch.where(end > scorer.EGO_FRONT_M,
                          (end-scorer.EGO_FRONT_M-4*v).maximum(v/2), torch.inf)[:, None].expand(-1, s.size(1), -1)
        closing_in = (inside & away)[..., None] & (own < (v*clear)[..., None])
        self.merge_room(o, torch.cat((conflict, closing_in), -1), torch.cat((join-scorer.EGO_FRONT_M, own), -1),
                        gap, behind, speed)
        merging = conflict.any(-1)
        merging &= self.closing_brake(gap, speed_diff) <= FOLLOW_BRAKE_MAX

        closing = (offset+self.sidestep(o, ref, actors, lane, offset)).abs() < lane[..., 5]*.5
        lead = ((actors[..., 6] > 0) & (cosine > .7) & (gap > 0)
                & ((offset.abs() < lane[..., 5]*.52) | closing | merging
                   | ((self.hold != 0) & ((offset-position).abs() < lane[..., 5]*.52))))
        self.distance, j = gap.masked_fill(~lead, torch.inf).min(1, keepdim=True)
        # A lead that pulls away does not hold the truck up.
        pace = actors[..., 4].gather(1, j)
        self.passing = (self.distance < (15+4*v).clamp_max(100.)) & (pace+PASS_DV < ref[:, 30, 15:16]) & (pace < v+1.)
        # Left and right: how far the first vehicle there lets the truck come,
        # against its own lead.
        reach = (gap+PASS_LOOK_S*speed.relu())[..., None].masked_fill(~occupied | (gap <= 0)[..., None], torch.inf).amin(1)
        self.gains = reach > self.distance+PASS_LOOK_S*(pace.relu()+PASS_DV)
        needed = self.closing_brake(gap, speed_diff).masked_fill(~lead, 0.).amax(1, keepdim=True)
        self.follow = -needed.clamp_max(FOLLOW_BRAKE_MAX)
        # During a signalled pass the reference can still be the old lane.
        # Once the other vehicle has cleared the tractor's projected width,
        # keep the closing-speed brake but do not brake a second time
        # to follow a vehicle on the other side of the divider.
        width = actors[..., 3].abs()*o["agent_attr"][..., 0]+actors[..., 2].abs()*o["agent_attr"][..., 1]
        aside = (lever*position < 0) & (actors[..., 1]*lever > .5*(scorer.EGO_WIDTH_M+width))

        # Leave a full lateral move before entering the exit horizon, and the
        # same room again for every further lane.
        # No operator speed offset when positioning for a required exit.
        approach = planned & (due <= EXIT_NEAR_M*delta.abs()+4*v)
        there = torch.where(side[..., None] > 0, occupied[..., 1:], occupied[..., :1])[..., 0]
        table, _, headway, _ = driving(o)
        free = (speed+.5*(gap-CFG.lead_gap_m-headway*speed).relu()).masked_fill(~lead, torch.inf)
        free = table[:, 1:2].minimum(free.amin(1, keepdim=True))
        opening = self.gap_speed(there, s-half_length, s+half_length, speed, rear, free)
        opening = torch.where(self.required, opening, torch.inf)
        flow = (speed.relu()*there).sum(1, keepdim=True)/there.sum(1, keepdim=True)
        self.plan(o, (lead, gap, speed, actors[..., 5], aside), needed, self.exit_speed(ref, delta, due, flow), approach, opening)

        self.change = torch.where(self.crossing, lever, side)

    @staticmethod
    def exit_speed(ref, delta, due, flow):
        """Speed bound on the way to a fork that opens late, as a function of distance.

        Only the length shared with the new lane is available for moving
        across. Reserve four seconds per lane, two to settle and the time for
        a gap to come alongside, with braking up to the opening. Slower than
        the mean speed of the lane being entered (flow, not finite when it is
        empty), the gaps only close faster from behind.
        """
        offset = torch.where(delta < 0, ref[..., 8], ref[..., 9]).abs()
        usable = ((offset >= ref[..., 5]*.5) & (offset <= ref[..., 5]*1.6)
                  & (ref[..., 4] >= 0) & (ref[..., 14] > 0))
        begins = ref[..., 4].masked_fill(~usable, torch.inf).amin(-1, keepdim=True)
        pace = ((due-begins).relu()/(4*delta.abs()+2+EXIT_GAP_S)).clamp_min(5.)
        pace = pace.maximum(torch.where(flow.isfinite(), flow-GAP_DV, 0.))
        return lambda s: (pace.square()+2*CFG.stop_decel*(begins-s).relu()).sqrt()

    @staticmethod
    def gap_speed(there, tail, front, speed, rear, free):
        """Speed that brings the rig alongside the gap it reaches first in the required lane.

        A gap lies behind one vehicle and ends at the next. The last vehicle
        always has room behind it, and the first one ahead of it.
        """
        speed = speed.relu()
        front_need = CFG.lead_gap_m+.5*speed
        # How far the truck may be ahead of its present place in the flow, and
        # how far it has to be for the vehicle that will follow.
        most = tail-scorer.EGO_FRONT_M-front_need
        follows = there[:, None] & (front[:, None] < front[..., None])
        least = front[:, None]+CFG.lead_gap_m+3*(speed[:, None]-speed[..., None]).relu()-rear[..., None]
        least = least.masked_fill(~follows, -torch.inf).amax(-1)
        shift = least.maximum(most.clamp_max(0.))
        time = torch.where(shift > 0, shift/(free-speed).clamp_min(.1), -shift/GAP_DV)
        time = time.masked_fill(~there | (least-most > GAP_SHORT*front_need), torch.inf)
        time, i = time.min(1, keepdim=True)
        ahead = (front+CFG.lead_gap_m+3*(speed-free).relu()-rear).relu()/(free-speed).clamp_min(.1)
        ahead = ahead.masked_fill(~there, 0.).amax(1, keepdim=True)
        place = most.maximum(least).gather(1, i)
        target = (speed.gather(1, i)+(.5*place).clamp_min(-GAP_DV)).clamp_min(3.)
        return torch.where(ahead <= time, torch.inf, target)

    @staticmethod
    def lane_end(ref, position):
        """Station where the adjacent lane the truck occupies ends, infinite when it does not."""
        lane = torch.where(position > 0, ref[..., 8], ref[..., 9])
        there = ((lane*position.sign() >= .5*ref[..., 5]) & (lane.abs() <= 1.6*ref[..., 5])) | (ref[..., 14] == 0)
        ends = ~there & (ref[..., 4] > 0) & there[:, 30:31]
        return ref[..., 4].masked_fill(~ends, torch.inf).amin(-1, keepdim=True)

    def merge_room(self, o, conflict, room, gap, behind, speed):
        """Open the standstill gap behind a neighbour beside the rig by the time the lanes meet.

        A free lane on the other side is taken instead while there is time to change.
        The last column is the end of the truck's own lane, where only the truck can give way.
        """
        v, ref = self.speed, o["corridor"]
        beside = conflict & ((gap <= 0) & (behind < 0))[..., None] & (room > 0)
        # The neighbour reaches the far edge of that gap after this long.
        arrival = (room+(CFG.lead_gap_m-gap)[..., None])/speed.clamp_min(.1)[..., None]
        distance = room.clamp_min(.1)
        brake = 2*(v[..., None]*arrival-distance)/arrival.square()
        # Stopping short of the point needs no more than this.
        brake = torch.where(brake*arrival > v[..., None], v[..., None].square()/(2*distance), brake)
        brake, own = brake.masked_fill(~beside, 0.).split((2, 1), -1)
        own = own.clamp_max(MERGE_YIELD_MAX).amax(1)
        # A slower neighbour can still drop in behind the rig. A faster one passes, so the truck keeps giving way.
        share = torch.where(speed[..., None] > v[..., None], 1., (2-brake/MERGE_YIELD_MAX).clamp(0., 1.))
        brake = (brake*share).clamp_max(MERGE_YIELD_MAX).amax(1)
        lanes, routes = ref[:, 30, 8:10], ref[:, 30, 11:13]
        width = ref[:, 30, 5:6]
        free = ((lanes.abs() >= .5*width) & (lanes.abs() <= 1.6*width) & (routes > 0)
                & (self.gap_cost == 0) & (o["corridor_meta"][:, 5:6] == 0))
        time = (room/v.clamp_min(.1)[..., None]).masked_fill(~beside, torch.inf).amin(1)[:, :2]
        dodge = (brake > MERGE_YIELD_MIN).flip(-1) & free & (time.flip(-1) > MERGE_MOVE_S)
        # Positive left, as the lateral offsets.
        self.dodge = dodge[:, :1].float()-dodge[:, 1:].float()
        needed = brake.masked_fill(dodge.flip(-1), 0.).amax(-1, keepdim=True).maximum(own)
        # Below the smallest braking the ceiling rises evenly to full acceleration.
        ease = (needed/MERGE_YIELD_MIN).clamp_max(1.)
        limit = CFG.accel_max-ease*(CFG.accel_max+MERGE_YIELD_MIN)-(needed-MERGE_YIELD_MIN).relu()
        self.yielding = torch.where(needed > 0, limit, 100.)

    @staticmethod
    def sidestep(o, ref, actors, lane, offset):
        """Lateral move in two seconds. A vehicle turning towards the lane's direction ends its turn there."""
        def relative(state, at):
            return torch.atan2(state[..., 3]*at[..., 2]-state[..., 2]*at[..., 3],
                               state[..., 2]*at[..., 2]+state[..., 3]*at[..., 3])
        before = o["agents"][:, :, -2]
        there = take(ref, station(ref, project(ref, before[..., :2])[0]).round().long())
        now = relative(actors, lane)
        rate = (now-relative(before, there))/HISTORY_STEP_S
        rate = rate.masked_fill(before[..., 6] == 0, 0.)
        slow = rate.abs() < .02
        rate = torch.where(slow, .02, rate)
        end = torch.where((now*rate < 0) & ~slow, (-now/rate).clamp_max(2.), 2.)
        move = actors[..., 4]*torch.where(slow, 2*now.sin(), (now.cos()-(now+rate*end).cos())/rate)
        # A vehicle beyond the adjacent lane enters that lane first.
        next_lane = torch.where(offset > 0, lane[..., 8], lane[..., 9])
        outside = (next_lane != 0) & (offset.abs() > next_lane.abs())
        reach = (next_lane-offset)
        limited = torch.where(offset > 0, move.maximum(reach), move.minimum(reach))
        return torch.where(outside, torch.where(before[..., 6] == 0, 0., limited), move)

    def plan(self, o, leads, needed, exit_speed, approach, opening):
        """Six seconds of acceleration that continue the last request within every speed bound ahead."""
        ref, v = o["corridor"], self.speed
        table, _, headway, last = driving(o)
        solve, first, speed, distance, t, blend = plan_matrices(v.device, v.dtype)
        now = o["ego_hist"][:, -1, 4:5].float()
        last = last.clamp(now-1.5, now+1.5).clamp(CFG.accel_min, CFG.accel_max)
        last = torch.where(v < .3, last.clamp_min(0.), last)
        lead_speed = self.lead_speed(*leads, headway, t)

        spacing = v.clamp_min(3.)
        # The table slows gently before every bend. One seen late is met by
        # the braking it needs, not at once.
        at = torch.arange(1, table.size(1), device=v.device)*spacing
        slope = table[:, :-1].square()-table[:, 1:].square()
        gentle = torch.nn.functional.pad(slope > 1.8*PREVIEW_DECEL*spacing, (0, 1))
        must = ((v.square()-table.square())[:, 1:]/(2*at)).masked_fill(gentle[:, 1:], 0.).amax(1, keepdim=True)
        catch = v-(1.1*must).clamp(COMFORT_BRAKE, -CFG.accel_min)*t
        gently = v-COMFORT_BRAKE*t

        end = o["corridor_meta"][:, :1]-scorer.EGO_FRONT_M-2.
        line = self.line-CFG.stop_margin_m
        stopping = (v.square()/(2*(line-CFG.accel_lag_s*v).clamp_min(.5))).masked_fill(line < 0, 0.)
        stop_decel = stopping.clamp(CFG.stop_decel, -CFG.accel_min)

        def before(room, decel):
            return (STOP_DV**2+2*decel*room.relu()).sqrt()-STOP_DV

        def bound(s):
            # Leaving a bend, half a second behind the drive axle still holds the lower speed.
            u = torch.stack((s/spacing, s/spacing-.5)).clamp(0., table.size(1)-1.001)
            cap = interpolate(table, u.transpose(0, 1).flatten(1)).view(len(s), 2, -1).amin(1).maximum(catch)
            strict = interpolate(ref[..., 15], station(ref, s)).minimum(exit_speed(s).maximum(gently))
            cap = torch.where(approach, cap.minimum(strict), cap).minimum(opening.maximum(gently))
            cap = cap.minimum(before(line-s, stop_decel)).minimum(before(end-s, CFG.stop_decel))
            cap = cap.minimum((v+self.yielding*t.clamp_max(3.)).relu())
            return cap.minimum(lead_speed(s))

        a = last*(1-t/t[-1])
        s = v*t
        for _ in range(PLAN_ITERATIONS):
            cap = bound(s)
            goal = W_TRACK*cap+W_OVER*(v+a@speed.T).minimum(cap)-(W_TRACK+W_OVER)*v
            a = (goal@solve.T+last*first).clamp(CFG.accel_min, CFG.accel_max)
            s = .5*(s+(v*t+a@distance.T).relu().cummax(1).values)
        self.target = cap[:, 1:2]
        # A close lead or a light that changes close ahead needs its full
        # braking from the start, not a later, stronger one.
        limit = CFG.accel_max
        for brake, begin, full in ((needed, 1., 1.5), (stopping, 1.6, 2.)):
            ease = ((brake-begin)/(full-begin)).clamp(0., 1.)
            limit = (CFG.accel_max-ease*(CFG.accel_max+brake.clamp_max(FOLLOW_BRAKE_MAX))).clamp_max(limit)
        profile = (torch.cat((last, a), 1)@blend.T).minimum(limit)
        standing = (v < .3) & (self.target < .3)
        self.main = torch.where(standing, profile.clamp_max(0.), profile)
        self.last = last
        self.request = self.main[:, 9:10]

    def lead_speed(self, lead, gap, speed, acceleration, aside, headway, t):
        """Speed that follows every lead, as a function of the distance covered at the plan's times."""
        v, speed = self.speed, speed.relu()
        # The lead's own motion, braking on at its present rate.
        braking = (-acceleration-.3).relu()
        moving = (speed/braking.clamp_min(.1)).masked_fill(braking == 0, torch.inf)[..., None].minimum(t)
        then = speed[..., None]-braking[..., None]*moving
        travel = .5*(speed[..., None]+then)*moving
        # A gap that is only short is reopened at a comfortable deceleration.
        # Closing speed or a braking lead takes more.
        room = gap-CFG.lead_gap_m-.5*v+speed.square()/(2*braking.clamp_min(.1))
        needed = (v.square()/(2*room.clamp_min(.5))).masked_fill(braking == 0, 0.)
        needed = 1.2*needed.maximum(self.closing_brake(gap, v-speed))
        floor = v[..., None]-needed.clamp(COMFORT_BRAKE, -CFG.accel_min)[..., None]*t
        # A vehicle already beside the truck's path only limits the closing speed.
        follow = (headway*speed.new_ones(len(v), 1)*~aside)[..., None]
        room = gap[..., None]+travel-CFG.lead_gap_m-follow*then

        def bound(s):
            surplus = room-s[:, None]
            close = (then.square()+2*LEAD_DECEL*surplus.relu()).sqrt()-then
            close = torch.where(aside[..., None], close, close.minimum(.5*surplus))
            match = (then+torch.where(surplus >= 0, close, (.1*surplus).clamp_min(-1.))).relu().maximum(floor)
            return match.masked_fill(~lead[..., None], torch.inf).amin(1)
        return bound

    @staticmethod
    def closing_brake(gap, speed_diff):
        """Constant braking that matches the lead's speed at the standstill gap."""
        dv = speed_diff.relu()
        return dv.square()/(2*(gap-CFG.lead_gap_m-.7*dv).clamp_min(.5))

    def sides(self, side):
        return torch.where(self.hold[..., None] != 0, self.hold[..., None], side)

    def allows_lane(self, side):
        """Lateral offsets are positive left, while the lever is positive right."""
        passing = self.passing & (self.line > self.distance+6*self.speed)
        gains = torch.where(side > 0, self.gains[:, :1, None], self.gains[:, 1:, None]) & (side*self.bound[..., None] <= 0)
        allowed = torch.where(self.change[..., None] != 0, side*self.change[..., None] < 0,
                              (passing[..., None] & gains) | (side*self.dodge[..., None] > 0))
        return torch.where(self.hold[..., None] != 0, side*self.hold[..., None] > 0,
                           allowed & ~self.settling[..., None])

    def passing_poses(self, o, passing, time, xy, angle):
        """Follow a confirmed adjacent lane for the one-second side contact test."""
        ref, attrs = o["corridor"], o["agent_attr"]
        s, offset, lane, cosine, lateral = self.agent_motion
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

    def requests(self, o, limits, residual):
        """Reserve braking room as the truck advances, also on accelerating anchors."""
        v, ref = self.speed, o["corridor"]
        # The first second of every driving candidate follows the plan, or
        # ramps to its own limit.
        ramp = self.last-4*torch.arange(10, device=v.device)*CFG.dt
        self.first = self.main[:, None, :10].minimum(limits[..., None].maximum(ramp[:, None]))
        commands = [self.first[..., -1]]
        new = (v+self.first.mean(-1)).relu()
        s, speed = (v+new)/2, new
        # The scorer expects the remaining seconds on the stricter road bound.
        end = o["corridor_meta"][:, :1]-scorer.EGO_FRONT_M
        for i in range(1, 8):
            ahead = s+speed
            cap = interpolate(ref[..., 15], station(ref, ahead))
            preview = 2.+CFG.accel_lag_s
            line = self.line-ahead-CFG.stop_margin_m-preview*speed
            road = end-ahead-(1.3+CFG.accel_lag_s)*speed
            stop = (2*CFG.stop_decel*line.minimum(road).relu()).sqrt()
            base = torch.where(limits < 0, limits.minimum(self.follow), limits)
            acc = base.minimum(cap.minimum(stop)-speed).clamp(CFG.accel_min, CFG.accel_max)
            commands.append(acc)
            new = (speed+acc).relu()
            s = s+(speed+new)/2
            speed = new
        commands = torch.stack(commands, -1)
        gap = (self.line-CFG.accel_lag_s*v-CFG.stop_margin_m).clamp_min(.1)
        brake = torch.minimum(-v.square()/(2*gap), -v/4).clamp_min(CFG.accel_min)
        return torch.cat((commands, brake[..., None].expand(-1, 1, 8)), 1)

    def start(self, request):
        """Put the planned first second into the driving candidates' 10 Hz requests."""
        k = self.first.size(1)
        return torch.cat((torch.cat((self.first, request[:, :k, 10:]), -1), request[:, k:]), 1)

    def prefer(self, o, scores, paths, u, f, clearance_cost):
        """A relative cost on the existing scores. No zeroed candidate can be revived."""
        ref = o["corridor"]
        width = ref[:, 30, 5:6].clamp_min(1.)
        s, offset = project(ref, paths[..., 9:50:10, :2])
        excursion = (offset.abs().amax(-1)/width).clamp_max(1.)
        # Compare with the last actual plan in the new frame. A fresh pass
        # needs room to finish before the next stop. Never latch the lever.
        prev = project(ref, o["prev_plan"][:, 5:9, :2])[1]
        prev = (prev*o["prev_valid"][:, 5:9]).mean(-1, keepdim=True)
        continuing = (prev*offset[..., -1] > .3*width.square()) & (o["prev_valid"][:, 7:8] > 0)
        room = self.line > self.distance+6*self.speed
        dodging = self.dodge*offset[..., -1] > 0
        lane = torch.where(continuing & (self.passing | dodging), -4.,
                           torch.where((self.passing & room) | dodging, -1.5, 7.))
        error = (u[..., 9, 1]-self.request).abs().clamp_max(3.)
        # Do not start a discretionary pass onto a branch that leaves the
        # route. While executing, the reference has switched to the target
        # lane. Settle there before asking for another adjacent lane.
        at = take(ref, station(ref, s).round().long())
        on_route = torch.where(offset > 0, at[..., 11], at[..., 12])
        leaves = ((at[..., 10] > 0) & (on_route == 0) & (offset.abs() > at[..., 5]*.5)).float().mean(-1)
        forward = 3*f[..., 9]-5*error
        travel = forward-lane*excursion-16*leaves
        settle = forward-10*(offset[..., 2:].abs()/width[..., None]).mean(-1).clamp_max(2.)
        # Continuous risk costs, including uncertainty at the observed end.
        traffic = 6*f[..., 0]+2*(1-f[..., 16])+f[..., 4].clamp_max(4)/4
        hazard = 3*(f[..., 6]+f[..., 7]+f[..., 15])+traffic
        # At walking pace the path alone decides how far the rig leaves its
        # lane in a tight bend. A slower candidate only gets there later.
        overrun = 25*(f[..., 5]-.03).relu()+40*clearance_cost
        ahead = s[..., -1].relu()*(scores > 0)
        passes = ahead >= .5*ahead.amax(1, keepdim=True)
        unavoidable = overrun.masked_fill(~passes, 1e3).amin(1, keepdim=True)
        overrun = torch.where((self.speed < WALKING) & (self.request > 0), overrun.maximum(unavoidable), overrun)
        # The same preference as for leaving the route, proportional to
        # gap shortfall and how far the candidate crosses the divider.
        outward = torch.stack((offset[..., 2:].amax(-1), -offset[..., 2:].amin(-1)), -1)
        entering = (2*outward/width[..., None]-.5).clamp(0., 1.)
        hazard = hazard+16*(entering*self.gap_cost[:, None]).amax(-1)
        # Multi-lane exits are reached one lane at a time. A branch visible
        # farther ahead can be absent alongside the truck at a fork.
        delta = o["corridor_meta"][:, 5:6]
        adjacent = torch.where(delta < 0, ref[:, 30, 8:9], ref[:, 30, 9:10])
        progress = (1-(offset[..., 2]-adjacent).abs()/width).clamp(0., 1.)
        entry = torch.where(adjacent == 0, -5*excursion, 2*progress)-5*error
        # Farther out the truck still drives its own lane while it waits for a gap.
        late = (1-(offset[..., 4]-adjacent).abs()/width).clamp(0., 1.)
        far = torch.where((late > .5) & (adjacent != 0), forward+2*late-16*leaves, travel)
        entry = torch.where(self.near, entry, far)
        preferred = torch.where(self.settling, settle, torch.where(self.required, entry, travel))
        # Reversing an in-progress pass moves the truck back towards the
        # lead. Give the existing continuity cost its full weight here.
        continuity = torch.where(self.crossing & self.passing & (prev.abs() > width/2), 1., .1)
        utility = preferred-hazard-overrun-continuity*f[..., 14]
        return scores*(utility-utility.amax(1, keepdim=True)).clamp_min(-12).exp()
