"""First-second speed and passing preferences shared by the coupled road planners."""
import torch

from .v3 import CFG, interpolate, project, scorer, station, take


# Three seconds of signal, a four-second move and time to meet a second gap
# when the first one closes, for every lane still to be crossed.
EXIT_LANE_S = 45.
EXIT_NEAR_M, EXIT_FAR_M = 260., 1500.
FOLLOW_BRAKE_MAX = 3.
HISTORY_STEP_S = .5
# Beyond this deceleration the neighbour drops in behind the rig instead.
MERGE_YIELD_MAX, MERGE_YIELD_MIN = 2., .25
MERGE_MOVE_S = 7.


def required_side(o):
    """Lever direction of the lane change the route needs now, zero for none.

    The posted limit keeps the distance stable while the truck queues or brakes.
    """
    delta, due = o["corridor_meta"][:, 5:6], o["corridor_meta"][:, 6:7]
    pace = o["ego_hist"][:, -1, 3:4].float()
    pace = pace.maximum(o["cruise"][:, 2:3] if "cruise" in o else o["corridor"][:, 30, 15:16])
    reach = (EXIT_LANE_S*delta.abs()*pace).clamp(EXIT_NEAR_M, EXIT_FAR_M)
    return torch.where((due >= 0) & (due < reach), delta.sign(), 0.)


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
        side = required_side(o)
        self.required = side != 0
        self.near = planned & (due < EXIT_NEAR_M)
        if "cruise" in o:
            here, ahead, _, headway = o["cruise"].split(1, -1)
        else:
            # Archived observations lack operator settings.
            here = ref[:, 30, 15:16]
            ahead = interpolate(ref[..., 15], station(ref, v))
            headway = 1.3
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
        # Leave a full lateral move before entering the exit horizon.
        # No operator speed offset when positioning for a required exit.
        approach = planned & (due <= EXIT_NEAR_M+4*v)
        strict = interpolate(ref[..., 15], station(ref, v))
        self.target = torch.minimum(ahead, here+.2)
        self.target = torch.where(approach, self.target.minimum(strict), self.target)

        # At a late-opening fork only the length shared with the new
        # lane is available for moving across. Reserve four seconds per
        # lane and two seconds to settle, with braking up to the opening.
        offset = torch.where(delta < 0, ref[..., 8], ref[..., 9]).abs()
        usable = ((offset >= ref[..., 5]*.5) & (offset <= ref[..., 5]*1.6)
                  & (ref[..., 4] >= 0) & (ref[..., 14] > 0))
        begins = ref[..., 4].masked_fill(~usable, torch.inf).amin(-1, keepdim=True)
        pace = ((due-begins).relu()/(4*delta.abs()+2)).clamp_min(5.)
        envelope = (pace.square()+2*CFG.stop_decel*(begins-v).relu()).sqrt()
        self.target = torch.where(approach, self.target.minimum(envelope), self.target)

        # A merge may start outside the lane. Test projected motion in the
        # local tangent frame rather than a rectangle along the ego heading.
        actors = o["agents"][:, :, -1]
        s, offset = project(ref, actors[..., :2])
        lane = take(ref, station(ref, s).round().long())
        cosine = (actors[..., 2:4]*lane[..., 2:4]).sum(-1)
        lateral = (actors[..., 3]*lane[..., 2]-actors[..., 2]*lane[..., 3])*actors[..., 4]
        self.agent_motion = s, offset, lane, cosine, lateral
        gap = s-o["agent_attr"][..., 0]*.5-scorer.EGO_FRONT_M
        # Anticipate the front and rear distances in lane_gap.hpp before
        # steering across. Use the measured rig, including the trailer.
        rig = o["rig_bodies"]
        rear = rig[..., 0] - (rig[..., 2:4].abs()*rig[..., 4:6]).sum(-1)
        rear = rear.masked_fill(rig[..., 9] == 0, torch.inf).amin(-1, keepdim=True)
        behind = rear-s-o["agent_attr"][..., 0]*.5
        speed_diff = v-actors[..., 4]*cosine
        front_need = CFG.lead_gap_m+.5*v+3*speed_diff.relu()
        rear_need = CFG.lead_gap_m+3*(-speed_diff).relu()
        cost = (1-torch.maximum(gap/front_need, behind/rear_need)).clamp(0., 1.)
        other_lane = lane[..., 8:10]
        occupied = (offset[..., None]-other_lane).abs() <= (lane[..., 5:6]+o["agent_attr"][..., 1:2])*.5
        occupied &= (other_lane.abs() >= lane[..., 5:6]*.5) & (cosine[..., None] > 0) & (actors[..., 6:7] > 0)
        self.gap_cost = (cost[..., None]*occupied).amax(1)

        # From the adjacent lane, every centreline candidate returns to the
        # reference. Without a signal, hold the present lane until its gap opens.
        inside = ((offset.abs() <= (lane[..., 5]+o["agent_attr"][..., 1])*.5)
                  & (cosine > 0) & (actors[..., 6] > 0))
        closed = (cost*inside).amax(1, keepdim=True) > 0
        away = position.abs() > ref[:, 30, 5:6]*.5
        self.hold = torch.where(away & closed & (lever*position <= 0), position.sign(), 0.)

        # Where the neighbour's lane runs into the reference, the rig must have
        # passed it entirely before that point. Otherwise it is the lead now,
        # unless even the strongest following brake cannot drop in behind it.
        beside = ref[..., 8:10]
        joins = (beside != 0) & (beside.abs() < .75*ref[..., 5:6]) & (ref[..., 14:15] > 0)
        after = joins[:, None] & (ref[:, None, :, 4:5] > s[..., None, None])
        join = ref[:, None, :, 4:5].masked_fill(~after, torch.inf).amin(2)
        clear = (s+o["agent_attr"][..., 0]*.5-rear)/speed_diff.clamp_min(.01)
        conflict = occupied & (join-scorer.EGO_FRONT_M < (v*clear)[..., None])
        # The lane the truck is still in can end too. Leave it a lateral move earlier.
        end = self.lane_end(ref, position)
        own = torch.where(end > scorer.EGO_FRONT_M,
                          (end-scorer.EGO_FRONT_M-4*v).maximum(v/2), torch.inf)[:, None].expand(-1, s.size(1), -1)
        closing_in = (inside & away)[..., None] & (own < (v*clear)[..., None])
        self.merge_room(o, torch.cat((conflict, closing_in), -1), torch.cat((join-scorer.EGO_FRONT_M, own), -1),
                        gap, behind, actors[..., 4]*cosine)
        merging = conflict.any(-1)
        merging &= self.closing_brake(gap, speed_diff) <= FOLLOW_BRAKE_MAX

        closing = (offset+2*lateral).abs() < lane[..., 5]*.5
        lead = ((actors[..., 6] > 0) & (cosine > .7) & (gap > 0)
                & ((offset.abs() < lane[..., 5]*.52) | closing | merging
                   | ((self.hold != 0) & ((offset-position).abs() < lane[..., 5]*.52))))
        distance, j = gap.masked_fill(~lead, torch.inf).min(1, keepdim=True)
        vl = (actors[..., 4]*cosine).gather(1, j)
        dv = (v-vl).relu()
        # Matching the lead's speed does not restore a short gap. Close a
        # surplus over two seconds, or open the gap gently in a rolling queue.
        surplus = distance-CFG.lead_gap_m-headway*vl
        matched = vl+torch.where(surplus >= 0, .5*surplus, (.1*surplus).clamp_min(-1.))
        # During a signalled pass the reference can still be the old lane.
        # Once the other vehicle has cleared the tractor's projected width,
        # keep the closing-speed brake below but do not brake a second time
        # to follow a vehicle on the other side of the divider.
        other_width = (actors[..., 3].abs()*o["agent_attr"][..., 0]
                       + actors[..., 2].abs()*o["agent_attr"][..., 1])
        aside = (lever*position < 0) & (actors[..., 1].gather(1, j)*lever >
                                        .5*(scorer.EGO_WIDTH_M+other_width.gather(1, j)))
        self.target = torch.where(aside & (surplus > 0), self.target, self.target.minimum(matched.relu()))
        needed = self.closing_brake(distance, dv)
        self.follow = -needed.clamp_max(FOLLOW_BRAKE_MAX)
        self.distance = distance
        self.passing = ((distance < (15+4*v).clamp_max(100.))
                        & (actors[..., 4].gather(1, j)+2. < ref[:, 30, 15:16]))
        request = (self.target-v-.3*state[:, 4:5]).clamp(CFG.accel_min, CFG.accel_max)
        self.request = torch.where((needed > .25) & (distance < 70), request.minimum(self.follow), request)

        self.change = torch.where(self.crossing, lever, side)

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
        brake = brake.masked_fill(brake > MERGE_YIELD_MAX, 0.).amax(1)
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
        self.target = torch.where(needed > 0, self.target.minimum((v+limit).relu()), self.target)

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
        allowed = torch.where(self.change[..., None] != 0, side*self.change[..., None] < 0,
                              passing[..., None] | (side*self.dodge[..., None] > 0))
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
        ref = o["corridor"]
        end = o["corridor_meta"][:, :1]-scorer.EGO_FRONT_M
        base = torch.where(limits < 0, limits.minimum(self.follow), limits)
        request = base[..., None]+.12*residual[:, :-1, :, 1].tanh()
        v = self.speed
        speed, s = v, torch.zeros_like(v)
        commands = []
        for i in range(8):
            ahead = s+speed
            cap = self.target if i == 0 else interpolate(ref[..., 15], station(ref, ahead))
            # The first knot holds for a second. Subsequent commands ramp
            # between knots and need the extra interval before a stop.
            preview = (1. if i == 0 else 2.)+CFG.accel_lag_s
            line = self.line-ahead-CFG.stop_margin_m-preview*speed
            road = end-ahead-(1.3+CFG.accel_lag_s)*speed
            stop = (2*CFG.stop_decel*line.minimum(road).relu()).sqrt()
            acc = request[..., i].minimum(cap.minimum(stop)-speed).clamp(CFG.accel_min, CFG.accel_max)
            commands.append(acc)
            new = (speed+acc).relu()
            s = s+(speed+new)/2
            speed = new
        gap = (self.line-CFG.accel_lag_s*v-CFG.stop_margin_m).clamp_min(.1)
        brake = torch.minimum(-v.square()/(2*gap), -v/4).clamp_min(CFG.accel_min)
        return torch.cat((torch.stack(commands, -1), brake[..., None].expand(-1, 1, 8)), 1)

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
        error = (u[..., 0, 1]-self.request).abs().clamp_max(3.)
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
        hazard = 25*(f[..., 5]-.03).relu()+3*(f[..., 6]+f[..., 7]+f[..., 15])+traffic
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
        entry = torch.where(adjacent == 0, -5*excursion, 2*progress)
        # Farther out the truck still drives its own lane while it waits for a gap.
        far = torch.where(progress > .5, forward+2*progress-16*leaves, travel)
        entry = torch.where(self.near, entry, far)
        preferred = torch.where(self.settling, settle, torch.where(self.required, entry, travel))
        # Reversing an in-progress pass moves the truck back towards the
        # lead. Give the existing continuity cost its full weight here.
        continuity = torch.where(self.crossing & self.passing & (prev.abs() > width/2), 1., .1)
        utility = preferred-hazard-continuity*f[..., 14]-40*clearance_cost
        return scores*(utility-utility.amax(1, keepdim=True)).clamp_min(-12).exp()
