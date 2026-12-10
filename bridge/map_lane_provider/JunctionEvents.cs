using System.Globalization;
using System.Numerics;
using System.Text.Json;
using TruckLib;
using TruckLib.Models.Ppd;
using TruckLib.ScsMap;

// Junction and conflict events of the lane file (contract C3, docs/39_junction_conflicts.md).
// The walker builds one JunctionEvent per prefab it crosses by navigation curves, with every s as an
// arc length offset from the prefab's first path point; RollingLane.Fill adds the path's s there.
//
// junction: the prefab's span on the path, the heading change, the path curves' first non-zero
//   PriorityModifier, the spans of path curves with a left or right Blinker, the start of a path
//   curve with the cross_line rule.
// conflict: one per intersection record group of kind 0 (cross), 2 (merge) or 4 (cross_same_flow) with a
//   record on a path curve (README "교차로 우선권 자료"). Others: the group's other curves except our own
//   flow. Our flow is the curves reached (NextLines, small-vehicle curves too) only from our entry lane:
//   the entry node's entry curves starting within 1 m of the path's entry curve (path starting inside
//   the prefab: the entry curves that reach the start curve). A curve also reached from another entry
//   curve carries other traffic and stays. Per other curve its approach: the flow's centre line from the
//   conflict point back as far as a vehicle at its lane's speed limit drives in PredictionHorizonS (Reach):
//   back along the curve, then the predecessor curve that is reached from another entry (when one is), of
//   those the ones with the highest PriorityModifier (a roundabout's ring over its entries), and joins it most
//   straight, to the entry curve, then the lane of the item before whose end lies nearest
//   the entry curve's start (within 1 m), and on through roads and prefabs (a roundabout's ring prefabs
//   too: their exit curve nearest, predecessors most straight) until that length. Points about 3 m
//   apart, towards the conflict point; the last is the other curve's record point.
sealed class JunctionEvent
{
    public ulong Prefab;
    public double S, SEnd, TurnDeg;
    public int Priority;
    public readonly List<(double S, double SEnd, string Side)> Blinkers = new();
    public double? StopLineS;
    public readonly List<ConflictEvent> Conflicts = new();
    public List<int> Curves = new();   // the path's curves (self-check)
    // A stop or give way sign on the path's lane before the junction (LaneWalker.Controls, README "제한속도와 정지 표지판").
    public bool StopSign, GiveWaySign;
    public JunctionEvent Placed(double s0)
    {
        S += s0;SEnd += s0;
        if (StopLineS is double l) StopLineS = l + s0;
        for (int i = 0; i < Blinkers.Count; ++i) Blinkers[i] = (Blinkers[i].S + s0, Blinkers[i].SEnd + s0, Blinkers[i].Side);
        foreach (var c in Conflicts) c.S += s0;
        return this;
    }
    static double R(double v, int digits = 2) => Math.Round(v, digits);
    public object Json()
    {
        object basic = new {type = "junction", s = R(S), s_end = R(SEnd), prefab = Prefab.ToString("x"), turn_deg = R(TurnDeg, 1), priority = Priority,
            blinkers = Blinkers.Select(b => new {s = R(b.S), s_end = R(b.SEnd), side = b.Side}), stop_line_s = StopLineS is double l ? R(l) : (double?)null};
        if (!StopSign && !GiveWaySign) return basic;
        // The optional flags after the contract's fields (only when true).
        var o = JsonSerializer.SerializeToElement(basic).EnumerateObject().ToDictionary(p => p.Name, p => (object?)p.Value);
        if (StopSign) o["stop_sign"] = true;
        if (GiveWaySign) o["give_way_sign"] = true;
        return o;
    }
}

sealed class ConflictEvent
{
    public double S, Radius;
    public string Kind = "";
    public int OwnPriority, OwnCurve;
    public Vector2 Point;   // our curve's record point (ROS plane; self-check)
    public readonly List<OtherFlow> Others = new();
    public object Json(ulong prefab) => new {type = "conflict", s = Math.Round(S, 2), prefab = prefab.ToString("x"), kind = Kind, radius_m = Math.Round(Radius, 2), own_priority = OwnPriority,
        others = Others.Select(o => new {priority = o.Priority, curve = o.Curve, signal = o.Signal is {} k ? new {prefab = k.Prefab.ToString("x"), semaphore = k.Semaphore} : null,
            approach = o.Approach.Select(p => new[] {Math.Round(p.X, 2), Math.Round(p.Y, 2)}), approach_m = Math.Round(o.ApproachM, 2), in_prefab_m = Math.Round(o.InPrefabM, 2)})};
}

// Stop: why the approach ended before ReachM, the length it was to have (self-check tally).
sealed record OtherFlow(int Curve, int Priority, (ulong Prefab, uint Semaphore)? Signal, List<Vector2> Approach, double ApproachM, double InPrefabM, string Stop, double ReachM);

static class JunctionEvents
{
    public const double ApproachLength = 80, ApproachSpacing = 3, LaneMatch = 1;
    public const double PredictionHorizonS = 8;   // the planner's prediction horizon (tests/python/test_provider_horizon.py)
    const string Full = "full length";

    static IMapObject? Other(INode node, ulong from) =>
        node.ForwardItem?.Uid == from ? node.BackwardItem : node.BackwardItem?.Uid == from ? node.ForwardItem : null;
    static double Signed(Vector2 a, Vector2 b) => Math.Atan2(a.X * b.Y - a.Y * b.X, a.X * b.X + a.Y * b.Y) * 180 / Math.PI;
    // Curve parameter of a record position: metres of the descriptor's Length, taken as that share of
    // the curve's sampled arc (the Hermite arc is often longer than Length; read as plain metres the
    // records of one group lay up to 1.3 m apart, as a share they meet).
    static float ParamAt(NavCurve c, float metres)
    {
        if (metres <= 0 || c.Length <= 0) return 0;
        if (metres >= c.Length) return 1;
        const int n = 200;
        var arc = new float[n + 1];var last = Lane.Curve(c, 0);
        for (int i = 1; i <= n; ++i) {var p = Lane.Curve(c, (float)i / n);arc[i] = arc[i - 1] + Vector3.Distance(last, p);last = p;}
        float target = metres / c.Length * arc[n];
        int k = Array.FindIndex(arc, a => a >= target);
        if (k <= 0) return 0;
        float step = arc[k] - arc[k - 1];
        return (k - 1 + (step > 0 ? (target - arc[k - 1]) / step : 0)) / n;
    }

    // Share of the curve's sampled arc up to parameter t.
    static float Share(NavCurve c, float t)
    {
        const int n = 200;
        float total = 0, upTo = 0;var last = Lane.Curve(c, 0);
        for (int i = 1; i <= n; ++i) {var p = Lane.Curve(c, (float)i / n);float step = Vector3.Distance(last, p);total += step;if ((float)i / n <= t) upTo += step;last = p;}
        return total > 0 ? upTo / total : 0;
    }
    // Where curves a and b cross within 4 m of their record parameters ta, tb: the segment intersection
    // (0.1 m samples) nearest the two records, or null when they do not cross there.
    static (float, float)? Crossing(PrefabView view, int a, float ta, int b, float tb)
    {
        List<(Vector2 p, float t)> Sample(int c, float t0)
        {
            var nc = view.D.NavCurves[c];
            float w = 4 / Math.Max(nc.Length, .1f), lo = Math.Max(0, t0 - w), hi = Math.Min(1, t0 + w);
            int n = Math.Max(2, (int)Math.Ceiling((hi - lo) * Math.Max(nc.Length, .1f) / .1f));
            return Enumerable.Range(0, n + 1).Select(i => {float t = lo + (hi - lo) * i / n;return (Lane.Flat(view.Point(c, t)), t);}).ToList();
        }
        var sa = Sample(a, ta);var sb = Sample(b, tb);
        var ra = Lane.Flat(view.Point(a, ta));var rb = Lane.Flat(view.Point(b, tb));
        (float, float)? best = null;double bestCost = double.PositiveInfinity;
        for (int i = 0; i + 1 < sa.Count; ++i)
        {
            var p = sa[i].p;var r = sa[i + 1].p - p;
            for (int k = 0; k + 1 < sb.Count; ++k)
            {
                var q = sb[k].p;var e = sb[k + 1].p - q;
                float den = r.X * e.Y - r.Y * e.X;
                if (Math.Abs(den) < 1e-9f) continue;
                float u = ((q.X - p.X) * e.Y - (q.Y - p.Y) * e.X) / den, v = ((q.X - p.X) * r.Y - (q.Y - p.Y) * r.X) / den;
                if (u < 0 || u > 1 || v < 0 || v > 1) continue;
                var x = p + u * r;
                double cost = Vector2.Distance(x, ra) + Vector2.Distance(x, rb);
                if (cost < bestCost) {bestCost = cost;best = (sa[i].t + u * (sa[i + 1].t - sa[i].t), sb[k].t + v * (sb[k + 1].t - sb[k].t));}
            }
        }
        return best;
    }
    // view, kIn (entry node in descriptor order, -1: the path starts inside on start at fromT), the
    // chosen curves, the sink (SCS) with this prefab's points from index from, and the sink index of each
    // curve's first point.
    public static JunctionEvent Build(World world, PrefabView view, int kIn, int start, float fromT, List<int> curves, List<Vector3> sink, int from, int[] curveFirst)
    {
        var d = view.D;
        int n = d.NavCurves.Count;
        bool In(int c) => c >= 0 && c < n;
        // Arc length along this prefab's path points from sink[from].
        var arc = new double[sink.Count - from];
        for (int i = 1; i < arc.Length; ++i) arc[i] = arc[i - 1] + Vector2.Distance(Lane.Flat(sink[from + i - 1]), Lane.Flat(sink[from + i]));
        int CurveLast(int i) => i + 1 < curves.Count ? curveFirst[i + 1] : sink.Count - 1;
        double ArcAt(int sinkIndex) => arc[sinkIndex - from];
        // A point's projection onto the path points of curve i (its segments), as an offset from sink[from].
        double Project(Vector2 p, int i)
        {
            int a = curveFirst[i], b = Math.Max(CurveLast(i), a + 1);
            b = Math.Min(b, sink.Count - 1);a = Math.Min(a, b - 1);
            (double along, double distance) best = (ArcAt(Math.Max(a, from)), double.PositiveInfinity);
            for (int k = Math.Max(a, from); k < b; ++k)
            {
                var p0 = Lane.Flat(sink[k]);var ab = Lane.Flat(sink[k + 1]) - p0;
                float l2 = ab.LengthSquared();
                float t = l2 > 0 ? Math.Clamp(Vector2.Dot(p - p0, ab) / l2, 0, 1) : 0;
                double distance = Vector2.Distance(p, p0 + t * ab);
                if (distance < best.distance) best = (ArcAt(k) + t * (ArcAt(k + 1) - ArcAt(k)), distance);
            }
            return best.along;
        }
        var j = new JunctionEvent {Prefab = view.Prefab.Uid, S = 0, SEnd = arc[^1], Curves = curves};
        j.TurnDeg = Signed(view.Direction(curves[0], fromT), view.Direction(curves[^1], 1));
        j.Priority = curves.Select(c => (int)(byte)d.NavCurves[c].PriorityModifier).FirstOrDefault(v => v != 0);
        for (int i = 0; i < curves.Count; ++i)
        {
            var curve = d.NavCurves[curves[i]];
            string? side = curve.Blinker switch {TruckLib.Models.Ppd.BlinkerType.LeftBlinker => "left", TruckLib.Models.Ppd.BlinkerType.RightBlinker => "right", _ => null};
            double a = ArcAt(Math.Max(curveFirst[i], from)), b = ArcAt(CurveLast(i));
            if (side is not null)
            {
                if (j.Blinkers.Count > 0 && j.Blinkers[^1].Side == side && Math.Abs(j.Blinkers[^1].SEnd - a) < 1e-6) j.Blinkers[^1] = (j.Blinkers[^1].S, b, side);
                else j.Blinkers.Add((a, b, side));
            }
            if (j.StopLineS is null && curve.TrafficRule.ToString() == "cross_line") j.StopLineS = a;
        }
        // Flows: every entry curve (all nodes, small-vehicle curves too) and the curves it reaches.
        var entries = new List<(int node, int curve)>();
        for (int k = 0; k < d.Nodes.Count; ++k) foreach (var c in d.Nodes[k].InputLines.Where(In).Distinct()) entries.Add((k, c));
        var reach = new Dictionary<int, HashSet<int>>();
        foreach (var (_, e) in entries)
        {
            if (reach.ContainsKey(e)) continue;
            var seen = new HashSet<int>();var stack = new Stack<int>([e]);
            while (stack.Count > 0) {int x = stack.Pop();if (!seen.Add(x)) continue;foreach (var y in d.NavCurves[x].NextLines.Where(In)) stack.Push(y);}
            reach[e] = seen;
        }
        HashSet<int> ours;
        if (kIn >= 0)
        {
            var p0 = Lane.Flat(view.Point(start, 0));
            ours = entries.Where(e => e.node == kIn && Vector2.Distance(Lane.Flat(view.Point(e.curve, 0)), p0) <= 1).Select(e => e.curve).ToHashSet();
            ours.Add(start);
        }
        else ours = entries.Where(e => reach[e.curve].Contains(start)).Select(e => e.curve).ToHashSet();
        bool OtherFlow(int c) => entries.Any(e => !ours.Contains(e.curve) && reach[e.curve].Contains(c));
        // Intersection record groups (flags bits 4-7: group size on the first record; bits 16-18: kind).
        for (int i = 0; i < d.Intersections.Count; )
        {
            uint bits = d.Intersections[i].Flags.Bits;int size = (int)((bits >> 4) & 15);
            if (size == 0) {++i;continue;}
            var group = d.Intersections.Skip(i).Take(size).ToList();
            i += size;
            string? kind = ((bits >> 16) & 7) switch {0 => "cross", 2 => "merge", 4 => "cross_same_flow", _ => null};
            if (kind is null) continue;
            int own = group.FindIndex(g => curves.Contains((int)g.CurveId));
            if (own < 0) continue;
            int ownCurve = (int)group[own].CurveId, at = curves.IndexOf(ownCurve);
            // Where each record lies: a merge record's position can run past its curve's end, on into the
            // curves after it (P1-11: ger_r2_no_offset_x_r1_cross_tmpl, curves 20 and 38 meet curves 4 and 37
            // 7.5 m along curve 31). Ours goes on along the path; another flow's along its next curves, up to
            // where it joins the path (that is where it meets us).
            var (ownChain, t) = Locate(view, ownCurve, group[own].Position, curves.Skip(at + 1).ToList(), null);
            at += ownChain.Count - 1;
            (List<int> Chain, float T)[] located = group.Select(g => In((int)g.CurveId) ? Locate(view, (int)g.CurveId, g.Position, null, curves) : (new List<int> {(int)g.CurveId}, 0f)).ToArray();
            // A crossing: the two curves' actual intersection near the records (the records alone are up to 0.8 m apart).
            int partner = Enumerable.Range(0, group.Count).FirstOrDefault(g => g != own && In((int)group[g].CurveId), -1);
            if (kind != "merge" && partner >= 0 && Crossing(view, curves[at], t, located[partner].Chain[^1], located[partner].T) is var (ta, tb)) {t = ta;located[partner].T = tb;}
            if (at == 0 && t < fromT - 1e-4f) continue;   // behind the path start
            var conflict = new ConflictEvent {Kind = kind, Radius = group[own].Radius, OwnCurve = ownCurve, OwnPriority = (byte)d.NavCurves[ownCurve].PriorityModifier, Point = Lane.Flat(view.Point(curves[at], t))};
            conflict.S = Project(conflict.Point, at);
            for (int g = 0; g < group.Count; ++g)
            {
                int c = (int)group[g].CurveId;
                if (g == own || !In(c) || curves.Contains(c) || !OtherFlow(c)) continue;
                conflict.Others.Add(Approach(world, view, located[g].Chain, located[g].T, x => OtherFlow(x)));
            }
            if (conflict.Others.Count > 0) j.Conflicts.Add(conflict);
        }
        return j;
    }

    // A record's point: its curve and parameter, and when the position runs more than RecordPast past the
    // curve's end (the record of a merge zone lies on the curves after it), the curves on to the one it lies
    // on. Ours (path: the path's curves after this one) follows the path, to its last curve's end. Another
    // flow follows its next curve (the straightest when several) until the curve it would take next is a
    // path curve: it meets the path there, at that curve's start (the end of the chain).
    const float RecordPast = .3f;
    static (List<int> Chain, float T) Locate(PrefabView view, int curve, float position, List<int>? path, List<int>? pathCurves)
    {
        var d = view.D;int n = d.NavCurves.Count;
        var chain = new List<int> {curve};
        var nc = d.NavCurves[curve];
        if (position <= nc.Length + RecordPast) return (chain, ParamAt(nc, position));
        float rest = position - nc.Length;
        for (int i = 0; ; ++i)
        {
            int cur = chain[^1];
            int next;
            if (path is not null)
            {
                if (i >= path.Count) return (chain, 1);
                next = path[i];
            }
            else
            {
                var nexts = d.NavCurves[cur].NextLines.Where(x => x >= 0 && x < n && !chain.Contains(x)).Distinct().ToList();
                if (nexts.Count == 0 || pathCurves is not null && nexts.Any(pathCurves.Contains)) return (chain, 1);
                var dir = view.Direction(cur, 1);
                next = nexts.MinBy(x => Lane.Turn(dir, view.Direction(x, 0)));
            }
            chain.Add(next);
            var c = d.NavCurves[next];
            if (rest <= c.Length) return (chain, ParamAt(c, rest));
            rest -= c.Length;
        }
    }

    // The other flow from its record point back (README of this class): chain is the record's curve and
    // the curves after it up to the one the point lies on (Locate), param the point's parameter on that
    // last one; prefer: predecessor filter in the first prefab (curves of another flow).
    static OtherFlow Approach(World world, PrefabView view, List<int> chain, float param, Func<int, bool> prefer)
    {
        int c = chain[0];
        var d = view.D;
        int tail = chain[^1];
        double reachM = Reach(world, view, tail, param);
        var dense = new List<Vector2>();double length = 0;bool full = false;
        bool Add(Vector3 v)
        {
            var p = Lane.Flat(v);
            if (dense.Count == 0) {dense.Add(p);return true;}
            double step = Vector2.Distance(p, dense[^1]);
            if (length + step >= reachM)
            {
                dense.Add(dense[^1] + (p - dense[^1]) * (float)((reachM - length) / Math.Max(step, 1e-9)));
                length = reachM;full = true;return false;
            }
            if (step > 1e-4) {dense.Add(p);length += step;}
            return true;
        }
        // Back along the curves of one prefab from curve c at parameter t to its entry curve (most
        // straight predecessor, preferred ones first; along `forced` while in it: the record's chain).
        // Returns the entry node or -1.
        int Back(PrefabView v, int curve, float t, float firstMetres, Func<int, bool>? preferred, ref double inPrefab, List<int>? forced = null)
        {
            int n = v.D.NavCurves.Count;
            var chain = new HashSet<int>();
            for (bool first = true; ; first = false)
            {
                chain.Add(curve);
                var nc = v.D.NavCurves[curve];
                inPrefab += first ? Math.Min(firstMetres, nc.Length) : nc.Length;
                int steps = Math.Max(1, (int)Math.Ceiling(nc.Length * t));
                for (int k = first ? 0 : 1; k <= steps && !full; ++k) Add(v.Point(curve, t * (1 - (float)k / steps)));
                int along = forced?.IndexOf(curve) ?? -1;
                if (along > 0) {curve = forced![along - 1];t = 1;continue;}
                int node = Enumerable.Range(0, v.D.Nodes.Count).FirstOrDefault(k => v.D.Nodes[k].InputLines.Contains(curve), -1);
                if (node >= 0) return node;
                var preds = v.D.NavCurves[curve].PreviousLines.Where(p => p >= 0 && p < n && !chain.Contains(p)).Distinct().ToList();
                if (preferred is not null && preds.Any(preferred)) preds = preds.Where(preferred).ToList();
                if (preds.Count == 0) return -1;
                // Where flows merge, the one with the right of way (a roundabout's ring over its entries).
                int top = preds.Max(p => (int)(byte)v.D.NavCurves[p].PriorityModifier);
                preds = preds.Where(p => (byte)v.D.NavCurves[p].PriorityModifier == top).ToList();
                var dir = v.Direction(curve, 0);
                curve = preds.MinBy(p => Lane.Turn(v.Direction(p, 1), dir));t = 1;
            }
        }
        double inPrefabM = 0;
        int entry = Back(view, tail, param, Share(d.NavCurves[tail], param) * d.NavCurves[tail].Length, prefer, ref inPrefabM, chain);
        string stop = full ? Full : entry < 0 ? "no predecessor" : "";
        // On beyond the prefab: roads (the lane ending nearest) and prefabs (exit curve ending nearest).
        if (entry >= 0 && !full)
        {
            INode node = view.Prefab.Nodes[view.MapIndex(entry)];
            ulong fromUid = view.Prefab.Uid;
            for (int guard = 0; !full && stop.Length == 0; ++guard)
            {
                if (guard > 32) {stop = "too many items";break;}
                var item = Other(node, fromUid);
                var anchor = dense[^1];
                if (item is Road road)
                {
                    bool inc = road.ForwardNode.Uid == node.Uid;
                    if (!inc && road.Node.Uid != node.Uid) {stop = "node";break;}
                    LaneGeometry g;
                    try {g = world.Geometry(road);} catch (InvalidOperationException) {stop = "no lanes";break;}
                    var lanes = g.Lanes(inc);
                    float end = inc ? 1 : 0;
                    var best = lanes.Select(l => (l, distance: Vector2.Distance(Lane.Flat(Lane.Point(road, end, g.Centers[l])), anchor))).DefaultIfEmpty((l: -1, distance: float.PositiveInfinity)).MinBy(x => x.distance);
                    if (best.distance > LaneMatch) {stop = $"no road lane within {LaneMatch} m";break;}
                    int steps = Math.Max(1, (int)Math.Ceiling(road.Length));
                    for (int k = 0; k <= steps && !full; ++k) Add(Lane.Point(road, inc ? 1 - (float)k / steps : (float)k / steps, g.Centers[best.l]));
                    node = inc ? road.Node : road.ForwardNode;fromUid = road.Uid;
                }
                else if (item is Prefab prefab)
                {
                    var v = PrefabView.Of(world, prefab);
                    int index = prefab.Nodes.FindIndex(x => x.Uid == node.Uid);
                    if (v is null || index < 0) {stop = "prefab without curves";break;}
                    int k = v.Ppd(index);
                    var outs = v.D.Nodes[k].OutputLines.Where(x => x >= 0 && x < v.D.NavCurves.Count).Distinct().ToList();
                    if (outs.Count == 0) {stop = "prefab without exit curves";break;}
                    int last = outs.MinBy(x => Vector2.Distance(Lane.Flat(v.Point(x, 1)), anchor));
                    if (Vector2.Distance(Lane.Flat(v.Point(last, 1)), anchor) > LaneMatch) {stop = $"no exit curve within {LaneMatch} m";break;}
                    double ignored = 0;
                    int e = Back(v, last, 1, float.MaxValue, null, ref ignored);
                    if (e < 0) {stop = full ? "" : "no predecessor";break;}
                    node = prefab.Nodes[v.MapIndex(e)];fromUid = prefab.Uid;
                }
                else {stop = item is null ? "road end" : item is MapItem ? "other item" : "not loaded";break;}
            }
            if (full) stop = Full;
        }
        // Every 3 m along the line from the conflict point back (interpolated), and the farthest point; towards the conflict.
        var kept = new List<Vector2> {dense[0]};double walked = 0, next = ApproachSpacing;
        for (int i = 1; i < dense.Count; ++i)
        {
            double step = Vector2.Distance(dense[i - 1], dense[i]);
            while (step > 0 && walked + step >= next)
            {
                kept.Add(dense[i - 1] + (dense[i] - dense[i - 1]) * (float)((next - walked) / step));
                next += ApproachSpacing;
            }
            walked += step;
        }
        if (walked - (next - ApproachSpacing) > .3) kept.Add(dense[^1]);
        kept.Reverse();
        double approachM = 0;
        for (int i = 1; i < kept.Count; ++i) approachM += Vector2.Distance(kept[i - 1], kept[i]);
        var signal = Signal(world, view, c, prefer);
        return new OtherFlow(c, (byte)d.NavCurves[c].PriorityModifier, signal, kept, approachM, inPrefabM, stop, reachM);
    }

    // How far back the other flow's line goes: where a vehicle at the speed limit of its lane at the record point (a
    // car's limit, else the truck's) is PredictionHorizonS from it; ApproachLength where no limit is known.
    static double Reach(World world, PrefabView view, int curve, float param)
    {
        var (state, _, _, _) = SpeedHistory.Before(world, new StartPoint(null, view.Prefab, param, curve, true, 0, 0));
        var (truck, car, _, _) = state.Value(world.SpeedRules);
        double kmh = car is > 0 ? car.Value : truck is > 0 ? truck.Value : 0;
        return kmh > 0 ? kmh / 3.6 * PredictionHorizonS : ApproachLength;
    }

    // The traffic light key of the other flow: the first curve from c back to its entry (the chain
    // the approach takes) whose semaphore resolves to a traffic light type.
    static (ulong, uint)? Signal(World world, PrefabView view, int c, Func<int, bool> prefer)
    {
        var d = view.D;int n = d.NavCurves.Count;
        var chain = new HashSet<int>();
        for (int curve = c; ; )
        {
            chain.Add(curve);
            int id = d.NavCurves[curve].SemaphoreId;
            if (id >= 0 && d.Semaphores.FirstOrDefault(s => s.SemaphoreId == (uint)id) is {} semaphore && World.IsTrafficLight(world.Resolve(semaphore))) return (view.Prefab.Uid, semaphore.SemaphoreId);
            if (d.Nodes.Any(k => k.InputLines.Contains(curve))) return null;
            var preds = d.NavCurves[curve].PreviousLines.Where(p => p >= 0 && p < n && !chain.Contains(p)).Distinct().ToList();
            if (preds.Any(prefer)) preds = preds.Where(prefer).ToList();
            if (preds.Count == 0) return null;
            var dir = view.Direction(curve, 0);
            curve = preds.MinBy(p => Lane.Turn(view.Direction(p, 1), dir));
        }
    }

    // --junction-selftest: one-shot lanes (--distance-m, default 3000) from the saved snapshots
    // (bridge/recordings/gt-path/offline/snap-*.json and v2/cases4/snap-*.json under the working
    // directory, or --snapshot-dir <dir>) and the map starts below; checks every junction and conflict.
    // --out <dir> also writes each run's lane file there.
    public static bool Handles(Dictionary<string, string> options) => options.ContainsKey("--junction-selftest");
    public static readonly (string Name, string From)[] Starts =
    [
        ("city", "-29944.2,-35825.3,181.6"),               // French city, signal junctions (docs/39)
        ("give_way_t_right", "-6948.5,-43693.3,79.8"),     // 2f99e818098718a1 minor approach (node 0), right turn
        ("give_way_t_left", "-6948.3,-43690.6,95"),        // the same, on the left turn curve 10
        ("roundabout_fr", "-7181.53,-44998.55,52.2"),      // 2f99e818294720b9 entry at node 0, 3 m before curve 1
        ("roundabout_un", "1288.1,31399.1,-154.2"),        // 53191d572ca70067 entry at node 0
        ("accel_lane", "-11777.6,994.1,-5.93"),            // 4e20e1641acf1cc0 acceleration lane
        ("stop_line_at", "9630.93,-15884.71,13.9"),        // 42bf29dc354f7461 (at_r1_turn_x_r1_t): path curves with cross_line
    ];
    public static int SelfTest(Dictionary<string, string> options, string game)
    {
        double distance = options.TryGetValue("--distance-m", out var dt) ? double.Parse(dt, CultureInfo.InvariantCulture) : 3000;
        string root = options.GetValueOrDefault("--snapshot-dir") ?? Path.Combine(Environment.CurrentDirectory, "bridge", "recordings", "gt-path", "offline");
        var files = new List<string>();
        if (Directory.Exists(root))
        {
            files.AddRange(Directory.GetFiles(root, "snap-*.json").Order(StringComparer.Ordinal));
            var cases = Path.Combine(root, "v2", "cases4");
            if (Directory.Exists(cases)) files.AddRange(Directory.GetFiles(cases, "snap-*.json").Order(StringComparer.Ordinal));
        }
        string? dump = options.GetValueOrDefault("--out");   // optional folder: the lane files of the runs
        if (dump is not null) Directory.CreateDirectory(dump);
        using var world = new World(game);
        var failures = new List<string>();
        var stops = new Dictionary<string, int>();var shortOnes = new List<string>();
        int lanes = 0, junctions = 0, conflicts = 0, beyond = 0, others = 0, blinkers = 0, stopLines = 0, signals = 0, trims = 0, joinsEarlier = 0;
        int sceneFiles = 0, sceneLines = 0, sceneJunctionLines = 0, scenePrefabs = 0, sceneEventCurves = 0;
        double worstCross = 0, worstMerge = 0, worstJump = 0, minCrossAngle = 180, maxMergeAngle = 0;
        var kinds = new Dictionary<string, int>();
        var runs = new List<object>();
        var startsList = files.Select(f => (name: Path.GetFileNameWithoutExtension(f), file: (string?)f, from: (string?)null))
            .Concat(Starts.Select(s => (name: "from-" + s.Name, file: (string?)null, from: (string?)s.From))).ToList();
        foreach (var (name, file, from) in startsList)
        {
            (Vector3 position, Vector3 forward) start;
            try
            {
                if (file is not null)
                {
                    using var doc = JsonDocument.Parse(File.ReadAllText(file));
                    var state = doc.RootElement;
                    if (state.TryGetProperty("snapshot", out var nested)) state = nested;
                    var placement = state.GetProperty("sdk").GetProperty("truck.world.placement").GetProperty("value");
                    var xyz = placement.GetProperty("position_m");
                    double heading = placement.GetProperty("euler_rotations")[0].GetDouble() * Math.Tau;
                    start = (new Vector3(xyz[0].GetSingle(), xyz[1].GetSingle(), xyz[2].GetSingle()), new Vector3(-(float)Math.Sin(heading), 0, -(float)Math.Cos(heading)));
                }
                else
                {
                    var v = from!.Split(',').Select(t => double.Parse(t, CultureInfo.InvariantCulture)).ToArray();
                    double h = v[2] * Math.PI / 180;
                    var at = new Vector3((float)v[0], 0, -(float)v[1]);
                    at.Y = world.GroundHeight(at) ?? throw new InvalidOperationException("No road near the start");
                    start = (at, new Vector3((float)Math.Cos(h), 0, -(float)Math.Sin(h)));
                }
            }
            catch (Exception ex) {runs.Add(new {name, error = "start: " + ex.Message});continue;}
            RollingLane lane;
            try {lane = RollingLane.Start(world, start.position, start.forward, 1);lane.Fill(distance);}
            catch (InvalidOperationException ex) {runs.Add(new {name, error = ex.Message});continue;}
            ++lanes;
            if (dump is not null) lane.Write(Path.Combine(dump, name + ".json"), 1);
            int before = failures.Count, lc = 0;
            void Fail(string what) => failures.Add($"{name}: {what}");
            foreach (var j in lane.Junctions)
            {
                ++junctions;
                if (j.SEnd < j.S - 1e-6) Fail($"junction {j.Prefab:x} s_end {j.SEnd:F2} before s {j.S:F2}");
                if (!world.Map.MapItems.TryGetValue(j.Prefab, out var item) || item is not Prefab prefab || PrefabView.Of(world, prefab) is not {} view) {Fail($"junction {j.Prefab:x} not in the loaded map");continue;}
                var d = view.D;
                if (j.Priority != j.Curves.Select(c => (int)(byte)d.NavCurves[c].PriorityModifier).FirstOrDefault(v => v != 0)) Fail($"junction {j.Prefab:x} priority");
                foreach (var b in j.Blinkers)
                {
                    ++blinkers;
                    if (b.S < j.S - .01 || b.SEnd > j.SEnd + .01 || b.SEnd < b.S) Fail($"junction {j.Prefab:x} blinker {b.S:F2}-{b.SEnd:F2} outside {j.S:F2}-{j.SEnd:F2}");
                }
                if (j.StopLineS is double l) {++stopLines;if (l < j.S - .01 || l > j.SEnd + .01) Fail($"junction {j.Prefab:x} stop line {l:F2} outside");}
                foreach (var c in j.Conflicts)
                {
                    if (c.S > lane.EndS + .01) {++beyond;continue;}   // not written until the path reaches it
                    ++conflicts;++lc;kinds[c.Kind] = kinds.GetValueOrDefault(c.Kind) + 1;
                    string at = $"conflict {j.Prefab:x} s {c.S:F2} {c.Kind} curve {c.OwnCurve}";
                    if (c.S < j.S - .01 || c.S > j.SEnd + .01) Fail($"{at}: outside its junction {j.S:F2}-{j.SEnd:F2}");
                    if (!j.Curves.Contains(c.OwnCurve) || c.OwnPriority != (byte)d.NavCurves[c.OwnCurve].PriorityModifier) Fail($"{at}: own_priority {c.OwnPriority} is not the path curve's");
                    var (px, py) = lane.At(c.S);var path = new Vector2((float)px, (float)py);
                    var (hx, hy) = lane.Direction(c.S);var pathDir = new Vector2((float)hx, (float)hy);
                    if (Vector2.Distance(path, c.Point) > .5) Fail($"{at}: path point at s {Vector2.Distance(path, c.Point):F2} m from the curve's record point");
                    if (c.Others.Count == 0) Fail($"{at}: no others");
                    foreach (var o in c.Others)
                    {
                        ++others;if (o.Signal is not null) ++signals;
                        stops[o.Stop.Length == 0 ? "(none)" : o.Stop] = stops.GetValueOrDefault(o.Stop.Length == 0 ? "(none)" : o.Stop) + 1;
                        if (o.Stop != Full) shortOnes.Add($"{name} {j.Prefab:x} {c.Kind} s {c.S:F1} curve {o.Curve}: {o.ApproachM:F1} m, {o.Stop} at ({o.Approach[0].X:F1}, {o.Approach[0].Y:F1})");
                        var a = o.Approach;
                        if (a.Count < 2) {Fail($"{at}: approach of curve {o.Curve} has {a.Count} points");continue;}
                        double end = Vector2.Distance(a[^1], path);
                        double limit = c.Kind == "merge" ? 1 : .5;
                        // A flow that joins the path before the group's point (a merge zone with records past their
                        // curves, P1-11) ends where it joins: on the path inside the junction, not at s.
                        var meet = lane.Project(a[^1].X, a[^1].Y);var dirAt = pathDir;
                        if (end > limit && meet.distance <= limit && meet.s >= j.S - .01 && meet.s <= j.SEnd + .01)
                        {
                            ++joinsEarlier;end = meet.distance;
                            var (mx, my) = lane.Direction(meet.s);dirAt = new Vector2((float)mx, (float)my);
                        }
                        if (c.Kind == "merge") worstMerge = Math.Max(worstMerge, end); else worstCross = Math.Max(worstCross, end);
                        if (end > limit) Fail($"{at}: approach of curve {o.Curve} ends {end:F2} m from the path point at s");
                        double jump = Enumerable.Range(1, a.Count - 1).Max(i => Vector2.Distance(a[i - 1], a[i]));
                        worstJump = Math.Max(worstJump, jump);
                        if (jump > 4) Fail($"{at}: approach of curve {o.Curve} jumps {jump:F2} m");
                        if (o.ApproachM > o.ReachM + .01 || Math.Abs(o.ApproachM - Enumerable.Range(1, a.Count - 1).Sum(i => Vector2.Distance(a[i - 1], a[i]))) > .05) Fail($"{at}: approach_m {o.ApproachM:F2}");
                        if (o.InPrefabM <= 0) Fail($"{at}: in_prefab_m {o.InPrefabM:F2}");
                        // Direction at the end: the other curve's own tangent at its record point.
                        int last = a.Count - 1, k = last - 1;
                        while (k > 0 && Vector2.Distance(a[k], a[last]) < 1) --k;
                        var dir = Vector2.Normalize(a[last] - a[k]);
                        double angle = Lane.Turn(dir, dirAt);
                        if (c.Kind == "merge")
                        {
                            maxMergeAngle = Math.Max(maxMergeAngle, angle);
                            if (angle > 45) Fail($"{at}: merging curve {o.Curve} meets the path at {angle:F1} deg");
                        }
                        else
                        {
                            minCrossAngle = Math.Min(minCrossAngle, Math.Min(angle, 180 - angle));
                            if (angle < 5 || angle > 175) Fail($"{at}: crossing curve {o.Curve} runs at {angle:F1} deg to the path");
                        }
                    }
                }
            }
            // The scene file around the start (43-2p): its junction lines name their prefab and curve.
            try
            {
                var (lines, junctionLines, prefabs, expected) = SceneCheck(world, start.position, lane, dump is null ? null : Path.Combine(dump, name + ".scene.json"), Fail);
                ++sceneFiles;sceneLines += lines;sceneJunctionLines += junctionLines;scenePrefabs += prefabs;sceneEventCurves += expected;
            }
            catch (Exception ex) when (ex is IOException or JsonException or InvalidOperationException or KeyNotFoundException) {Fail($"scene: {ex.Message}");}
            // Follow trimming: a junction the path is inside stays with its conflicts until its end is behind.
            if (lane.Junctions.FirstOrDefault(j => j.Conflicts.Count > 0 && j.SEnd - j.S > 2 && j.S > lane.StartS + 1) is {} inside)
            {
                ++trims;
                int count = inside.Conflicts.Count;
                lane.Trim((inside.S + inside.SEnd) / 2);
                if (!lane.Junctions.Contains(inside) || inside.Conflicts.Count != count) Fail($"trim inside junction {inside.Prefab:x} dropped it");
                lane.Trim(inside.SEnd + 1);
                if (lane.StartS > inside.SEnd && lane.Junctions.Contains(inside)) Fail($"trim past junction {inside.Prefab:x} kept it");
            }
            runs.Add(new {name, length_m = Math.Round(lane.EndS, 1), end_reason = lane.EndReason, junctions = lane.Junctions.Count, conflicts = lc, failures = failures.Count - before});
        }
        Console.WriteLine(JsonSerializer.Serialize(new
        {
            ok = failures.Count == 0, lanes, junctions, conflicts, conflicts_past_the_end = beyond, kinds, others, others_joining_before_s = joinsEarlier, signals, blinker_spans = blinkers, stop_lines = stopLines, trim_checks = trims,
            worst_cross_end_m = Math.Round(worstCross, 3), worst_merge_end_m = Math.Round(worstMerge, 3), worst_jump_m = Math.Round(worstJump, 2),
            min_cross_angle_deg = Math.Round(minCrossAngle, 1), max_merge_angle_deg = Math.Round(maxMergeAngle, 1), approach_stops = stops, short_approaches = shortOnes,
            failures = failures.Take(40), runs,
            scene = new {files = sceneFiles, lines = sceneLines, junction_lines = sceneJunctionLines, prefabs = scenePrefabs, event_curves_found = sceneEventCurves},
        }, new JsonSerializerOptions {WriteIndented = true}));
        return failures.Count == 0 ? 0 : 1;
    }

    // The scene file (Scene, follow mode) written once at the start (keep: where, else a temp file removed
    // after). Every junction line names a prefab of the loaded map and one of its truck curves, and its points
    // are that curve's samples (Scene.Step apart) from s0 on, as written; other lines name neither. Every truck
    // curve of the path's junction events lying wholly within the radius is a junction line under the event's
    // own prefab string (contract C3) and curve. Returns the lines, junction lines, prefabs and event curves found.
    const double SceneRadius = 180;
    static (int Lines, int Junction, int Prefabs, int EventCurves) SceneCheck(World world, Vector3 at, RollingLane lane, string? keep, Action<string> fail)
    {
        string file = keep ?? Path.Combine(Path.GetTempPath(), $"junction-selftest-{Environment.ProcessId}.scene.json");
        try
        {
            new Scene(file, SceneRadius).Update(world, at);
            using var doc = JsonDocument.Parse(File.ReadAllText(file));
            int lines = 0, junction = 0, found = 0;
            var named = new HashSet<(string Prefab, int Curve)>();
            foreach (var line in doc.RootElement.GetProperty("lines").EnumerateArray())
            {
                ++lines;
                string kind = line.GetProperty("kind").GetString() ?? "";
                bool hasPrefab = line.TryGetProperty("prefab", out var p), hasCurve = line.TryGetProperty("curve", out var cv);
                if (kind != "junction") {if (hasPrefab || hasCurve) fail($"scene {kind} line names a prefab or curve");continue;}
                ++junction;
                if (!hasPrefab || p.ValueKind != JsonValueKind.String || !hasCurve || cv.ValueKind != JsonValueKind.Number || !cv.TryGetInt32(out int c)) {fail("scene junction line without prefab and curve");continue;}
                string text = p.GetString()!;
                string where = $"scene junction {text} curve {c}";
                if (!ulong.TryParse(text, NumberStyles.HexNumber, CultureInfo.InvariantCulture, out var uid) || uid.ToString("x") != text) {fail($"{where}: prefab is not a lower-case hex uid");continue;}
                if (!world.Map.MapItems.TryGetValue(uid, out var item) || item is not Prefab prefab || PrefabView.Of(world, prefab, curves: false) is not {} view) {fail($"{where}: no such prefab in the loaded map");continue;}
                if (!view.Valid(c)) {fail($"{where}: not a truck curve of {view.D.NavCurves.Count}");continue;}
                named.Add((text, c));
                // That curve's samples and arc lengths as Scene writes them, rounded to the file's 0.01.
                int n = Math.Max(1, (int)Math.Ceiling(view.D.NavCurves[c].Length / Scene.Step));
                var samples = Enumerable.Range(0, n + 1).Select(i => view.Point(c, (float)i / n)).ToArray();
                var s = new float[samples.Length];
                for (int i = 1; i < samples.Length; ++i) s[i] = s[i - 1] + Vector2.Distance(Lane.Flat(samples[i - 1]), Lane.Flat(samples[i]));
                double s0 = line.GetProperty("s0").GetDouble();
                var pts = line.GetProperty("points").EnumerateArray().Select(q => (X: q[0].GetDouble(), Y: q[1].GetDouble(), Z: q[2].GetDouble())).ToList();
                int k = Array.FindIndex(s, v => Math.Abs(Math.Round(v, 2) - s0) <= .011);
                bool same = k >= 0 && k + pts.Count <= samples.Length && pts.Select((q, m) => (q, w: samples[k + m]))
                    .All(x => Math.Abs(x.q.X - Math.Round(x.w.X, 2)) <= .011 && Math.Abs(x.q.Y - Math.Round(-x.w.Z, 2)) <= .011 && Math.Abs(x.q.Z - Math.Round(x.w.Y, 2)) <= .011);
                if (!same) fail($"{where}: points from s0 {s0:F2} are not that curve's samples");
            }
            var here = Lane.Flat(at);
            foreach (var j in lane.Junctions)
            {
                if (!world.Map.MapItems.TryGetValue(j.Prefab, out var item) || item is not Prefab prefab || PrefabView.Of(world, prefab, curves: false) is not {} view) continue;
                foreach (int c in j.Curves.Where(view.Valid).Distinct())
                {
                    int n = Math.Max(1, (int)Math.Ceiling(view.D.NavCurves[c].Length / Scene.Step));
                    if (Enumerable.Range(0, n + 1).Any(i => Vector2.Distance(Lane.Flat(view.Point(c, (float)i / n)), here) > SceneRadius - 1)) continue;
                    if (named.Contains((j.Prefab.ToString("x"), c))) ++found;
                    else fail($"scene: junction event {j.Prefab:x} curve {c} lies within {SceneRadius} m but has no junction line");
                }
            }
            return (lines, junction, named.Select(x => x.Prefab).Distinct().Count(), found);
        }
        finally {if (keep is null && File.Exists(file)) File.Delete(file);}
    }
}
