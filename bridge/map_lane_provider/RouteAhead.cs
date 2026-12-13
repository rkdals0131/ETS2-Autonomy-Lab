using System.Numerics;
using TruckLib.ScsMap;

// --route (P1-6): how far the lanes leaving a route prefab let the walker follow the route through
// the prefabs after it. A lane can leave a prefab into more than one lane (a lane added beside it, a
// split), and the lane a later route prefab needs may exist only from there on: on the second
// drive (2026-12-01) the exit lane was added by one prefab and left at the next one 100 m on, so
// a lane change could not catch it. The look follows a lane ahead by the walker's own rules (a
// road: the lane continuing within 0.5 m, else the same rank within 6 m, a kink up to 15 deg; a
// route prefab: the entry curve the walker takes, then each of its paths to the route's exit; a
// prefab without curves: crossed at the same lateral offset) for Horizon m of lane after the
// prefab it starts from. Its answer (Reach) is the number of prefabs the lane passes before one
// whose route exit its entry curve does not reach (where the walker reports route_lane_mismatch),
// through each later route prefab by the path that gets farthest; Clear when it meets none.
// Every lane follows the same route items, so the counts of two lanes compare the same prefab.
// The look ends without a blocker at the horizon, a prefab off the route or the route's end, a
// lane that ends or turns away, a ferry or an unsupported look. Items of sectors not loaded yet
// end it too and are listed in Missing for the caller to load.
sealed class RouteAhead(World world)
{
    public const double Horizon = 1500;   // m of lane after the prefab's exit (the planner's route range)
    public const int MaxPrefabs = 16;     // prefabs looked through
    public const int Clear = int.MaxValue;
    public readonly List<Vector3> Missing = new();   // SCS positions of unloaded items met (cleared by Reset)
    // The blocking prefab by its count (Reach), and the lane length to it when first met, for the log.
    public readonly Dictionary<int, (ulong Prefab, double Along)> Blockers = new();
    Map? map;
    readonly Dictionary<(ulong prefab, ulong entry, ulong exit), Crossing?> crossings = new();
    readonly Dictionary<(ulong node, ulong from, int rank, long x, long y), int> memo = new();
    // A route prefab entered at a node: its entry curves, their paths to the route's exit, entry curves
    // reaching any exit, the route's exit (descriptor index and map node) and the offsets of the curves leaving there.
    sealed record Crossing(PrefabView View, int[] Inputs, List<(int start, List<int> curves, int exit, float length)> Paths, HashSet<int> Reachable,
        int RouteExit, ulong ExitNode, Dictionary<int, double> Offsets);

    // Before each look: the memo holds for one walker step (the route file can change between
    // steps), the prefab cache for one opened map.
    public void Reset()
    {
        Missing.Clear();Blockers.Clear();memo.Clear();
        if (!ReferenceEquals(map, world.Map)) {crossings.Clear();map = world.Map;}
    }
    // The lane leaving at node (item `from` behind it) from point p (ROS plane) with the walker's
    // rank there and heading, travelled m and prefabs prefabs after the prefab the look started from.
    public int Reach(INode node, ulong from, Vector2 p, int rank, Vector2 heading, double travelled = 0, int prefabs = 0)
    {
        if (travelled > Horizon || prefabs > MaxPrefabs || world.Route is not RouteGuide route) return Clear;
        var key = (node.Uid, from, rank, (long)Math.Round(p.X * 10), (long)Math.Round(p.Y * 10));
        if (memo.TryGetValue(key, out var known)) return known;
        int reach = Clear;
        if (node.ForwardItem?.Uid == from || node.BackwardItem?.Uid == from)
        {
            var next = node.ForwardItem?.Uid == from ? node.BackwardItem : node.ForwardItem;
            if (next is Road road) reach = Road(road, node, p, rank, heading, travelled, prefabs);
            else if (next is Prefab prefab) reach = Prefab(route, prefab, node, p, rank, heading, travelled, prefabs);
            else if (next is not null && next is not MapItem) Missing.Add(node.Position);
        }
        return memo[key] = reach;
    }
    // The node beyond an item, when the map has it.
    INode? Node(INode node)
    {
        if (world.Map.Nodes.TryGetValue(node.Uid, out var n)) return n;
        Missing.Add(node.Position);
        return null;
    }
    // LaneWalker.EnterRoad: the lane starting within 0.5 m, else the same rank within 6 m.
    int Road(Road road, INode node, Vector2 p, int rank, Vector2 heading, double travelled, int prefabs)
    {
        bool increasing = road.Node.Uid == node.Uid;
        if (!increasing && road.ForwardNode.Uid != node.Uid) return Clear;
        LaneGeometry g;
        try {g = world.Geometry(road);} catch (InvalidOperationException) {return Clear;}
        float t = increasing ? 0 : 1, end = 1 - t;
        var lanes = g.Lanes(increasing);
        if (lanes.Length == 0) return Clear;
        var distances = lanes.Select(i => (double)Vector2.Distance(Lane.Flat(Lane.Point(road, t, g.Centers[i])), p)).ToArray();
        int pick = Array.IndexOf(distances, distances.Min());
        if (distances[pick] > Lane.JoinTolerance)
        {
            pick = Math.Clamp(rank, 0, lanes.Length - 1);
            if (distances[pick] > Lane.RankStepLimit) return Clear;
        }
        var tangent = Vector3.Transform(-Vector3.UnitZ, road.InterpolateCurve(t).Rotation);
        if (Lane.Turn(heading, Lane.Flat(increasing ? tangent : -tangent)) > Lane.JoinTurnLimit) return Clear;
        if (Node(increasing ? road.ForwardNode : road.Node) is not INode exit) return Clear;
        var tangent1 = Vector3.Transform(-Vector3.UnitZ, road.InterpolateCurve(end).Rotation);
        return Reach(exit, road.Uid, Lane.Flat(Lane.Point(road, end, g.Centers[lanes[pick]])), pick, Vector2.Normalize(Lane.Flat(increasing ? tangent1 : -tangent1)), travelled + road.Length, prefabs);
    }
    int Prefab(RouteGuide route, Prefab prefab, INode node, Vector2 p, int rank, Vector2 heading, double travelled, int prefabs)
    {
        if (prefab.Ferry is not null || prefab.IsFerryEntrance) return Clear;
        if (PrefabView.Of(world, prefab) is not PrefabView view) return PassThrough(prefab, node, p, rank, heading, travelled, prefabs);
        if (route.Exit(prefab.Uid, node.Uid) is not ulong routeNode) return Clear;   // off the route, or its end
        var c = Cross(view, node.Uid, routeNode);
        if (c is null) return Clear;
        // LaneWalker.CrossPrefab: the nearest entry curve, one that reaches an exit first, within a
        // lane (4.6 m) and 15 deg.
        var ranked = c.Inputs.OrderBy(x => Vector2.Distance(Lane.Flat(view.Point(x, 0)), p)).ToList();
        int start = ranked.Where(c.Reachable.Contains).DefaultIfEmpty(ranked[0]).First();
        if (Vector2.Distance(Lane.Flat(view.Point(start, 0)), p) > Lane.MergeLimit || Lane.Turn(heading, view.Direction(start, 0)) > Lane.JoinTurnLimit) return Clear;
        var onRoute = c.Paths.Where(x => x.start == start).ToList();
        if (onRoute.Count == 0)
        {
            Blockers.TryAdd(prefabs, (prefab.Uid, travelled));
            return prefabs;
        }
        if (!world.Map.Nodes.TryGetValue(c.ExitNode, out var exit)) {Missing.Add(prefab.Nodes[view.MapIndex(c.RouteExit)].Position);return Clear;}
        int reach = prefabs;
        foreach (var path in onRoute)
        {
            int last = path.curves[^1];
            reach = Math.Max(reach, Reach(exit, prefab.Uid, Lane.Flat(view.Point(last, 1)), Rank(c.Offsets[last], c.Offsets.Values), view.Direction(last, 1), travelled + path.length, prefabs + 1));
            if (reach == Clear) break;
        }
        return reach;
    }
    Crossing? Cross(PrefabView view, ulong entry, ulong routeNode)
    {
        var key = (view.Prefab.Uid, entry, routeNode);
        if (crossings.TryGetValue(key, out var known)) return known;
        Crossing? c = null;
        int at = view.Prefab.Nodes.FindIndex(x => x.Uid == entry), to = view.Prefab.Nodes.FindIndex(x => x.Uid == routeNode);
        if (at >= 0 && to >= 0)
        {
            int kIn = view.Ppd(at), routeExit = view.Ppd(to);
            var inputs = view.D.Nodes[kIn].InputLines.Where(view.Valid).Distinct().ToArray();
            var paths = LaneGraph.Paths(view, inputs, kIn, LaneGraph.ExitOf(view));
            // The walker's fallback (P1-7): an entry curve no ordinary path takes to the route's exit
            // goes back to the entry node, or along small-vehicle-only curves.
            foreach (int start in inputs)
                if (!paths.Any(x => x.start == start && x.exit == routeExit)) paths.AddRange(LaneGraph.RouteFallback(view, start, kIn, routeExit));
            if (paths.Count > 0)
            {
                var reachable = paths.Select(x => x.start).ToHashSet();
                var routePaths = paths.Where(x => x.exit == routeExit).ToList();
                routePaths = LaneGraph.DirectRoutePaths(world, view, kIn, routeExit, routePaths);
                c = new(view, inputs, routePaths, reachable, routeExit, routeNode, ExitOffsets(view, routePaths, routeExit));
            }
        }
        return crossings[key] = c;
    }
    // LaneWalker.CrossPrefab's exit ranks: the left offsets of the curves leaving exit k across the
    // direction of the first path (walker order) to it; none when no path reaches it. A small-vehicle
    // curve counts where a path (the walker's fallback) ends on it.
    public static Dictionary<int, double> ExitOffsets(PrefabView view, List<(int start, List<int> curves, int exit, float length)> paths, int k)
    {
        if (paths.FindIndex(x => x.exit == k) is int first and >= 0)
        {
            var dir = view.Direction(paths[first].curves[^1], 1);
            var o = Lane.Flat(view.ToWorld(view.D.Nodes[k].Position));
            var ends = paths.Where(x => x.exit == k).Select(x => x.curves[^1]).ToHashSet();
            return view.D.Nodes[k].OutputLines.Where(c => view.Valid(c) || ends.Contains(c)).Distinct().ToDictionary(c => c, c => Left(Lane.Flat(view.Point(c, 1)), o, dir));
        }
        return new();
    }
    static double Left(Vector2 p, Vector2 o, Vector2 dir) => Vector2.Dot(p - o, new Vector2(-dir.Y, dir.X));
    // Rank from the left; lanes closer than 1 m count once (LaneWalker.CrossPrefab).
    public static int Rank(double value, IEnumerable<double> all)
    {
        int count = 0;double last = double.NegativeInfinity;
        foreach (var v in all.Where(v => v > value + 1).Order()) {if (v > last + 1) ++count;last = v;}
        return count;
    }
    // LaneWalker.PassThrough: a prefab without curves is crossed at the same lateral offset to its
    // straightest other node (60 deg, 200 m); the rank stays.
    int PassThrough(Prefab prefab, INode node, Vector2 p, int rank, Vector2 heading, double travelled, int prefabs)
    {
        var f0 = new Vector3(heading.X, 0, -heading.Y);
        var frontier = new Vector3(p.X, node.Position.Y, -p.Y);
        float lateral = Vector3.Dot(frontier - node.Position, new Vector3(-f0.Z, 0, f0.X));
        Vector3 Out(INode x) {var f = Vector3.Transform(-Vector3.UnitZ, x.Rotation);f = Vector3.Normalize(new Vector3(f.X, 0, f.Z));return Vector3.Dot(f, x.Position - node.Position) < 0 ? -f : f;}
        var exit = prefab.Nodes.Where(x => x.Uid != node.Uid && (x.ForwardItem is not null || x.BackwardItem is not null)).MinBy(x => Lane.Turn(heading, Lane.Flat(Out(x))));
        if (exit is null) return Clear;
        var f1 = Out(exit);
        var end = exit.Position + new Vector3(-f1.Z, 0, f1.X) * lateral;
        float length = Vector2.Distance(p, Lane.Flat(end));
        if (length < .01f || length > 200 || Lane.Turn(heading, Lane.Flat(f1)) > 60) return Clear;
        if (Node(exit) is not INode n) return Clear;
        return Reach(n, prefab.Uid, Lane.Flat(end), rank, Vector2.Normalize(Lane.Flat(f1)), travelled + length, prefabs + 1);
    }
}
