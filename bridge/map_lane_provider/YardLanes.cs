using TruckLib.ScsMap;

// The lanes at a yard entrance (contract C8, docs/42; S39): entrances[].lanes_in and lanes_out of the yard file. The
// lanes are C1 lanes (docs/37): an area lane graph (LaneGraph.BuildArea: the lanes of every road and prefab around the
// entrance, the same ids, widths, centre points and links as --export-lane-graph) and its links.
// Where a lane touches an entrance (README "입구의 차로"), tried in this order:
// - node: it ends (lanes_in) or starts (lanes_out) at a node of the yard prefab, on the drawn road or the drawn prefab
//   with truck curves joined there. The walker ends there too (site_entry, or route_end when the route ends at the
//   yard; P1-14).
// - way: the yard's node joins a way without lanes (a road look without AI lanes, a road or prefab the game draws no
//   road for, a prefab without curves that is not a site). Through it, up to 1000 m and 64 items, to the nodes where a
//   drawn road or prefab with lanes joins it; the lanes ending or starting there. The walker ends where such a way
//   begins when it leads only into sites (site_entry). way_m: the way's length from the yard's node.
//   When the way is a line the game does not draw but that has lanes all along, and the walker coming from a drawn
//   item onto it follows it (the line also leads back to drawn items: Sites.Into null, P1-14 rule 3), the walker
//   reaches the yard's node on it: then node, on the line's lanes at the yard's node (drawn false).
// - dead_end: an entrance without a node of its own (a UI map exit point): the nodes of drawn items with lanes within
//   15 m of it that join nothing or only the yard (an old depot's dock entrance, a junction arm left open); the lanes
//   ending or starting there.
// - passes: else, or when the nodes above give no lanes, the lanes of drawn items passing within 15 m of the
//   entrance's point, cut at their nearest point: lanes_in up to it, lanes_out from it.
// An exit point also takes the touches of the joined nodes of the yard prefab within 15 m of it.
// drawn: every lane of the element is on an item the game draws.
// The points: 2 m apart along the lane and the lanes linked to it, 40 m (less at a dead end); lanes_in end at the
// touching point, lanes_out start there. One element per branch: a lane with several next lanes (prev lanes for
// lanes_in) gives one element per way on. A C1 link from a lane into a prefab names only the entry curve the walker
// takes; the other entry curves starting within 1 m of it are branches too (a left and a right turn from one lane).
static partial class YardExport
{
    public const double LaneSpanM = 40, LaneStepM = 2;
    const double PassM = 15, WayMaxM = 1000, NodeNearM = 15, AreaM = 70, SiblingM = 1;
    const int WayItems = 64, MaxBranches = 8;

    // One lane at an entrance: the C1 lane touching it, its width, the points, the C1 lanes the points run along (in
    // point order), how it touches (node, way, dead_end, passes), its touching point's distance to the entrance (x, y),
    // the length of the way without lanes (way only) and whether every lane of it is on a drawn item.
    public record EntranceLane(string Lane, double Width, List<XY> Pts, List<string> Ids, string Touch, double Gap, double? Way, bool Drawn);
    // Ground: points of the lanes at the entrance, with their height.
    public record EntranceLanes(List<EntranceLane> In, List<EntranceLane> Out, int BranchesCut, List<YardSolid.Point> Ground);

    // ---- rules on plain data (the self test runs them on synthetic lanes) ----

    public sealed class ChainLane(string id, double width, List<XY> points)
    {
        public readonly string Id = id;
        public readonly double Width = width;
        public readonly List<XY> Points = points;
        public readonly List<ChainLane> Next = new(), Prev = new();
        double[]? arc;
        public double[] Arc => arc ??= YardExport.Arc(Points);
        public double Length => Arc[^1];
        public static void Link(ChainLane a, ChainLane b) {if (!a.Next.Contains(b)) a.Next.Add(b);if (!b.Prev.Contains(a)) b.Prev.Add(a);}
    }
    public static double[] Arc(IReadOnlyList<XY> pts)
    {
        var a = new double[pts.Count];
        for (int i = 1; i < pts.Count; ++i) a[i] = a[i - 1] + XY.Distance(pts[i - 1], pts[i]);
        return a;
    }
    // Arc length, distance and foot of the polyline's nearest point to p (the first of equals).
    public static (double S, double Distance, XY Foot) Nearest(IReadOnlyList<XY> pts, double[] arc, XY p)
    {
        (double, double, XY) best = (0, XY.Distance(pts[0], p), pts[0]);
        for (int i = 0; i + 1 < pts.Count; ++i)
        {
            XY a = pts[i], d = pts[i + 1] - a;
            double dd = d.X * d.X + d.Y * d.Y;
            double t = dd == 0 ? 0 : Math.Clamp(((p.X - a.X) * d.X + (p.Y - a.Y) * d.Y) / dd, 0, 1);
            var foot = a + d * t;
            double distance = XY.Distance(p, foot);
            if (distance < best.Item2) best = (arc[i] + t * (arc[i + 1] - arc[i]), distance, foot);
        }
        return best;
    }
    static XY At(IReadOnlyList<XY> pts, double[] arc, double s)
    {
        if (s <= 0) return pts[0];
        if (s >= arc[^1]) return pts[^1];
        int i = Array.BinarySearch(arc, s);
        if (i >= 0) return pts[i];
        i = ~i;
        double span = arc[i] - arc[i - 1];
        return span <= 0 ? pts[i] : pts[i - 1] + (pts[i] - pts[i - 1]) * ((s - arc[i - 1]) / span);
    }
    // The part of the polyline from arc s0 to s1 (s0 <= s1), its ends interpolated.
    public static List<XY> Cut(IReadOnlyList<XY> pts, double[] arc, double s0, double s1)
    {
        var cut = new List<XY> {At(pts, arc, s0)};
        for (int i = 0; i < pts.Count; ++i) if (arc[i] > s0 && arc[i] < s1) cut.Add(pts[i]);
        cut.Add(At(pts, arc, s1));
        return cut;
    }
    // Points every step from the first point, up to length or the polyline's end, and the end itself when the
    // polyline is shorter than length and the last step falls before it.
    public static List<XY> Resample(IReadOnlyList<XY> pts, double step, double length)
    {
        var arc = Arc(pts);
        double total = Math.Min(length, arc[^1]);
        var result = new List<XY>();
        int n = (int)Math.Floor(total / step + 1e-9);
        for (int k = 0; k <= n; ++k) result.Add(At(pts, arc, Math.Min(k * step, total)));
        // The end point when it is not on the last step; not within 5 mm of it (the file rounds to 1 mm).
        if (total - n * step > 0.005) result.Add(At(pts, arc, total));
        return result;
    }
    static List<XY> Join(List<XY> a, List<XY> b) => a.Concat(a.Count > 0 && b.Count > 0 && XY.Distance(a[^1], b[0]) < 1e-3 ? b.Skip(1) : b).ToList();

    // The ways on from arc s0 of lane (forward: along Next) or up to arc s0 (backward: along Prev), one per branch,
    // span long or to a dead end (a lane already on the way counts as one). Points 2 m apart (step) in travel order;
    // the ids of the lanes the points run along. maxBranches caps the result; Cut tells how many ways were left out.
    public static (List<(List<XY> Pts, List<string> Ids)> Ways, int Cut) Follow(ChainLane lane, double s0, bool forward, double span, double step, int maxBranches)
    {
        var raw = new List<(List<XY> Pts, List<(string Id, double From)> Lanes)>();
        int cut = 0;
        // pts in walking order (backward: reversed travel order); From: arc of the lane's first walked point.
        void Walk(ChainLane l, List<XY> pts, List<(string Id, double From)> lanes, double have)
        {
            var on = have >= span ? [] : (forward ? l.Next : l.Prev).Where(n => !lanes.Any(x => x.Id == n.Id)).OrderBy(n => n.Id, StringComparer.Ordinal).ToList();
            if (on.Count == 0)
            {
                if (raw.Count < maxBranches) raw.Add((pts, lanes)); else ++cut;
                return;
            }
            foreach (var n in on)
            {
                var more = forward ? n.Points : Enumerable.Reverse(n.Points).ToList();
                var joined = Join(pts, more);
                Walk(n, joined, [..lanes, (n.Id, have + XY.Distance(pts[^1], more[0]))], Arc(joined)[^1]);
            }
        }
        var first = Cut(lane.Points, lane.Arc, forward ? s0 : 0, forward ? lane.Length : s0);
        if (!forward) first.Reverse();
        Walk(lane, first, [(lane.Id, 0)], Arc(first)[^1]);
        var ways = new List<(List<XY> Pts, List<string> Ids)>();
        var seen = new HashSet<string>();
        foreach (var (pts, lanes) in raw)
        {
            var points = Resample(pts, step, span);
            double length = Arc(points)[^1];
            var ids = lanes.Where((x, i) => i == 0 || x.From < length - 1e-6).Select(x => x.Id).ToList();
            if (!forward) {points.Reverse();ids.Reverse();}
            if (seen.Add(string.Join(' ', ids))) ways.Add((points, ids));
        }
        return (ways, cut);
    }

    // ---- the map ----

    static IMapObject? Other(INode node, ulong from) =>
        node.ForwardItem?.Uid == from ? node.BackwardItem : node.BackwardItem?.Uid == from ? node.ForwardItem : null;
    static bool HasLanes(World world, Road road, bool invisible = false)
    {
        if (!invisible && world.Invisible(road)) return false;
        try {var g = world.Geometry(road);return g.Lanes(true).Length + g.Lanes(false).Length > 0;}
        catch (InvalidOperationException) {return false;}
    }
    // A drawn item with lanes at node: a road with lanes, or a prefab with truck curves in or out at that node.
    // invisible: also a road or prefab the game does not draw.
    static bool Bears(World world, IMapObject item, INode node, bool invisible = false)
    {
        if (item is Road r) return HasLanes(world, r, invisible);
        if (item is not Prefab p || !invisible && world.Invisible(p) || PrefabView.Of(world, p) is not PrefabView view) return false;
        int at = p.Nodes.FindIndex(n => n.Uid == node.Uid);
        if (at < 0) return false;
        var k = view.D.Nodes[view.Ppd(at)];
        return k.InputLines.Any(view.Valid) || k.OutputLines.Any(view.Valid);
    }
    // A way without lanes: a road whose look has no AI lanes at all (yard and depot access roads, dirt tracks) or
    // that the game does not draw (not rail or tram tracks); a prefab not drawn or without curves that is not a site
    // or a ferry.
    static bool WayLike(World world, IMapObject item) => item switch
    {
        Road r => r.Node is not null && r.ForwardNode is not null && (world.Invisible(r) || world.LaneLess(r)),
        Prefab p => world.Site(p) is null && p.Ferry is null && !p.IsFerryEntrance && (world.Invisible(p) || PrefabView.Of(world, p) is null),
        _ => false,
    };

    static readonly bool Debug = Environment.GetEnvironmentVariable("YARD_LANES_DEBUG") == "1";
    static string Describe(World world, IMapObject item) => item switch
    {
        Road r => $"road {r.Uid:x} {r.RoadType} {r.Length:F0} m{(world.Invisible(r) ? " invisible" : "")}{(world.LaneLess(r) ? " laneless" : "")}{(HasLanes(world, r) ? " lanes" : "")}",
        Prefab p => $"prefab {p.Uid:x} {p.Model} {world.DescriptorPath(p)}{(world.Invisible(p) ? " invisible" : "")}{(world.Site(p) is {} s ? " site " + s.Kind : "")}{(PrefabView.Of(world, p) is null ? " no curves" : "")}",
        _ => item.GetType().Name,
    };
    // Where the lanes touch: a node and the drawn item with lanes beyond it, and the way's length from the yard.
    record Touch(INode Node, ulong Item, double Way, string Kind);
    // From a node of the yard prefab: the item joined there when it has lanes, else through the way without lanes to
    // the drawn items with lanes that join it (WayMaxM, WayItems). Shortest way first.
    static List<Touch> WayOut(World world, ulong yard, INode start)
    {
        var found = new Dictionary<(ulong, ulong), Touch>();
        bool open = false;
        // Gps: every way item so far is a line the game does not draw that has lanes (the walker can follow it).
        var queue = new Queue<(INode Node, ulong From, double Way, bool Gps)>([(start, yard, 0, true)]);
        var seen = new HashSet<ulong> {yard};
        while (queue.Count > 0)
        {
            var (node, from, way, gps) = queue.Dequeue();
            if (Other(node, from) is not MapItem item || item.Uid == yard) continue;
            if (Bears(world, item, node))
            {
                // The walker coming from this drawn item onto the line follows it when the line also leads back to
                // drawn items (Sites.Into null; P1-14 rule 3), and so reaches the yard's node on it.
                bool follows = way > 0 && gps && world.Map.MapItems.TryGetValue(from, out var line) && Sites.Into(world, node, line) is null;
                open |= follows;
                if (Debug) Console.Error.WriteLine($"  touch: {Describe(world, item)} at node {node.Uid:x} after {way:F1} m{(follows ? ", the walker follows the line from here" : "")}");
                if (!found.TryGetValue((node.Uid, item.Uid), out var t) || way < t.Way) found[(node.Uid, item.Uid)] = new(node, item.Uid, way, way > 0 ? "way" : "node");
                continue;
            }
            if (Debug) Console.Error.WriteLine($"  way: {Describe(world, item)} at node {node.Uid:x} after {way:F1} m{(WayLike(world, item) ? "" : ": stop")}");
            if (!WayLike(world, item) || seen.Count > WayItems || !seen.Add(item.Uid)) continue;
            gps &= world.Invisible(item) && Bears(world, item, node, invisible: true);
            if (item is Road r)
            {
                var far = r.Node.Uid == node.Uid ? r.ForwardNode : r.Node;
                double length = r.Length > 0 ? r.Length : XY.Distance(XY.Of(r.Node.Position), XY.Of(r.ForwardNode.Position));
                if (way + length <= WayMaxM) queue.Enqueue((far, r.Uid, way + length, gps));
            }
            else if (item is Prefab p)
                foreach (var m in p.Nodes)
                {
                    double w = way + XY.Distance(XY.Of(node.Position), XY.Of(m.Position));
                    if (m.Uid != node.Uid && w <= WayMaxM) queue.Enqueue((m, p.Uid, w, gps));
                }
        }
        // The walker follows the line to the yard: the line's lanes at the yard's node touch it.
        if (open && Other(start, yard) is MapItem first && Bears(world, first, start, invisible: true))
        {
            if (Debug) Console.Error.WriteLine($"  touch: the line {Describe(world, first)} at the yard's node {start.Uid:x}");
            return [new(start, first.Uid, 0, "node")];
        }
        return found.Values.OrderBy(t => t.Way).ThenBy(t => t.Node.Uid).ThenBy(t => t.Item).ToList();
    }

    // Nodes of drawn items with lanes within NodeNearM of p that are joined to nothing else (or to the yard): a road
    // or junction arm ending at the yard's edge without a node of the yard (older depots). Nearest first.
    static List<Touch> DeadEnds(World world, ulong yard, XY p)
    {
        var found = new List<(double Distance, Touch Touch)>();
        var items = world.Index.Roads(p.Game).Cast<IMapObject>().Concat(world.Index.Prefabs(p.Game, (float)NodeNearM + 64));
        foreach (var item in items)
        {
            IEnumerable<INode> nodes = item switch {Road r when r.Node is not null && r.ForwardNode is not null => [r.Node, r.ForwardNode], Prefab q => q.Nodes, _ => []};
            foreach (var n in nodes)
            {
                double d = XY.Distance(XY.Of(n.Position), p);
                if (d > NodeNearM || Other(n, item.Uid) is {} beyond && beyond.Uid != yard || !Bears(world, item, n)) continue;
                if (Debug) Console.Error.WriteLine($"  dead end: {Describe(world, item)} at node {n.Uid:x}, {d:F1} m from the exit point");
                if (!found.Any(f => f.Touch.Node.Uid == n.Uid && f.Touch.Item == item.Uid)) found.Add((d, new(n, item.Uid, 0, "dead_end")));
            }
        }
        return found.OrderBy(f => f.Distance).ThenBy(f => f.Touch.Node.Uid).Select(f => f.Touch).ToList();
    }

    // The entrance lanes of a yard, one entry per entrance (in y.Entrances order).
    static List<EntranceLanes> LanesOf(World world, Samples samples, Yard y, double nearbyRadius)
    {
        var result = new List<EntranceLanes>();
        if (y.Roadside) y.Entrances.Clear();
        else if (y.Entrances.Count == 0) return result;
        var prefab = y.Prefab;
        // The touching nodes of each entrance (none: the lanes passing its point).
        var plans = new List<List<Touch>>();
        foreach (var e in y.Entrances)
        {
            if (Debug) Console.Error.WriteLine($"{y.Name}: entrance {e.How} ({e.At.X:F1}, {e.At.Y:F1}) node {e.Node:x} joins {e.Joins:x}");
            var touches = new List<Touch>();
            if (e.Node is ulong uid && prefab.Nodes.FirstOrDefault(n => n.Uid == uid) is INode node) touches = WayOut(world, prefab.Uid, node);
            else
                foreach (var m in prefab.Nodes.Where(m => Other(m, prefab.Uid) is MapItem && XY.Distance(XY.Of(m.Position), e.Point) <= NodeNearM).OrderBy(m => XY.Distance(XY.Of(m.Position), e.Point)))
                    foreach (var t in WayOut(world, prefab.Uid, m)) if (!touches.Any(x => x.Node.Uid == t.Node.Uid && x.Item == t.Item)) touches.Add(t);
            if (touches.Count == 0) touches = DeadEnds(world, prefab.Uid, e.Point);
            plans.Add(touches);
        }
        // The area: roads and prefabs (not the yard's) with a sample or node within AreaM of the touching nodes and of
        // the exit points that take passing lanes.
        var centres = plans.SelectMany((p, i) => p.Select(t => XY.Of(t.Node.Position)).Append(y.Entrances[i].Point)).ToList();
        if (y.Roadside) centres.Add(XY.Of(y.Anchor));
        double radius = y.Roadside ? nearbyRadius : AreaM;
        var areaRoads = new SortedDictionary<ulong, Road>();var areaPrefabs = new SortedDictionary<ulong, Prefab>();
        foreach (var c in centres)
        {
            double reach = radius + 64;
            for (double dx = -reach; dx <= reach + 32; dx += 64)
            for (double dy = -reach; dy <= reach + 32; dy += 64)
                foreach (var r in world.Index.Roads((c + new XY(dx, dy)).Game))
                    if (!areaRoads.ContainsKey(r.Uid) && samples.Road(r) is {} points && points.Any(q => XY.Distance(c, q) <= radius)) areaRoads[r.Uid] = r;
            foreach (var p in world.Index.Prefabs(c.Game, (float)radius + 400))
                if (p.Uid != prefab.Uid && !areaPrefabs.ContainsKey(p.Uid) && (p.Nodes.Any(n => XY.Distance(XY.Of(n.Position), c) <= radius)
                    || samples.Prefab(p) is {} s && s.Curves.Any(cv => cv.Points.Any(q => XY.Distance(c, q) <= radius)))) areaPrefabs[p.Uid] = p;
        }
        if (y.Roadside && prefab.Nodes.Any(n => Other(n, prefab.Uid) is Road or Prefab)) areaPrefabs[prefab.Uid] = prefab;
        var graph = new LaneGraph(world, false);
        graph.BuildArea(areaRoads.Values, areaPrefabs.Values);
        // Chain lanes: the C1 links, and at a link into a prefab the other entry curves starting within 1 m of the
        // linked one.
        var chain = graph.Lanes.ToDictionary(l => l, l => new ChainLane(l.Id, l.Width, l.Points.Select(XY.Of).ToList()));
        foreach (var l in graph.Lanes)
            foreach (var (to, _) in l.Next)
            {
                ChainLane.Link(chain[l], chain[to]);
                if (to.Part is not PrefabPart part || to.StartNode is not INode entry || l.Part == part) continue;
                foreach (var sibling in part.Lanes.Values)
                    if (sibling != to && sibling.StartNode?.Uid == entry.Uid && XY.Distance(XY.Of(sibling.Points[0]), XY.Of(to.Points[0])) <= SiblingM) ChainLane.Link(chain[l], chain[sibling]);
            }
        bool Drawn(GraphLane l) => !(world.Map.MapItems.TryGetValue(l.Item, out var item) && world.Invisible(item));
        var drawn = graph.Lanes.ToDictionary(l => l.Id, Drawn);
        if (y.Roadside)
        {
            var target = XY.Of(y.Anchor);
            if (samples.Prefab(prefab) is {} shape)
                foreach (var (curve, points) in shape.Curves)
                    if (y.View!.Valid(curve) && !LaneWalker.TruckBarred(y.View.D.NavCurves[curve].TrafficRule.ToString()))
                        y.Roads.Add(points.ToList());
            var byId = graph.Lanes.ToDictionary(l => l.Id);
            var near = graph.Lanes.Where(l => l.Points.Count > 1 && !l.Curveless &&
                (l.Part is not {} part || l.Curve >= 0 && !LaneWalker.TruckBarred(part.View.D.NavCurves[l.Curve].TrafficRule.ToString())))
                .Select(l => (Lane: l, At: Nearest(chain[l].Points, chain[l].Arc, target)))
                .Where(a => a.At.Distance <= radius).OrderBy(a => a.At.Distance).ThenBy(a => a.Lane.Id, StringComparer.Ordinal).ToList();
            foreach (var (lane, at) in near)
            {
                var before = Follow(chain[lane], at.S, false, LaneSpanM, LaneStepM, MaxBranches).Ways;
                var after = Follow(chain[lane], at.S, true, LaneSpanM, LaneStepM, MaxBranches).Ways;
                List<EntranceLane> Approaches(List<(List<XY> Pts, List<string> Ids)> ways, bool incoming)
                {
                    var lanes = new List<EntranceLane>();
                    foreach (var (pts, ids) in ways.Where(w => w.Pts.Count > 1))
                    {
                        var arc = Arc(pts);
                        var line = incoming ? Cut(pts, arc, 0, arc[^1] / 2) : Cut(pts, arc, arc[^1] / 2, arc[^1]);
                        if (line.Count < 2 || line[0] == line[^1]) continue;
                        var mid = incoming ? line[^1] : line[0];
                        var owner = ids.Select(id => chain[byId[id]])
                            .MinBy(c => Nearest(c.Points, c.Arc, mid).Distance)!;
                        lanes.Add(new(owner.Id, owner.Width, line, ids, "passes", 0, null, ids.All(id => drawn[id])));
                    }
                    return lanes;
                }
                var inputs = Approaches(before, true);var outputs = Approaches(after, false);
                if (inputs.Count == 0 || outputs.Count == 0) continue;
                var path = inputs[0].Pts;var d = path[^1] - path[^2];
                y.Entrances.Add(new(path[^1], Math.Atan2(d.Y, d.X), "lane", null, byId[inputs[0].Lane].Item, at.Foot, -1, at.Distance, "lanes"));
                var ids = inputs.Concat(outputs).SelectMany(l => l.Ids).ToHashSet();
                var ground = graph.Lanes.Where(l => ids.Contains(l.Id)).SelectMany(l => l.Points)
                    .Where(p => XY.Distance(XY.Of(p), at.Foot) <= LaneSpanM).Select(p => new YardSolid.Point(p.X, -p.Z, p.Y)).ToList();
                // The two halves between the handover points remain traffic lanes over gaps in the floor mesh.
                y.Roads.Add(before.First(w => w.Ids.SequenceEqual(inputs[0].Ids)).Pts);
                y.Roads.AddRange(after.Where(w => w.Pts.Count > 1).Select(w => w.Pts));
                result.Add(new([inputs[0]], outputs, 0, ground));
                break;
            }
            return result;
        }
        for (int i = 0; i < y.Entrances.Count; ++i)
        {
            var e = y.Entrances[i];
            var lanesIn = new List<EntranceLane>();var lanesOut = new List<EntranceLane>();
            int cut = 0;
            void Add(List<EntranceLane> list, GraphLane l, double s, bool forward, string touch, double? way)
            {
                var (ways, left) = Follow(chain[l], s, forward, LaneSpanM, LaneStepM, MaxBranches);
                cut += left;
                foreach (var (pts, ids) in ways)
                    if (pts.Count >= 2) list.Add(new(l.Id, l.Width, pts, ids, touch, XY.Distance(forward ? pts[0] : pts[^1], e.At), way, ids.All(id => drawn[id])));
            }
            foreach (var t in plans[i])
            {
                if (Debug) Console.Error.WriteLine($"  {y.Name} entrance {i} touch {t.Kind} node {t.Node.Uid:x} item {t.Item:x}: lanes of the item "
                    + string.Join(" ", graph.Lanes.Where(l => l.Item == t.Item).Select(l => $"{l.Id}[{l.StartNode?.Uid:x}>{l.EndNode?.Uid:x}]")));
                double? way = t.Kind == "way" ? t.Way : null;
                foreach (var l in graph.Lanes.Where(l => l.EndNode?.Uid == t.Node.Uid && l.EndFrom == t.Item).OrderBy(l => l.Id, StringComparer.Ordinal)) Add(lanesIn, l, chain[l].Length, false, t.Kind, way);
                foreach (var l in graph.Lanes.Where(l => l.StartNode?.Uid == t.Node.Uid && l.StartFrom == t.Item).OrderBy(l => l.Id, StringComparer.Ordinal)) Add(lanesOut, l, 0, true, t.Kind, way);
            }
            // No lanes at the touching nodes (a junction arm whose truck curves lead to no other node): the passing lanes.
            bool passes = lanesIn.Count + lanesOut.Count == 0;
            if (passes && Debug)
                Console.Error.WriteLine($"  {y.Name} entrance {i} passes: nearest lanes " + string.Join(" ", graph.Lanes.Select(l => (l, Nearest(chain[l].Points, chain[l].Arc, e.Point).Distance))
                    .OrderBy(x => x.Distance).Take(4).Select(x => $"{x.l.Id} {x.Distance:F1} m{(Drawn(x.l) ? "" : " (not drawn)")}")));
            if (passes)
                foreach (var l in graph.Lanes.Where(Drawn).OrderBy(l => l.Id, StringComparer.Ordinal))
                {
                    // Cut at the nearest point; a lane whose nearest point is its start (end) gives no lanes_in (lanes_out):
                    // the lane before (after) it ends (starts) there.
                    var c = chain[l];
                    var near = Nearest(c.Points, c.Arc, e.Point);
                    if (near.Distance > PassM) continue;
                    if (near.S > .01) Add(lanesIn, l, near.S, false, "passes", null);
                    if (near.S < c.Length - .01) Add(lanesOut, l, near.S, true, "passes", null);
                }
            if (Debug) Console.Error.WriteLine($"  entrance {i}: {lanesIn.Count} in, {lanesOut.Count} out ({string.Join(", ", lanesIn.Concat(lanesOut).Select(l => l.Touch).Distinct())})");
            var ids = lanesIn.Concat(lanesOut).SelectMany(l => l.Ids).ToHashSet();
            var ground = graph.Lanes.Where(l => ids.Contains(l.Id)).SelectMany(l => l.Points).Where(p => XY.Distance(XY.Of(p), e.At) <= LaneSpanM).Select(p => new YardSolid.Point(p.X, -p.Z, p.Y)).ToList();
            result.Add(new(lanesIn, lanesOut, cut, ground));
        }
        return result;
    }
}
