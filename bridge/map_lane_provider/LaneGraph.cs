using System.Diagnostics;
using System.Globalization;
using System.Numerics;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using TruckLib;
using TruckLib.Models.Ppd;
using TruckLib.ScsMap;

// --export-lane-graph: a strip of the map along a route (or the walker's default choices) as the
// lane graph file of docs/37 (contract C1, version 1). The lanes are the provider's lane model
// (same centres and sampling as the lane files) and are joined by the walker's connection rules:
// road to road at a node (within 0.5 m, else the same rank within 6 m, 15 deg), road into a
// prefab (the nearest entry curve, one that reaches an exit first, within 4.6 m), curve to curve
// by the descriptor's NextLines, a curve's end into the road beyond at its exit rank, and the
// straight crossing of a prefab without curves. Where the walker blends a lateral step, the link
// carries next_offset_m.
static class LaneGraphExport
{
    public static bool Handles(Dictionary<string, string> options) => options.ContainsKey("--export-lane-graph");

    public static int Run(Dictionary<string, string> options, string game)
    {
        var watch = Stopwatch.StartNew();
        double distance = options.TryGetValue("--distance-m", out var dm) ? double.Parse(dm, CultureInfo.InvariantCulture) : 30000;
        if (!(distance > 0)) throw new ArgumentException("--distance-m must be > 0");
        string output = options.GetValueOrDefault("--out") ?? throw new ArgumentException("--export-lane-graph needs --out <file>");
        using var world = new World(game);
        // Start: --from x,y,heading_deg (ROS world, heading counter-clockwise from +x) or a snapshot file.
        Vector3 position, forward;
        if (options.TryGetValue("--from", out var from))
        {
            var v = from.Split(',').Select(t => double.Parse(t, CultureInfo.InvariantCulture)).ToArray();
            double h = (v.Length > 2 ? v[2] : 0) * Math.PI / 180;
            position = new((float)v[0], 0, -(float)v[1]);
            forward = new((float)Math.Cos(h), 0, -(float)Math.Sin(h));
            if (!options.ContainsKey("--trace-area")) position.Y = world.GroundHeight(position) ?? throw new InvalidOperationException("No road near --from");
        }
        else if (options.TryGetValue("--snapshot", out var snap))
        {
            using var doc = JsonDocument.Parse(File.ReadAllText(snap));
            var root = doc.RootElement;
            if (root.TryGetProperty("snapshot", out var nested)) root = nested;
            var placement = root.GetProperty("sdk").GetProperty("truck.world.placement").GetProperty("value");
            var xyz = placement.GetProperty("position_m");
            double heading = placement.GetProperty("euler_rotations")[0].GetDouble() * Math.Tau;
            position = new(xyz[0].GetSingle(), xyz[1].GetSingle(), xyz[2].GetSingle());
            forward = new(-(float)Math.Sin(heading), 0, -(float)Math.Cos(heading));
        }
        else throw new ArgumentException("--export-lane-graph needs --from x,y,heading_deg or --snapshot <file>");

        // The strip's items (spine): the route file's items, or the items the walker passes from the
        // start lane by its default choices for --distance-m.
        var spine = new List<Spine>();
        var positions = new List<Vector3> {position};
        string source = "none";
        double? routeLength = null;
        Vector2 goal;
        string? endReason = null;
        if (options.TryGetValue("--trace-area", out var posesFile))
        {
            // A recording may start in a depot, turn around or cross a disconnected
            // stretch. Keep both directions and never infer a GPS route from proximity.
            source = "trace";
            routeLength = 0;
            foreach (var point in JsonSerializer.Deserialize<double[][]>(File.ReadAllText(posesFile))!)
            {
                var p = new Vector3((float)point[0], 0, -(float)point[1]);
                routeLength += Vector2.Distance(Lane.Flat(positions[^1]), Lane.Flat(p));
                positions.Add(p);
            }
            goal = Lane.Flat(positions[^1]);
        }
        else if (options.TryGetValue("--route", out var routeFile))
        {
            var route = JsonNode.Parse(File.ReadAllText(routeFile))?.AsObject() ?? throw new InvalidDataException("not a route file");
            source = (string?)route["source"] ?? "sdmap";
            // lanes_ok as the planner writes it (RoutePlanner.LanesOk), whatever filled the file.
            string cache = options.GetValueOrDefault("--sdmap-cache") ?? Path.Combine(AppContext.BaseDirectory, "sdmap-cache.bin");
            float step = (float)(options.TryGetValue("--sdmap-step-m", out var st) ? double.Parse(st, CultureInfo.InvariantCulture) : 10);
            var sd = SdMap.Open(game, cache, step, false, s => Console.Error.WriteLine(s));
            var enriched = JsonNode.Parse(route.ToJsonString())!.AsObject();
            new RoutePlanner(sd).Enrich(enriched);
            var items = enriched["items"]?.AsArray() ?? throw new InvalidDataException("route file without items");
            static ulong? Hex(JsonNode? item, string name) => item?[name] is JsonValue v && v.TryGetValue<string>(out var s) && ulong.TryParse(s, NumberStyles.HexNumber, CultureInfo.InvariantCulture, out var x) ? x : null;
            foreach (var item in items)
            {
                string kind = (string?)item?["kind"] ?? "";
                if (kind == "gap" || Hex(item, "uid") is not ulong uid || Hex(item, "entry_node") is not ulong entry || Hex(item, "exit_node") is not ulong exit)
                {
                    // A ferry or train gap, or an item the file cannot name: the strip ends before it.
                    if (spine.Count > 0) {endReason = "route_gap";break;}
                    continue;
                }
                var ok = item!["lanes_ok"] is JsonArray a ? a.Select(x => (int)x!).ToArray() : null;
                spine.Add(new(kind == "road" ? 'r' : 'p', uid, entry, exit, -1, ok));
            }
            if (enriched["polyline"] is JsonArray line)
                foreach (var p in line) positions.Add(new((float)(double)p![0]!, 0, -(float)(double)p[1]!));
            routeLength = (double?)route["length_m"];
            goal = route["goal"] is JsonArray g ? new((float)(double)g[0]!, (float)(double)g[1]!) : Lane.Flat(positions[^1]);
            endReason ??= "route_end";
        }
        else
        {
            var lane = RollingLane.Start(world, position, forward, 1);
            lane.Walker.Record = true;
            lane.Fill(distance);
            foreach (var t in lane.Walker.Trace)
            {
                spine.Add(new(t.Kind, t.Uid, t.Entry, t.Exit, t.StartCurve, null));
                positions.Add(t.At);
            }
            foreach (var p in lane.Points) positions.Add(new((float)p.X, 0, -(float)p.Y));
            goal = new((float)lane.Points[^1].X, (float)lane.Points[^1].Y);
            endReason = lane.EndReason;
        }
        if (spine.Count == 0 && source != "trace") throw new InvalidOperationException("The strip has no items");
        // Every sector of the strip at once (with room for the branches and the items beyond its
        // ends): items are then looked up by uid without reopening the map.
        var thinned = new List<Vector3>();
        foreach (var p in positions) if (thinned.Count == 0 || Vector2.Distance(Lane.Flat(p), Lane.Flat(thinned[^1])) > 250) thinned.Add(p);
        world.Require(thinned, 1000);
        if (options.TryGetValue("--limiter-geometry", out var wallUid))
            Console.Error.WriteLine(JsonSerializer.Serialize(world.Limiters.Segments(Convert.ToUInt64(wallUid, 16))));
        double mapMs = watch.Elapsed.TotalMilliseconds;
        var graph = new LaneGraph(world, source != "none");
        if (source == "trace")
        {
            var roads = positions.SelectMany(p => world.Index.Roads(p)).DistinctBy(r => r.Uid);
            var prefabs = positions.SelectMany(p => world.Index.Prefabs(p, 300)).DistinctBy(r => r.Uid);
            graph.BuildArea(roads, prefabs, signals: true);
        }
        else graph.Build(spine);
        var gameVersion = GameVersion(game);
        var start = Lane.Flat(position);
        double length = routeLength ?? graph.SpineLength;
        var bytes = graph.Write(source, length, start, goal, gameVersion, endReason);
        Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(output))!);
        RollingLane.Replace(output, Encoding.UTF8.GetString(bytes));
        Console.WriteLine(JsonSerializer.Serialize(new {output, bytes = bytes.Length, route = source, end_reason = endReason, spine_items = spine.Count, lanes = graph.Lanes.Count,
            road_lanes = graph.Lanes.Count(l => l.Kind == "road"), junction_lanes = graph.Lanes.Count(l => l.Kind == "junction"), curveless_crossings = graph.Lanes.Count(l => l.Curveless),
            lane_length_km = Math.Round(graph.Lanes.Sum(l => l.Length) / 1000, 2), spine_length_m = Math.Round(graph.SpineLength, 1), on_route = graph.Lanes.Count(l => l.OnRoute),
            branch_lanes = graph.Lanes.Count(l => l.Branch), entries = graph.Entries.Count, exits = graph.Exits.Count, semaphores = graph.Lanes.Sum(l => l.Semaphores.Count), player_blocked = graph.PlayerBlocked,
            classes = graph.Lanes.GroupBy(l => l.Class).OrderBy(g => g.Key).ToDictionary(g => g.Key, g => g.Count()), sectors = world.Sectors,
            map_ms = Math.Round(mapMs), export_ms = Math.Round(watch.Elapsed.TotalMilliseconds)}));
        return 0;
    }
    public static string GameVersion(string game)
    {
        var exe = Path.Combine(game, "bin", "win_x64", "eurotrucks2.exe");
        if (!File.Exists(exe)) return "";
        var v = FileVersionInfo.GetVersionInfo(exe);   // FileVersion also carries a build hash
        return $"{v.FileMajorPart}.{v.FileMinorPart}.{v.FileBuildPart}.{v.FilePrivatePart}";
    }
}

// One item of the strip: 'r' road, 'p' prefab entered at Entry (0: the path starts inside it on
// StartCurve), 'x' prefab crossed without curves; Entry and Exit are nodes. LanesOk: the route
// file's lanes_ok of the item (null without a route).
record Spine(char Kind, ulong Uid, ulong Entry, ulong Exit, int StartCurve, int[]? LanesOk);

sealed class GraphLane
{
    public string Id = "", Kind = "road", Class = "";
    public ulong Item;
    public int Rank, Group = 1, Curve = -1;
    public bool OnRoute, Branch, Curveless;   // Branch: not on the strip's own items (side branch, other exits and entries)
    public float Width = World.LaneSpacing;
    public double Speed, Length;
    public List<Vector3> Points = new();   // SCS
    public readonly List<(GraphLane To, double Offset)> Next = new();
    public readonly List<GraphLane> Prev = new();
    public GraphLane? Left, Right;
    public readonly List<object> Semaphores = new();
    // The node a lane ends at (null: cut inside the item, or an inner prefab curve), the item it
    // leaves there, its heading and rank there (the walker's rank state); and where it starts.
    public INode? EndNode, StartNode;
    public ulong EndFrom, StartFrom;
    public Vector2 EndHeading;
    public int EndRank;
    public bool BeyondIncluded, BeforeIncluded;
    public PrefabPart? Part;
}

sealed class RoadPart(Road road, bool increasing, float t0, float t1)
{
    public readonly Road Road = road;
    public readonly bool Increasing = increasing;
    public readonly float T0 = t0, T1 = t1;   // road curve parameter at the start and end of travel
    public GraphLane[] Lanes = [];
    public bool StartsAtNode => T0 == (Increasing ? 0 : 1);
    public bool EndsAtNode => T1 == (Increasing ? 1 : 0);
}

sealed class PrefabPart(PrefabView view)
{
    public readonly PrefabView View = view;
    public readonly SortedSet<int> Curves = new();
    public readonly HashSet<int> Starts = new();   // the entry curves of the included paths
    public readonly HashSet<int> OnRoute = new();
    public readonly Dictionary<int, HashSet<int>> Nodes = new();   // curve -> descriptor nodes of the included paths through it
    public readonly Dictionary<int, GraphLane> Lanes = new();
    public Dictionary<int, int> ExitOf = new();
}

sealed class LaneGraph(World world, bool routed)
{
    public const double BranchLength = 300;   // m of side branch roads beyond (or before) a prefab on the strip
    public readonly List<GraphLane> Lanes = new();
    public readonly List<GraphLane> Entries = new(), Exits = new();
    public double SpineLength;
    public int PlayerBlocked;   // lanes with a player_blocked field (Write)
    readonly Dictionary<(ulong, bool), RoadPart> roads = new();
    readonly Dictionary<ulong, PrefabPart> prefabs = new();
    readonly Dictionary<ulong, (ulong Entry, ulong Exit)> crossings = new();   // prefabs without curves on the strip
    readonly HashSet<ulong> areaCrossings = new();   // BuildArea: prefabs without curves, crossed from any joined node
    readonly HashSet<ulong> spinePrefabs = new();

    static IMapObject? Other(INode node, ulong from) =>
        node.ForwardItem?.Uid == from ? node.BackwardItem : node.BackwardItem?.Uid == from ? node.ForwardItem : null;
    static double Left(Vector2 p, Vector2 o, Vector2 dir) => Vector2.Dot(p - o, new Vector2(-dir.Y, dir.X));
    static int Rank(double value, IEnumerable<double> all) => CountLanes(all.Where(v => v > value + 1));
    static int CountLanes(IEnumerable<double> all) {int count = 0;double last = double.NegativeInfinity;foreach (var v in all.Order()) {if (v > last + 1) ++count;last = v;}return count;}
    static string Hex(ulong v) => v.ToString("x");
    public static string Class(string type)
    {
        string t = type.StartsWith("traffic_lane.") ? type["traffic_lane.".Length..] : type;
        if (t.StartsWith("road.")) t = t["road.".Length..];
        int dot = t.IndexOf('.');
        return dot < 0 ? t : t[..dot];
    }
    // The walker's paths through a prefab (LaneWalker.CrossPrefab): from the inputs along NextLines
    // to an exit node other than kIn, small-vehicle curves left out.
    // uturn: also the paths back to the entry node kIn (a turn back through a roundabout, which a route
    // can ask for); small: small-vehicle-only curves too (a route exit no truck curve reaches, P1-7).
    public static List<(int start, List<int> curves, int exit, float length)> Paths(PrefabView view, IEnumerable<int> inputs, int kIn, Dictionary<int, int> exitOf, bool uturn = false, bool small = false)
    {
        var d = view.D;
        var paths = new List<(int start, List<int> curves, int exit, float length)>();
        bool Follow(int c) => small ? c >= 0 && c < d.NavCurves.Count : view.Valid(c);
        void Walk(List<int> path)
        {
            if (paths.Count > 4096 || path.Count > 48) return;
            int last = path[^1];
            if (exitOf.TryGetValue(last, out var k)) {if (k != kIn || uturn) paths.Add((path[0], path, k, path.Sum(c => d.NavCurves[c].Length)));return;}
            foreach (var next in d.NavCurves[last].NextLines.Where(Follow).Distinct()) if (!path.Contains(next)) Walk([..path, next]);
        }
        foreach (var c in inputs) Walk([c]);
        return paths;
    }
    public static Dictionary<int, int> ExitOf(PrefabView view, bool small = false)
    {
        var exitOf = new Dictionary<int, int>();
        for (int k = 0; k < view.N; ++k) foreach (var c in view.D.Nodes[k].OutputLines.Where(c => small ? c >= 0 && c < view.D.NavCurves.Count : view.Valid(c))) exitOf.TryAdd(c, k);
        return exitOf;
    }
    // The paths the walker may take to a route exit no ordinary path of start reaches (P1-7): back to
    // the entry node (the route turns back through a roundabout), else with small-vehicle-only curves
    // (the game's GPS routes the player's truck along them, e.g. a left turn drawn for cars only).
    // Fewest small-vehicle curves first. Empty when none reaches it either.
    public static List<(int start, List<int> curves, int exit, float length)> RouteFallback(PrefabView view, int start, int kIn, int routeExit)
    {
        var paths = Paths(view, [start], kIn, ExitOf(view), uturn: routeExit == kIn).Where(p => p.exit == routeExit).ToList();
        if (paths.Count == 0) paths = Paths(view, [start], kIn, ExitOf(view, small: true), uturn: routeExit == kIn, small: true).Where(p => p.exit == routeExit).ToList();
        return paths.OrderBy(p => p.curves.Count(c => !view.Valid(c))).ToList();
    }
    // Some spiral roundabouts connect two entry lanes to the same exit, but one reaches it only
    // after another circuit. Unwrap the direction along each path between the common node headings
    // to distinguish the circuits from ordinary differences in length between parallel lanes.
    public static List<(int start, List<int> curves, int exit, float length)> DirectRoutePaths(World world, PrefabView view, int entry, int exit,
        List<(int start, List<int> curves, int exit, float length)> paths)
    {
        if (paths.Count < 2 || entry == exit) return paths;
        var incoming = -Lane.Flat(view.Rotate(view.D.Nodes[entry].Direction));
        var outgoing = Lane.Flat(view.Rotate(view.D.Nodes[exit].Direction));
        static double Angle(Vector2 a, Vector2 b) => Math.Atan2(a.X * b.Y - a.Y * b.X, Vector2.Dot(a, b));
        double net = Angle(incoming, outgoing);
        int Circuit(List<int> curves)
        {
            var heading = incoming;
            double rotation = 0;
            foreach (int c in curves)
            {
                var a = view.Direction(c, 0);
                var middle = view.Direction(c, .5f);
                var b = view.Direction(c, 1);
                rotation += Angle(heading, a) + Angle(a, middle) + Angle(middle, b);
                heading = b;
            }
            return (int)Math.Round((rotation + Angle(heading, outgoing) - net) / Math.Tau);
        }
        double Turning(int circuit) => Math.Abs(net + circuit * Math.Tau);
        var candidates = paths.Select(p => (Path: p, Circuit: Circuit(p.curves))).ToList();
        if (candidates.All(p => p.Circuit == candidates[0].Circuit)) return paths;
        bool TruckPath(List<int> curves)
        {
            if (curves.Any(c => LaneWalker.TruckBarred(view.D.NavCurves[c].TrafficRule.ToString()))) return false;
            var line = PlayerLimiters.PathLine(view, curves);
            line.AddRange(PlayerLimiters.After(world, view.Prefab, view, exit, line[^1], view.Direction(curves[^1], 1)));
            return world.Limiters.FirstCrossing(line) is null;
        }
        foreach (var shortest in candidates.OrderBy(p => p.Path.length))
        {
            if (!TruckPath(shortest.Path.curves)) continue;
            bool AddsCircuit(int circuit, float length) => length > shortest.Path.length && Turning(circuit) > Turning(shortest.Circuit);
            if (!candidates.Any(p => AddsCircuit(p.Circuit, p.Path.length))) return paths;
            return candidates.Where(p => !AddsCircuit(p.Circuit, p.Path.length) && TruckPath(p.Path.curves)).Select(p => p.Path).ToList();
        }
        return paths;
    }
    int[] Inputs(PrefabView view, int k) => view.D.Nodes[k].InputLines.Where(view.Valid).Distinct().ToArray();

    public void Build(List<Spine> spine)
    {
        var branchesOut = new List<(INode node, ulong from)>();
        var branchesIn = new List<(INode node, ulong from)>();
        // 1. The spine: every same-direction lane of its roads, and the curves of its prefabs from the
        // entry node to every exit (the route's exit on the route, the others leave it) and from the
        // other nodes into the route's exit (merging in).
        foreach (var s in spine)
        {
            if (!world.Map.MapItems.TryGetValue(s.Uid, out var item)) throw new InvalidOperationException($"Strip item {s.Uid:x} is not in the loaded map");
            if (s.Kind == 'r')
            {
                var road = (Road)item;
                bool inc = road.Node.Uid == s.Entry;
                if (roads.ContainsKey((road.Uid, inc))) continue;
                var roadPart = AddRoad(road, inc, inc ? 0 : 1, inc ? 1 : 0, false);
                // On the route: the route file's lanes_ok (RoutePlanner.LanesOk); without a route every lane.
                foreach (var lane in roadPart.Lanes) lane.OnRoute = !routed || s.LanesOk is null || s.LanesOk.Contains(lane.Rank);
                SpineLength += road.Length;
                continue;
            }
            var prefab = (Prefab)item;
            var view = s.Kind == 'x' ? null : PrefabView.Of(world, prefab);
            if (view is null)
            {
                crossings[prefab.Uid] = (s.Entry, s.Exit);
                var a = prefab.Nodes.First(n => n.Uid == s.Entry).Position;var b = prefab.Nodes.First(n => n.Uid == s.Exit).Position;
                SpineLength += Vector2.Distance(Lane.Flat(a), Lane.Flat(b));
                continue;
            }
            spinePrefabs.Add(prefab.Uid);
            var exitOf = ExitOf(view);
            int kOut = view.Ppd(prefab.Nodes.FindIndex(n => n.Uid == s.Exit));
            int kIn;
            if (s.Entry != 0) kIn = view.Ppd(prefab.Nodes.FindIndex(n => n.Uid == s.Entry));
            else
            {
                // The path starts inside the prefab: the entry node is the one whose curves reach the start curve.
                kIn = Enumerable.Range(0, view.N).FirstOrDefault(k => Paths(view, Inputs(view, k), k, exitOf).Any(p => p.curves.Contains(s.StartCurve)), -1);
            }
            var part = Part(prefab, view, exitOf);
            // A route item back out by its entry node (a turn back through a roundabout, P1-7) takes those paths.
            var fromEntry = kIn >= 0 ? Paths(view, Inputs(view, kIn), kIn, exitOf, uturn: kOut == kIn) : Paths(view, [s.StartCurve], -1, exitOf);
            var onRoute = fromEntry.Where(p => p.exit == kOut).ToList();
            if (onRoute.Count == 0)
            {
                // The game's GPS sends the player's truck along small-vehicle curves where no other curve reaches the exit.
                foreach (int c in kIn >= 0 ? Inputs(view, kIn) : [s.StartCurve])
                {
                    var fallback = RouteFallback(view, c, kIn, kOut);
                    int Small((int start, List<int> curves, int exit, float length) p) => p.curves.Count(x => !view.Valid(x));
                    onRoute.AddRange(fallback.Where(p => Small(p) == Small(fallback[0])));
                }
                fromEntry.AddRange(onRoute);
            }
            if (onRoute.Count == 0) throw new InvalidOperationException($"prefab {prefab.Uid:x}: no curves from node {s.Entry:x} to {s.Exit:x}");
            foreach (var p in fromEntry) Include(part, p, kIn, onRoute: p.exit == kOut);
            SpineLength += onRoute.Min(p => p.length);
            foreach (var k in fromEntry.Select(p => p.exit).Where(k => k != kOut).Distinct()) branchesOut.Add((prefab.Nodes[view.MapIndex(k)], prefab.Uid));
            for (int k = 0; k < view.N; ++k)
            {
                if (k == kIn || k == kOut) continue;
                var merging = Paths(view, Inputs(view, k), k, exitOf).Where(p => p.exit == kOut).ToList();
                foreach (var p in merging) Include(part, p, k, onRoute: false);
                if (merging.Count > 0) branchesIn.Add((prefab.Nodes[view.MapIndex(k)], prefab.Uid));
            }
        }
        // 2. Side branches: the items beyond the other exits and before the other entries, up to
        // BranchLength (see Branch).
        foreach (var (node, from) in branchesOut) Branch(node, from, forward: true);
        foreach (var (node, from) in branchesIn) Branch(node, from, forward: false);
        // 3. Lanes of the prefab curves, then the links.
        foreach (var part in prefabs.Values) CurveLanes(part);
        var queue = new Queue<GraphLane>(Lanes);
        while (queue.Count > 0) Connect(queue.Dequeue(), queue);
        foreach (var part in prefabs.Values) Semaphores(part);
        // Junction curves take the width of the road lane they join.
        foreach (var lane in Lanes.Where(l => l.Kind == "junction"))
            lane.Width = lane.Next.Select(n => n.To).Concat(lane.Prev).FirstOrDefault(l => l.Kind == "road")?.Width ?? World.LaneSpacing;
        foreach (var lane in Lanes)
        {
            if (lane.Prev.Count == 0 && !lane.BeforeIncluded) Entries.Add(lane);
            if (lane.Next.Count == 0 && !lane.BeyondIncluded) Exits.Add(lane);
        }
    }

    // The lanes of an area instead of a strip (yard entrances, contract C8, YardLanes.cs): every lane of the roads in
    // both directions, every truck curve of the prefabs on a path from one node to another, and the straight crossing
    // (as in Build) of each prefab without curves that is not a site, from every lane arriving at it. Joined by
    // Build's rules (Connect) and widths as in Build. No spine and no side branches: on_route and route_item false.
    public void BuildArea(IEnumerable<Road> areaRoads, IEnumerable<Prefab> areaPrefabs, bool signals = false)
    {
        foreach (var road in areaRoads)
        {
            if (road.Node is null || road.ForwardNode is null) continue;
            LaneGeometry g;
            try {g = world.Geometry(road);} catch (InvalidOperationException) {continue;}
            foreach (bool inc in new[] {true, false})
                if (!roads.ContainsKey((road.Uid, inc)) && g.Lanes(inc).Length > 0) AddRoad(road, inc, inc ? 0 : 1, inc ? 1 : 0, branch: true);
        }
        foreach (var prefab in areaPrefabs)
        {
            if (prefabs.ContainsKey(prefab.Uid) || areaCrossings.Contains(prefab.Uid)) continue;
            if (PrefabView.Of(world, prefab) is not PrefabView view)
            {
                if (world.Site(prefab) is null && prefab.Ferry is null && !prefab.IsFerryEntrance && prefab.Nodes.Count(n => Other(n, prefab.Uid) is not null) >= 2) areaCrossings.Add(prefab.Uid);
                continue;
            }
            var exitOf = ExitOf(view);
            var part = Part(prefab, view, exitOf);
            for (int k = 0; k < view.N; ++k) foreach (var p in Paths(view, Inputs(view, k), k, exitOf)) Include(part, p, k, onRoute: false);
        }
        foreach (var part in prefabs.Values) CurveLanes(part);
        var queue = new Queue<GraphLane>(Lanes);
        while (queue.Count > 0) Connect(queue.Dequeue(), queue);
        if (signals) foreach (var part in prefabs.Values) Semaphores(part);
        foreach (var lane in Lanes.Where(l => l.Kind == "junction"))
            lane.Width = lane.Next.Select(n => n.To).Concat(lane.Prev).FirstOrDefault(l => l.Kind == "road")?.Width ?? World.LaneSpacing;
    }

    PrefabPart Part(Prefab prefab, PrefabView view, Dictionary<int, int> exitOf)
    {
        if (!prefabs.TryGetValue(prefab.Uid, out var part)) prefabs[prefab.Uid] = part = new PrefabPart(view) {ExitOf = exitOf};
        return part;
    }
    static void Include(PrefabPart part, (int start, List<int> curves, int exit, float length) path, int kIn, bool onRoute)
    {
        foreach (var c in path.curves)
        {
            part.Curves.Add(c);
            if (onRoute) part.OnRoute.Add(c);
            if (!part.Nodes.TryGetValue(c, out var set)) part.Nodes[c] = set = new();
            if (kIn >= 0) set.Add(kIn);
            set.Add(path.exit);
        }
        part.Starts.Add(path.curves[0]);
        part.ExitOf.TryAdd(path.curves[^1], path.exit);
    }

    RoadPart AddRoad(Road road, bool inc, float t0, float t1, bool branch)
    {
        var g = world.Geometry(road);
        var ranks = g.Lanes(inc);
        var part = new RoadPart(road, inc, t0, t1);
        roads[(road.Uid, inc)] = part;
        int steps = Math.Max(1, (int)Math.Ceiling(Math.Abs(t1 - t0) * road.Length / 1.5));
        var tangent = Vector3.Transform(-Vector3.UnitZ, road.InterpolateCurve(t1).Rotation);
        part.Lanes = ranks.Select((index, rank) =>
        {
            var lane = new GraphLane
            {
                Id = $"r:{Hex(road.Uid)}:{(inc ? 'f' : 'b')}:{rank}", Kind = "road", Item = road.Uid, Rank = rank, Group = ranks.Length, Branch = branch,
                Width = g.Widths[index], Class = LaneGraph.Class(g.Types[index]), Speed = SdMap.LaneSpeed(g.Types[index]),
                EndRank = rank, EndHeading = Vector2.Normalize(Lane.Flat(inc ? tangent : -tangent)),
            };
            // The lane file's sampling (LaneWalker.EmitRoad): 1.5 m steps of the road parameter.
            for (int i = 0; i <= steps; ++i) lane.Points.Add(Lane.Point(road, t0 + (t1 - t0) * i / steps, g.Centers[index]));
            if (part.EndsAtNode) {lane.EndNode = inc ? road.ForwardNode : road.Node;lane.EndFrom = road.Uid;}
            if (part.StartsAtNode) {lane.StartNode = inc ? road.Node : road.ForwardNode;lane.StartFrom = road.Uid;}
            return lane;
        }).ToArray();
        for (int i = 0; i < part.Lanes.Length; ++i)
        {
            if (i > 0) part.Lanes[i].Left = part.Lanes[i - 1];
            if (i + 1 < part.Lanes.Length) part.Lanes[i].Right = part.Lanes[i + 1];
        }
        Lanes.AddRange(part.Lanes);
        return part;
    }

    // A side branch from a prefab node: forward along the items leaving it, or backward along the
    // items leading into it, BranchLength in all; the last road is cut at the remaining length
    // (by its curve parameter). Through a prefab with curves (a ramp's lane split or end) it takes
    // the straightest way: forward the exit with the smallest heading change from the entry,
    // backward the entry with the smallest heading change into the exit, with every curve between
    // them. Stops at a road without lanes this way, a prefab without curves or one already on the
    // strip, or after BranchPrefabs prefabs.
    const int BranchPrefabs = 4;
    void Branch(INode node, ulong from, bool forward)
    {
        double left = BranchLength;
        for (int prefabsCrossed = 0; left > 0; )
        {
            var beyond = Other(node, from);
            if (beyond is Prefab prefab)
            {
                if (prefabsCrossed++ == BranchPrefabs || prefabs.ContainsKey(prefab.Uid) || crossings.ContainsKey(prefab.Uid) || PrefabView.Of(world, prefab) is not PrefabView view) return;
                var exitOf = ExitOf(view);
                int k = view.Ppd(prefab.Nodes.FindIndex(n => n.Uid == node.Uid));
                List<(int start, List<int> curves, int exit, float length)> paths;
                int far;
                if (forward)
                {
                    paths = Paths(view, Inputs(view, k), k, exitOf);
                    if (paths.Count == 0) return;
                    far = paths.MinBy(p => Lane.Turn(view.Direction(p.curves[0], 0), view.Direction(p.curves[^1], 1))).exit;
                    paths = paths.Where(p => p.exit == far).ToList();
                }
                else
                {
                    var into = Enumerable.Range(0, view.N).Where(kk => kk != k).SelectMany(kk => Paths(view, Inputs(view, kk), kk, exitOf).Where(p => p.exit == k).Select(p => (kk, p))).ToList();
                    if (into.Count == 0) return;
                    far = into.MinBy(x => Lane.Turn(view.Direction(x.p.curves[0], 0), view.Direction(x.p.curves[^1], 1))).kk;
                    paths = into.Where(x => x.kk == far).Select(x => x.p).ToList();
                }
                var part = Part(prefab, view, exitOf);
                foreach (var p in paths) Include(part, p, forward ? k : far, onRoute: false);
                left -= paths.Min(p => p.length);
                node = prefab.Nodes[view.MapIndex(far)];from = prefab.Uid;
                continue;
            }
            if (beyond is not Road road || road.Node is null || road.ForwardNode is null) return;
            // Travel direction: away from the node (forward) or towards it (backward).
            bool inc = forward ? road.Node.Uid == node.Uid : road.ForwardNode.Uid == node.Uid;
            if (roads.ContainsKey((road.Uid, inc))) return;
            LaneGeometry g;
            try {g = world.Geometry(road);} catch (InvalidOperationException) {return;}
            if (g.Lanes(inc).Length == 0) return;
            float cut = road.Length <= left ? 1 : (float)(left / road.Length);
            // Parameter range in travel order; the cut end lies away from the node.
            float a = inc ? 0 : 1, b = inc ? 1 : 0;
            if (forward) b = a + (b - a) * cut; else a = b - (b - a) * cut;
            AddRoad(road, inc, a, b, branch: true);
            left -= road.Length;
            if (cut < 1) return;
            node = forward ? (inc ? road.ForwardNode : road.Node) : (inc ? road.Node : road.ForwardNode);
            from = road.Uid;
        }
    }

    void CurveLanes(PrefabPart part)
    {
        var view = part.View;var d = view.D;var prefab = view.Prefab;
        foreach (var c in part.Curves)
        {
            var curve = d.NavCurves[c];
            var lane = new GraphLane {Id = $"j:{Hex(prefab.Uid)}:{c}", Kind = "junction", Item = prefab.Uid, Rank = c, Group = 1, Curve = c, Part = part,
                OnRoute = part.OnRoute.Contains(c), Branch = !part.OnRoute.Contains(c)};
            int steps = Math.Max(1, (int)Math.Ceiling(curve.Length / 1.5));
            for (int j = 0; j <= steps; ++j) lane.Points.Add(view.Point(c, (float)j / steps));
            if (part.ExitOf.TryGetValue(c, out var k))
            {
                var node = prefab.Nodes[view.MapIndex(k)];
                var o = Lane.Flat(view.ToWorld(d.Nodes[k].Position));var dir = view.Direction(c, 1);
                var offsets = d.Nodes[k].OutputLines.Where(x => view.Valid(x) || part.Curves.Contains(x)).Distinct().Select(x => Left(Lane.Flat(view.Point(x, 1)), o, dir)).ToList();
                lane.EndNode = node;lane.EndFrom = prefab.Uid;lane.EndHeading = dir;
                lane.EndRank = Rank(Left(Lane.Flat(view.Point(c, 1)), o, dir), offsets);
            }
            int kStart = Enumerable.Range(0, view.N).FirstOrDefault(k2 => d.Nodes[k2].InputLines.Contains(c), -1);
            if (kStart >= 0) {lane.StartNode = prefab.Nodes[view.MapIndex(kStart)];lane.StartFrom = prefab.Uid;}
            // Class and speed: the fastest road joined at the nodes of the paths through the curve
            // (the SD map's junction speed before its turn limit).
            var best = ("local", 0.0);
            foreach (var kk in part.Nodes[c])
                if (Other(prefab.Nodes[view.MapIndex(kk)], prefab.Uid) is Road r)
                    try
                    {
                        var g = world.Geometry(r);
                        foreach (var i in Enumerable.Range(0, g.Types.Length).Where(i => g.Drivable[i]))
                            if (SdMap.LaneSpeed(g.Types[i]) > best.Item2) best = (Class(g.Types[i]), SdMap.LaneSpeed(g.Types[i]));
                    }
                    catch (InvalidOperationException) {}
            lane.Class = best.Item1;lane.Speed = best.Item2 > 0 ? best.Item2 : SdMap.LaneSpeed("local");
            part.Lanes[c] = lane;
            Lanes.Add(lane);
        }
    }

    static void Link(GraphLane a, GraphLane b, double offset)
    {
        if (a.Next.Any(n => n.To == b)) return;
        a.Next.Add((b, offset));b.Prev.Add(a);
    }

    // The links at a lane's end, by the walker's rules.
    void Connect(GraphLane lane, Queue<GraphLane> queue)
    {
        if (lane.Part is PrefabPart own && !own.ExitOf.ContainsKey(lane.Curve))
        {
            // An inner curve: its NextLines within the prefab.
            foreach (var n in own.View.D.NavCurves[lane.Curve].NextLines.Distinct())
                if (own.Lanes.TryGetValue(n, out var to)) Link(lane, to, 0);
            lane.BeyondIncluded = true;
            return;
        }
        if (lane.EndNode is not INode node) return;
        var beyond = Other(node, lane.EndFrom);
        var end = lane.Points[^1];
        if (beyond is Road road)
        {
            bool inc = road.Node.Uid == node.Uid;
            if (!inc && road.ForwardNode.Uid != node.Uid) return;
            if (!roads.TryGetValue((road.Uid, inc), out var part) || !part.StartsAtNode) return;
            lane.BeyondIncluded = true;
            foreach (var l in part.Lanes) l.BeforeIncluded = true;
            // LaneWalker.EnterRoad.
            var g = world.Geometry(road);
            float t = inc ? 0 : 1;
            var ranks = g.Lanes(inc);
            var distances = ranks.Select(i => (double)Vector2.Distance(Lane.Flat(Lane.Point(road, t, g.Centers[i])), Lane.Flat(end))).ToArray();
            int pick = Array.IndexOf(distances, distances.Min());
            if (distances[pick] > Lane.JoinTolerance)
            {
                pick = Math.Clamp(lane.EndRank, 0, ranks.Length - 1);
                if (distances[pick] > Lane.RankStepLimit) return;
            }
            var tangent = Vector3.Transform(-Vector3.UnitZ, road.InterpolateCurve(t).Rotation);
            if (Lane.Turn(lane.EndHeading, Lane.Flat(inc ? tangent : -tangent)) > Lane.JoinTurnLimit) return;
            Link(lane, part.Lanes[pick], distances[pick] > Lane.JoinTolerance ? distances[pick] : 0);
            return;
        }
        if (beyond is not Prefab prefab) return;
        if (crossings.TryGetValue(prefab.Uid, out var crossing))
        {
            if (crossing.Entry != node.Uid) return;
            lane.BeyondIncluded = true;
            if (Crossing(lane, prefab, node, crossing.Exit) is GraphLane through) {Lanes.Add(through);queue.Enqueue(through);Link(lane, through, 0);}
            return;
        }
        if (areaCrossings.Contains(prefab.Uid))
        {
            lane.BeyondIncluded = true;
            if (Crossing(lane, prefab, node, null) is GraphLane through) {Lanes.Add(through);queue.Enqueue(through);Link(lane, through, 0);}
            return;
        }
        if (!prefabs.TryGetValue(prefab.Uid, out var pp)) return;
        var view = pp.View;
        int entry = prefab.Nodes.FindIndex(x => x.Uid == node.Uid);
        if (entry < 0) return;
        int kIn = view.Ppd(entry);
        var inputs = Inputs(view, kIn);
        if (inputs.Length == 0) return;
        foreach (var c in inputs) if (pp.Lanes.TryGetValue(c, out var l)) l.BeforeIncluded = true;
        // Only a prefab with included curves from this node counts as included here.
        if (!inputs.Any(pp.Curves.Contains)) return;
        lane.BeyondIncluded = true;
        // LaneWalker.CrossPrefab: the nearest entry curve, one that reaches an exit first, within one lane.
        var reachable = Paths(view, inputs, kIn, pp.ExitOf).Select(p => p.start).Concat(pp.Starts).ToHashSet();
        var entryPoint = Lane.Flat(end);
        var ranked = inputs.OrderBy(c => Vector2.Distance(Lane.Flat(view.Point(c, 0)), entryPoint)).ToList();
        int start = ranked.Where(reachable.Contains).DefaultIfEmpty(ranked[0]).First();
        double join = Vector2.Distance(Lane.Flat(view.Point(start, 0)), entryPoint);
        double turn = Lane.Turn(lane.EndHeading, view.Direction(start, 0));
        if (join > Lane.MergeLimit || turn > Lane.JoinTurnLimit) return;
        if (pp.Lanes.TryGetValue(start, out var first)) Link(lane, first, join > .1 ? join : 0);
    }

    // LaneWalker.PassThrough: a prefab without curves crossed at the entry's lateral offset to its
    // straightest other node. One synthetic junction lane per lane arriving at the entry.
    // exitUid: the strip's exit node (null in an area: whichever node is straightest).
    GraphLane? Crossing(GraphLane from, Prefab prefab, INode node, ulong? exitUid)
    {
        var frontier = from.Points[^1];var heading = from.EndHeading;
        var f0 = new Vector3(heading.X, 0, -heading.Y);
        float lateral = Vector3.Dot(frontier - node.Position, new Vector3(-f0.Z, 0, f0.X));
        Vector3 Out(INode x) {var f = Vector3.Transform(-Vector3.UnitZ, x.Rotation);f = Vector3.Normalize(new Vector3(f.X, 0, f.Z));return Vector3.Dot(f, x.Position - node.Position) < 0 ? -f : f;}
        var exit = prefab.Nodes.Where(x => x.Uid != node.Uid && (x.ForwardItem is not null || x.BackwardItem is not null)).MinBy(x => Lane.Turn(heading, Lane.Flat(Out(x))));
        if (exit is null || exitUid is ulong want && exit.Uid != want) return null;
        var f1 = Out(exit);
        var endPoint = exit.Position + new Vector3(-f1.Z, 0, f1.X) * lateral;
        float length = Vector3.Distance(frontier, endPoint);
        if (length < .01f || length > 200 || Lane.Turn(heading, Lane.Flat(f1)) > 60) return null;
        var lane = new GraphLane {Id = $"x:{Hex(prefab.Uid)}:{from.Id}", Kind = "junction", Item = prefab.Uid, Rank = -1, Group = 1, Curveless = true,
            OnRoute = from.OnRoute, Branch = from.Branch, Width = from.Width, Class = from.Class, Speed = from.Speed,
            EndNode = exit, EndFrom = prefab.Uid, EndHeading = Vector2.Normalize(Lane.Flat(f1)), EndRank = from.EndRank, BeforeIncluded = true};
        int steps = Math.Max(1, (int)Math.Ceiling(length / 1.5));
        for (int j = 0; j <= steps; ++j) lane.Points.Add(j == 0 ? frontier : HermiteSpline.Interpolate(frontier, endPoint, f0 * length, f1 * length, (float)j / steps));
        return lane;
    }

    // Traffic lights and barriers on the curves (the lane file's events): on the first curve of a
    // run carrying the same SemaphoreId, s = 0 there (the stop line), s_locator where the nearest
    // locator of that SemaphoreId projects onto this curve and the curves after it in the prefab.
    void Semaphores(PrefabPart part)
    {
        var view = part.View;var d = view.D;
        foreach (var (c, lane) in part.Lanes)
        {
            int id = d.NavCurves[c].SemaphoreId;
            var semaphore = id < 0 ? null : d.Semaphores.FirstOrDefault(s => s.SemaphoreId == (uint)id);
            if (semaphore is null) continue;
            var resolved = world.Resolve(semaphore);
            if (resolved is SemaphoreType.ModelOnly or SemaphoreType.TrafficLightVirtual) continue;
            var prevs = lane.Prev.Where(p => p.Part == part).ToList();
            if (prevs.Count > 0 && prevs.All(p => d.NavCurves[p.Curve].SemaphoreId == id)) continue;
            string type = World.IsBarrier(resolved) ? "toll_gate" : "traffic_light";
            var locators = d.Semaphores.Where(s => s.SemaphoreId == semaphore.SemaphoreId).Select(s => (Lane.Flat(view.ToWorld(s.Position)), Lane.Flat(view.Rotate(Vector3.Transform(-Vector3.UnitZ, s.Rotation))))).ToArray();
            double? sLocator = Locate(lane, part, locators, type);
            var entry = new JsonObject {["s"] = 0.0};
            if (sLocator is double sl) entry["s_locator"] = Math.Round(sl, 2);
            entry["type"] = type;entry["prefab"] = Hex(view.Prefab.Uid);entry["semaphore"] = semaphore.SemaphoreId;
            entry["semaphore_type"] = resolved.ToString();entry["descriptor_type"] = semaphore.Type.ToString();entry["profile"] = semaphore.Profile.ToString();
            lane.Semaphores.Add(entry);
        }
    }
    // Along-lane distance of the locator nearest the lane and the curves after it (the walker's
    // s_locator rule: a light counts only within 60 deg of the travel direction unless none does;
    // before the lane's first point, onto its first segment's extension).
    static double? Locate(GraphLane lane, PrefabPart part, (Vector2 p, Vector2 axis)[] locators, string type)
    {
        if (locators.Length == 0) return null;
        var chains = new List<List<Vector2>>();
        void Chain(GraphLane l, List<Vector2> so, int depth)
        {
            var pts = so.Concat(l.Points.Skip(so.Count == 0 ? 0 : 1).Select(Lane.Flat)).ToList();
            var nexts = l.Next.Select(n => n.To).Where(n => n.Part == part).ToList();
            if (nexts.Count == 0 || depth > 12) {chains.Add(pts);return;}
            foreach (var n in nexts) Chain(n, pts, depth + 1);
        }
        Chain(lane, new(), 0);
        (double along, double lateral) near = (0, double.PositiveInfinity);
        for (int pass = 0; pass < 2 && double.IsInfinity(near.lateral); ++pass)
        foreach (var pts in chains)
        {
            var arc = new double[pts.Count];
            for (int i = 1; i < pts.Count; ++i) arc[i] = arc[i - 1] + Vector2.Distance(pts[i - 1], pts[i]);
            foreach (var (p, axis) in locators)
            for (int i = 0; i + 1 < pts.Count; ++i)
            {
                var a = pts[i];var ab = pts[i + 1] - a;
                float length2 = ab.LengthSquared();
                if (length2 <= 0) continue;
                if (pass == 0 && type == "traffic_light" && Vector2.Dot(Vector2.Normalize(ab), axis.LengthSquared() > 1e-6f ? Vector2.Normalize(axis) : Vector2.Zero) < .5f) continue;
                float t = Math.Clamp(Vector2.Dot(p - a, ab) / length2, i == 0 ? float.NegativeInfinity : 0, 1);
                double lateral = Vector2.Distance(p, a + t * ab);
                if (lateral < near.lateral) near = (arc[i] + t * (arc[i + 1] - arc[i]), lateral);
            }
        }
        return double.IsInfinity(near.lateral) ? null : near.along;
    }

    public byte[] Write(string source, double length, Vector2 start, Vector2 goal, string gameVersion, string? endReason)
    {
        static double R(double v) => Math.Round(v, 2);
        using var stream = new MemoryStream();
        using (var w = new Utf8JsonWriter(stream))
        {
            w.WriteStartObject();
            w.WriteString("format", "ets2-lane-graph");
            w.WriteNumber("version", 1);
            w.WriteString("frame_id", "world");
            w.WriteString("created", DateTime.UtcNow.ToString("yyyy-MM-ddTHH:mm:ss.fffZ", CultureInfo.InvariantCulture));
            w.WriteString("game_version", gameVersion);
            w.WriteStartObject("route");
            w.WriteString("source", source);
            w.WriteNumber("length_m", R(length));
            w.WriteStartArray("start");w.WriteNumberValue(R(start.X));w.WriteNumberValue(R(start.Y));w.WriteEndArray();
            w.WriteStartArray("goal");w.WriteNumberValue(R(goal.X));w.WriteNumberValue(R(goal.Y));w.WriteEndArray();
            if (endReason is not null) w.WriteString("end_reason", endReason);
            w.WriteEndObject();
            w.WriteNumber("branch_m", BranchLength);
            // A car-only booth can be absent from the truck graph. Keep its
            // independent gate line for SIL wrong-booth and clearance checks.
            w.WriteStartArray("toll_booths");
            foreach (var part in prefabs.Values)
            {
                var view = part.View;
                if (!view.D.Semaphores.Any(s => world.Resolve(s) is SemaphoreType.BarrierManualTimed or SemaphoreType.BarrierAutomatic)) continue;
                for (int k = 0; k < view.N; ++k)
                foreach (var booth in LaneWalker.PlazaBooths(world, view, k, -1))
                {
                    var type = world.Resolve(booth.Semaphore);
                    if (type is not (SemaphoreType.BarrierManualTimed or SemaphoreType.BarrierAutomatic)) continue;
                    var h = view.Direction(booth.Curve, 0);
                    JsonSerializer.Serialize(w, new {prefab = Hex(view.Prefab.Uid), semaphore = booth.Semaphore.SemaphoreId,
                        semaphore_type = type.ToString(), usable = LaneWalker.Usable(world, booth),
                        x = booth.At.X, y = booth.At.Y, yaw = Math.Atan2(h.Y, h.X), curve = booth.Curve, entry = k});
                }
            }
            w.WriteEndArray();
            w.WriteStartArray("lanes");
            foreach (var l in Lanes)
            {
                double len = 0;
                for (int i = 1; i < l.Points.Count; ++i) len += Vector3.Distance(l.Points[i - 1], l.Points[i]);
                l.Length = len;
                w.WriteStartObject();
                w.WriteString("id", l.Id);
                w.WriteString("kind", l.Kind);
                w.WriteString("item", Hex(l.Item));
                w.WriteNumber("rank", l.Rank);
                w.WriteNumber("lanes_in_group", l.Group);
                w.WriteBoolean("on_route", l.OnRoute);
                // Added field: the lane belongs to the strip's own items (every lane of its roads, the
                // curves from a prefab's entry to its exit on the strip). on_route is narrower (lanes_ok):
                // before a lane the route must change into, a whole road can have no on_route lane.
                w.WriteBoolean("route_item", !l.Branch);
                w.WriteNumber("width_m", R(l.Width));
                w.WriteString("class", l.Class);
                w.WriteNumber("speed_mps", R(l.Speed));
                w.WriteBoolean("small_vehicles_only", l.Part is PrefabPart curves && !curves.View.Valid(l.Curve));
                w.WriteNumber("length_m", R(len));
                if (l.Curveless) w.WriteBoolean("curveless", true);
                // Added field (P1-7): a wall the game puts across this lane for the player only (AI traffic
                // drives through; PlayerLimiters.cs): where (2D arc length from the lane start, as the
                // semaphores' s), its scheme name and uid. The links stay: AI traffic uses the lane.
                if (world.Limiters.FirstCrossing(l.Points) is {} wall)
                {
                    double s = 0;
                    for (int i = 1; i <= wall.Index; ++i) s += Vector2.Distance(Lane.Flat(l.Points[i - 1]), Lane.Flat(l.Points[i]));
                    s += wall.T * Vector2.Distance(Lane.Flat(l.Points[wall.Index]), Lane.Flat(l.Points[wall.Index + 1]));
                    w.WriteStartObject("player_blocked");
                    w.WriteNumber("s", R(s));w.WriteString("scheme", wall.Scheme);w.WriteString("wall", Hex(wall.Uid));
                    w.WriteEndObject();
                    ++PlayerBlocked;
                }
                w.WriteStartArray("points");
                foreach (var p in l.Points) {w.WriteStartArray();w.WriteNumberValue(R(p.X));w.WriteNumberValue(R(-p.Z));w.WriteNumberValue(R(p.Y));w.WriteEndArray();}
                w.WriteEndArray();
                w.WriteStartArray("next");foreach (var n in l.Next) w.WriteStringValue(n.To.Id);w.WriteEndArray();
                if (l.Next.Any(n => n.Offset > 0)) {w.WriteStartArray("next_offset_m");foreach (var n in l.Next) w.WriteNumberValue(R(n.Offset));w.WriteEndArray();}
                w.WriteStartArray("prev");foreach (var p in l.Prev) w.WriteStringValue(p.Id);w.WriteEndArray();
                if (l.Left is null) w.WriteNull("left"); else w.WriteString("left", l.Left.Id);
                if (l.Right is null) w.WriteNull("right"); else w.WriteString("right", l.Right.Id);
                w.WritePropertyName("semaphores");
                w.WriteStartArray();
                foreach (var s in l.Semaphores) ((JsonObject)s).WriteTo(w);
                w.WriteEndArray();
                w.WriteEndObject();
            }
            w.WriteEndArray();
            w.WriteStartArray("entries");foreach (var l in Entries) w.WriteStringValue(l.Id);w.WriteEndArray();
            w.WriteStartArray("exits");foreach (var l in Exits) w.WriteStringValue(l.Id);w.WriteEndArray();
            w.WriteEndObject();
        }
        return stream.ToArray();
    }
}
