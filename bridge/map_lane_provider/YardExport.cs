using System.Diagnostics;
using System.Globalization;
using System.Numerics;
using System.Text;
using System.Text.Json;
using TruckLib.Models.Ppd;
using TruckLib.ScsMap;

// --export-yard: company yards as the yard files of docs/42 (contract C6, version 1), one JSON per company item.
// --export-yard-catalog <file.csv>: one row per company item of the whole map and a summary on stdout.
// --yard-selftest: the geometry and spot rules on synthetic input (no game files).
// Moved from research/yard_parking (S24): extract/Program.cs (spots, UI map points, trigger points, the descriptor
// placed by the origin node like PrefabView, the roads and curves around) and make_scenarios.py (polygon loops,
// entrance rule, inward normal). Coordinates are the ROS world plane [SCS X, -SCS Z], absolute.
// - Spots: the Company item's SpawnPoints. Position and rotation are the spot node's: the trailer's rear end, the
//   yaw from its rear towards its nose (research A1). Difficulty from the flags (1 easy, 2 medium, 3 hard), null on
//   Load spots, rigid where the descriptor's spawn point at the spot is UnloadRigid. Trailer length from the flags
//   (value + 14 m; 15 unlimited: null).
// - Outlines: the UI map polygons coloured Light (the yard floor, drawn over roads); obstacles: every other polygon.
//   The colour is a bit set (None 0, Light 1, Dark 2, Green 4); TruckLib.Models also reads a fourth bit into it, so
//   9 is Light and 10, 12 are Dark, Green (newer descriptors: car_factory_01_at, farm_family_01_at, ika_01_de,
//   supermarket_01_at ...). yard_roads: the UI map lines inside the yard.
// - Entrances: control nodes joined to a road or another prefab, then UI map exit points without neighbours, within
//   3 m of an outline and with a road or another prefab's nav curve within 15 m. The entrance is the nearest point of
//   the outline; yaw_in the outline normal pointing into it. Entrances within 2 m of an earlier one are dropped.
//   A yard without one within 3 m takes those within 10 m (the exit point of construction sites, the NBFC depot and
//   some quarries lies 3.4-9.5 m off the floor polygon); outline_gap_m tells how far the candidate was.
// - Gates: map Gate items within 30 m of an outline (or inside); triggers: the descriptor's TriggerPoints placed.
static class YardExport
{
    const double OnOutlineM = 3, WideOutlineM = 10, TrafficM = 15, GateM = 30, ProbeM = 2, SameEntranceM = 2, SpotMatchM = .1;
    // Prefabs whose curves may pass within the traffic reach: those with a node this near (cells of the item index).
    const float PrefabReachM = 500;

    public static bool Handles(Dictionary<string, string> options) => options.ContainsKey("--export-yard") || options.ContainsKey("--export-yard-catalog");

    public readonly record struct XY(double X, double Y)
    {
        public static XY operator +(XY a, XY b) => new(a.X + b.X, a.Y + b.Y);
        public static XY operator -(XY a, XY b) => new(a.X - b.X, a.Y - b.Y);
        public static XY operator *(XY a, double k) => new(a.X * k, a.Y * k);
        public double Length => Math.Sqrt(X * X + Y * Y);
        public static double Distance(XY a, XY b) => (a - b).Length;
        public static XY Of(Vector3 v) => new(v.X, -v.Z);
        public Vector3 Game => new((float)X, 0, -(float)Y);
        public double[] Json => [Math.Round(X, 3), Math.Round(Y, 3)];
    }
    public record Candidate(XY At, string How, ulong? Node, ulong? Joins);
    public record Entrance(XY At, double YawIn, string How, ulong? Node, ulong? Joins, XY Point, int Outline, double Gap);

    // ---- rules on plain data (the self test runs them on synthetic input) ----

    // Angle in (-pi, pi].
    public static double Wrap(double a) {a = Math.IEEERemainder(a, Math.Tau);return a <= -Math.PI ? a + Math.Tau : a;}
    // Heading in the ROS world plane of a node rotation's forward axis (SCS -Z).
    public static double Yaw(Quaternion q) {var f = Vector3.Transform(-Vector3.UnitZ, q);return Wrap(Math.Atan2(-f.Z, f.X));}
    public static string Snake(string name)
    {
        var sb = new StringBuilder();
        for (int i = 0; i < name.Length; ++i)
        {
            if (char.IsUpper(name[i]) && i > 0) sb.Append('_');
            sb.Append(char.ToLowerInvariant(name[i]));
        }
        return sb.ToString();
    }
    public static string? Difficulty(CompanySpawnPoint s, bool rigid) => s.DepotType == CompanyDepotType.Load ? null : rigid ? "rigid" : s.Difficulty switch
    {
        CompanyUnloadDifficulty.Easy => "easy", CompanyUnloadDifficulty.Medium => "medium", CompanyUnloadDifficulty.Hard => "hard", _ => null,
    };
    // TruckLib gives the flag value + 14 m, and 0 for the unlimited value 15.
    public static int? TrailerLength(CompanySpawnPoint s) => s.TrailerLength == 0 ? null : s.TrailerLength;

    // A UI map colour of the yard floor: Light, whatever the fourth bit.
    public static bool FloorColour(int colour) => (colour & 7) == (int)CustomColor.Light;

    // Closed loops of the UI map polygon points (make_scenarios.polygons): from each polygon point not yet in a loop,
    // step to its first polygon neighbour other than the point just left, until a point repeats; 3 points or more.
    public static List<List<int>> Loops(IReadOnlyList<bool> polygon, IReadOnlyList<int[]> neighbours)
    {
        var seen = new HashSet<int>();var loops = new List<List<int>>();
        for (int i = 0; i < polygon.Count; ++i)
        {
            if (!polygon[i] || seen.Contains(i)) continue;
            var loop = new List<int>();int current = i, previous = -1;
            while (!loop.Contains(current))
            {
                loop.Add(current);
                int next = neighbours[current].FirstOrDefault(n => n >= 0 && n < polygon.Count && polygon[n] && n != previous, -1);
                if (next < 0) break;
                previous = current;current = next;
            }
            seen.UnionWith(loop);
            if (loop.Count >= 3) loops.Add(loop);
        }
        return loops;
    }
    // The UI map lines (points that are not polygon points; a segment where either point names the other) as
    // polylines, chained through points with exactly two segments; a closed chain repeats its first point.
    public static List<List<int>> Chains(IReadOnlyList<bool> polygon, IReadOnlyList<int[]> neighbours)
    {
        var adjacent = new SortedDictionary<int, SortedSet<int>>();
        void Link(int a, int b) {if (!adjacent.TryGetValue(a, out var s)) adjacent[a] = s = new();s.Add(b);}
        for (int i = 0; i < polygon.Count; ++i)
            if (!polygon[i])
                foreach (var n in neighbours[i])
                    if (n >= 0 && n < polygon.Count && n != i && !polygon[n]) {Link(i, n);Link(n, i);}
        var used = new HashSet<(int, int)>();var chains = new List<List<int>>();
        static (int, int) Edge(int a, int b) => a < b ? (a, b) : (b, a);
        List<int> Walk(int start, int next)
        {
            var chain = new List<int> {start};int previous = start, current = next;
            used.Add(Edge(start, next));
            while (true)
            {
                chain.Add(current);
                if (adjacent[current].Count != 2 || current == start) break;
                int after = adjacent[current].First(x => x != previous);
                if (!used.Add(Edge(current, after))) break;
                previous = current;current = after;
            }
            return chain;
        }
        foreach (var (a, links) in adjacent)
            if (links.Count != 2) foreach (var b in links) if (!used.Contains(Edge(a, b))) chains.Add(Walk(a, b));
        foreach (var (a, links) in adjacent)
            foreach (var b in links) if (!used.Contains(Edge(a, b))) chains.Add(Walk(a, b));   // closed chains
        return chains;
    }
    // Nearest outline edge to p (the first of equals, in outline and edge order): distance, foot, edge direction, outline.
    public static (double Distance, XY Foot, XY Direction, int Outline)? NearestEdge(IReadOnlyList<List<XY>> outlines, XY p)
    {
        (double, XY, XY, int)? best = null;
        for (int k = 0; k < outlines.Count; ++k)
        {
            var poly = outlines[k];
            for (int i = 0; i < poly.Count; ++i)
            {
                XY a = poly[i], d = poly[(i + 1) % poly.Count] - a;
                double dd = d.X * d.X + d.Y * d.Y;
                if (dd == 0) continue;
                double t = Math.Clamp(((p.X - a.X) * d.X + (p.Y - a.Y) * d.Y) / dd, 0, 1);
                var foot = a + d * t;
                double distance = XY.Distance(p, foot);
                if (best is null || distance < best.Value.Item1) best = (distance, foot, d, k);
            }
        }
        return best;
    }
    // Even-odd rule.
    public static bool Inside(IReadOnlyList<XY> poly, XY p)
    {
        bool inside = false;
        for (int i = 0, j = poly.Count - 1; i < poly.Count; j = i++)
            if ((poly[i].Y > p.Y) != (poly[j].Y > p.Y) && p.X < (poly[j].X - poly[i].X) * (p.Y - poly[i].Y) / (poly[j].Y - poly[i].Y) + poly[i].X) inside = !inside;
        return inside;
    }
    // 0 inside an outline, else the distance to the nearest outline edge (infinite without outlines).
    public static double OutlineDistance(IReadOnlyList<List<XY>> outlines, XY p) =>
        outlines.Any(o => Inside(o, p)) ? 0 : NearestEdge(outlines, p)?.Distance ?? double.PositiveInfinity;
    // The entrance rule (make_scenarios.gate, every candidate instead of the first): within 3 m of an outline, else
    // (none there) within 10 m. Miss, when none is found: no_outline, no_candidate, off_outline (no candidate within
    // 10 m of an outline), no_traffic (no road or curve within 15 m of those that are).
    public static (List<Entrance> Entrances, string? Miss) Entrances(IReadOnlyList<List<XY>> outlines, IReadOnlyList<Candidate> candidates, Func<XY, bool> traffic)
    {
        var strict = Entrances(outlines, candidates, traffic, OnOutlineM);
        if (strict.Entrances.Count > 0 || strict.Miss is "no_outline" or "no_candidate") return strict;
        var wide = Entrances(outlines, candidates, traffic, WideOutlineM);
        // Still none: the strict miss when candidates were on the outline (no traffic there), else the wide one.
        return wide.Entrances.Count == 0 && strict.Miss == "no_traffic" ? strict : wide;
    }
    public static (List<Entrance> Entrances, string? Miss) Entrances(IReadOnlyList<List<XY>> outlines, IEnumerable<Candidate> candidates, Func<XY, bool> traffic, double reach)
    {
        var found = new List<Entrance>();
        bool any = false, on = false;
        foreach (var c in candidates)
        {
            any = true;
            if (NearestEdge(outlines, c.At) is not {} e || e.Distance > reach) continue;
            on = true;
            if (!traffic(c.At)) continue;
            var n = new XY(-e.Direction.Y, e.Direction.X) * (1 / e.Direction.Length);
            if (!Inside(outlines[e.Outline], e.Foot + n * ProbeM)) n *= -1;
            if (found.Any(f => XY.Distance(f.At, e.Foot) < SameEntranceM)) continue;
            found.Add(new(e.Foot, Wrap(Math.Atan2(n.Y, n.X)), c.How, c.Node, c.Joins, c.At, e.Outline, e.Distance));
        }
        string? miss = found.Count > 0 ? null : outlines.Count == 0 ? "no_outline" : !any ? "no_candidate" : !on ? "off_outline" : "no_traffic";
        return (found, miss);
    }

    // ---- the map ----

    // Sampled roads and prefab curves (research Context: a road every 2 m or less along its reference line, a curve
    // in max(2, ceil(length / 2)) steps), cached by item.
    sealed class Samples(World world)
    {
        public sealed record Shape(List<(int Curve, XY[] Points)> Curves, double MinX, double MinY, double MaxX, double MaxY);
        readonly Dictionary<ulong, XY[]?> roads = new();
        readonly Dictionary<ulong, Shape?> prefabs = new();
        public XY[]? Road(Road r)
        {
            if (roads.TryGetValue(r.Uid, out var cached)) return cached;
            if (r.Node is null || r.ForwardNode is null) return roads[r.Uid] = null;
            float length = r.Length > 0 ? r.Length : Vector3.Distance(r.Node.Position, r.ForwardNode.Position);
            int steps = Math.Max(2, (int)Math.Ceiling(length / 2));
            return roads[r.Uid] = Enumerable.Range(0, steps + 1).Select(k => XY.Of(r.InterpolateCurve((float)k / steps).Position)).ToArray();
        }
        public Shape? Prefab(Prefab p)
        {
            if (prefabs.TryGetValue(p.Uid, out var cached)) return cached;
            var view = PrefabView.Of(world, p, curves: false);
            if (view is null) return prefabs[p.Uid] = null;
            var curves = new List<(int, XY[])>();
            double minX = double.PositiveInfinity, minY = double.PositiveInfinity, maxX = double.NegativeInfinity, maxY = double.NegativeInfinity;
            for (int c = 0; c < view.D.NavCurves.Count; ++c)
            {
                int steps = Math.Max(2, (int)Math.Ceiling(view.D.NavCurves[c].Length / 2));
                var points = Enumerable.Range(0, steps + 1).Select(k => XY.Of(view.Point(c, (float)k / steps))).ToArray();
                foreach (var q in points) {minX = Math.Min(minX, q.X);minY = Math.Min(minY, q.Y);maxX = Math.Max(maxX, q.X);maxY = Math.Max(maxY, q.Y);}
                curves.Add((c, points));
            }
            return prefabs[p.Uid] = new(curves, minX, minY, maxX, maxY);
        }
        // A road, or a nav curve of a prefab other than self, closer than reach to p.
        public bool Near(XY p, ulong self, double reach)
        {
            var at = p.Game;
            foreach (var r in world.Index.Roads(at))
                if (Road(r) is {} points && points.Any(q => XY.Distance(p, q) < reach)) return true;
            foreach (var other in world.Index.Prefabs(at, PrefabReachM))
            {
                if (other.Uid == self || Prefab(other) is not {} s) continue;
                if (p.X < s.MinX - reach || p.X > s.MaxX + reach || p.Y < s.MinY - reach || p.Y > s.MaxY + reach) continue;
                if (s.Curves.Any(c => c.Points.Any(q => XY.Distance(p, q) < reach))) return true;
            }
            return false;
        }
        // Roads and other prefabs' curves with a sample within radius of centre (the yard file's nearby).
        public (List<XY[]> Roads, List<XY[]> Curves) Around(XY centre, ulong self, double radius)
        {
            var roadsFound = new SortedDictionary<ulong, XY[]>();var seen = new HashSet<ulong>();
            double reach = radius + 64;
            for (double dx = -reach; dx <= reach + 32; dx += 64)
            for (double dy = -reach; dy <= reach + 32; dy += 64)
                foreach (var r in world.Index.Roads((centre + new XY(dx, dy)).Game))
                    if (seen.Add(r.Uid) && Road(r) is {} points && points.Any(q => XY.Distance(centre, q) <= radius)) roadsFound[r.Uid] = points;
            var curves = new List<(ulong, int, XY[])>();
            foreach (var p in world.Index.Prefabs(centre.Game, (float)radius + 400))
            {
                if (p.Uid == self || Prefab(p) is not {} s) continue;
                foreach (var (c, points) in s.Curves) if (points.Any(q => XY.Distance(centre, q) <= radius)) curves.Add((p.Uid, c, points));
            }
            return (roadsFound.Values.ToList(), curves.OrderBy(x => x.Item1).ThenBy(x => x.Item2).Select(x => x.Item3).ToList());
        }
    }

    record Spot(int Index, CompanySpawnPoint S, string? PpdType, XY At, double Z, double Yaw)
    {
        public bool Rigid => PpdType == "unload_rigid";
    }
    sealed record Yard(Company Company, Prefab Prefab, PrefabView? View, string? Descriptor, List<Spot> Spots, List<List<XY>> Outlines, List<List<XY>> Obstacles,
        List<List<XY>> Roads, List<Entrance> Entrances, string? Miss, int LightWithoutRoadOver)
    {
        public string Name => $"{Company.CompanyName}_{Company.CityName}_{Prefab.Uid:x16}";
        public bool HasCurves => View?.D.NavCurves.Count > 0;
    }

    static readonly HashSet<SpawnPointType> CompanySpawnTypes = [SpawnPointType.Trailer, SpawnPointType.LongTrailer, SpawnPointType.UnloadEasy, SpawnPointType.UnloadMedium,
        SpawnPointType.UnloadHard, SpawnPointType.UnloadRigid, SpawnPointType.Custom, SpawnPointType.CompanyUnload, SpawnPointType.TrailerSpawn];

    static Yard Build(World world, Samples samples, Company c)
    {
        var prefab = (Prefab)c.Prefab;
        var view = PrefabView.Of(world, prefab, curves: false);
        var d = view?.D;
        // The descriptor's company spawn points at each spot (the same place to 0.00 m in the research).
        var ppd = d is null ? [] : d.SpawnPoints.Where(s => CompanySpawnTypes.Contains(s.Type)).Select(s => (Type: Snake(s.Type.ToString()), At: XY.Of(view!.ToWorld(s.Position)))).ToList();
        var spots = c.SpawnPoints.Select((s, i) =>
        {
            var at = XY.Of(s.Node.Position);
            var match = ppd.Where(x => XY.Distance(x.At, at) <= SpotMatchM).OrderBy(x => XY.Distance(x.At, at)).Select(x => x.Type).FirstOrDefault();
            return new Spot(i, s, match, at, s.Node.Position.Y, Yaw(s.Node.Rotation));
        }).ToList();
        var outlines = new List<List<XY>>();var obstacles = new List<List<XY>>();var roads = new List<List<XY>>();
        var entrances = new List<Entrance>();
        string? miss = "no_descriptor";
        int lightWithoutRoadOver = 0;
        if (view is not null && d is not null)
        {
            var points = d.MapPoints;
            var at = points.Select(m => XY.Of(view.ToWorld(m.Position))).ToList();
            var polygon = points.Select(m => m.RoadSize == RoadSize.Polygon).ToList();
            var neighbours = points.Select(m => m.Neighbors.Select(n => (int)n).ToArray()).ToList();
            foreach (var loop in Loops(polygon, neighbours))
            {
                var first = points[loop[0]];
                bool light = FloorColour((int)first.Color);
                if (light && !first.RoadOver) ++lightWithoutRoadOver;
                (light ? outlines : obstacles).Add(loop.Select(k => at[k]).ToList());
            }
            roads = Chains(polygon, neighbours).Select(chain => chain.Select(k => at[k]).ToList()).ToList();
            var candidates = new List<Candidate>();
            for (int i = 0; i < prefab.Nodes.Count; ++i)
            {
                var node = prefab.Nodes[i];
                var other = node.ForwardItem is not null && node.ForwardItem != prefab ? node.ForwardItem : node.BackwardItem is not null && node.BackwardItem != prefab ? node.BackwardItem : null;
                if (other is Road or Prefab) candidates.Add(new(XY.Of(node.Position), other is Road ? "node_joins_road" : "node_joins_prefab", node.Uid, other.Uid));
            }
            for (int i = 0; i < points.Count; ++i)
                if (!polygon[i] && points[i].PrefabExit && neighbours[i].Length == 0) candidates.Add(new(at[i], "prefab_exit", null, null));
            (entrances, miss) = Entrances(outlines, candidates, p => samples.Near(p, prefab.Uid, TrafficM));
        }
        return new(c, prefab, view, world.DescriptorPath(prefab), spots, outlines, obstacles, roads, entrances, miss, lightWithoutRoadOver);
    }

    static string Hex(ulong uid) => uid.ToString("x16");
    static double R(double v, int digits = 3) => Math.Round(v, digits);
    static double[][] Line(IEnumerable<XY> points) => points.Select(p => p.Json).ToArray();

    static object Json(Yard y, List<Gate> gates, (List<XY[]> Roads, List<XY[]> Curves) nearby, double nearbyRadius, string gameVersion)
    {
        var c = y.Company;
        var v = y.View;
        return new
        {
            format = "ets2-yard", version = 1, frame_id = "world",
            created = DateTime.UtcNow.ToString("yyyy-MM-ddTHH:mm:ss.fffZ", CultureInfo.InvariantCulture), game_version = gameVersion,
            company = c.CompanyName.ToString(), city = c.CityName.ToString(), company_item_uid = Hex(c.Uid), prefab_uid = Hex(y.Prefab.Uid),
            descriptor = y.Descriptor, model = y.Prefab.Model.ToString(),
            company_point = XY.Of(c.Node.Position).Json, height_m = R(c.Node.Position.Y),
            spots = y.Spots.Select(s => new
            {
                index = s.Index, uid = Hex(s.S.Node.Uid), depot = s.S.DepotType == CompanyDepotType.Load ? "load" : "unload", difficulty = Difficulty(s.S, s.Rigid),
                trailer_length_m = TrailerLength(s.S), trailer_type = Snake(s.S.TrailerType.ToString()), x = R(s.At.X), y = R(s.At.Y), z = R(s.Z), yaw = R(s.Yaw, 6),
                ppd_type = s.PpdType,
            }).ToList(),
            outlines = y.Outlines.Select(Line).ToList(),
            obstacles = y.Obstacles.Select(Line).ToList(),
            yard_roads = y.Roads.Select(Line).ToList(),
            entrances = y.Entrances.Select(e => new
            {
                x = R(e.At.X), y = R(e.At.Y), yaw_in = R(e.YawIn, 6), how = e.How, node_uid = e.Node is ulong n ? Hex(n) : null, joins_uid = e.Joins is ulong j ? Hex(j) : null,
                point = e.Point.Json, outline = e.Outline, outline_gap_m = R(e.Gap, 2),
            }).ToList(),
            gates = gates.Select(g => new
            {
                uid = Hex(g.Uid), x = R(g.Node.Position.X), y = R(-g.Node.Position.Z), yaw = R(Yaw(g.Node.Rotation), 6), type = Snake(g.Type.ToString()), model = g.Model.ToString(),
            }).ToList(),
            triggers = v is null ? [] : v.D.TriggerPoints.Select(t =>
            {
                var at = XY.Of(v.ToWorld(t.Position));
                return (object)new {action = t.Action.ToString(), x = R(at.X), y = R(at.Y), range_m = R(t.Range), manual = t.ManualActivation, id = t.TriggerId, sphere = t.SphereTrigger,
                    neighbors = t.Neighbors.Select(n => (int)n).ToArray()};
            }).ToList(),
            nearby = new {radius_m = nearbyRadius, roads = nearby.Roads.Select(Line).ToList(), curves = nearby.Curves.Select(Line).ToList()},
        };
    }

    static ulong ParseHex(string text) => ulong.Parse(text.StartsWith("0x") ? text[2..] : text, NumberStyles.HexNumber, CultureInfo.InvariantCulture);

    public static int Run(Dictionary<string, string> options, string game)
    {
        var watch = Stopwatch.StartNew();
        bool export = options.ContainsKey("--export-yard");
        string? catalog = options.GetValueOrDefault("--export-yard-catalog");
        string? outDir = options.GetValueOrDefault("--out");
        if (export && outDir is null) throw new ArgumentException("--export-yard needs --out <folder>");
        double nearbyRadius = options.TryGetValue("--nearby-radius-m", out var nr) ? double.Parse(nr, CultureInfo.InvariantCulture) : 160;
        var uids = options.TryGetValue("--prefab-uid", out var u) ? u.Split(',', StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries).Select(ParseHex).ToHashSet() : [];
        // --company name.city (or name alone: every city), comma separated.
        var names = options.TryGetValue("--company", out var cn) ? cn.Split(',', StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries)
            .Select(x => {var k = x.Split('.', 2);return (Name: k[0], City: k.Length > 1 ? k[1] : null);}).ToList() : [];
        (XY At, double Radius)? near = null;
        if (options.TryGetValue("--near", out var nearText))
        {
            var v = nearText.Split(',').Select(x => double.Parse(x, CultureInfo.InvariantCulture)).ToArray();
            if (v.Length != 2) throw new ArgumentException("--near takes x,y (ROS world, m); the radius is --radius-m");
            double radius = options.TryGetValue("--radius-m", out var rt) ? double.Parse(rt, CultureInfo.InvariantCulture) : 300;
            if (!(radius > 0)) throw new ArgumentException("--radius-m must be > 0");
            near = (new(v[0], v[1]), radius);
        }
        if (export && uids.Count == 0 && names.Count == 0 && near is null) throw new ArgumentException("--export-yard needs --prefab-uid <hex>[,...], --company <company>.<city>[,...] or --near x,y");

        using var world = new World(game);
        // Only --near: the sectors around it (a point every 2 km over the square, so none is skipped); else the whole map.
        if (catalog is null && uids.Count == 0 && names.Count == 0 && near is {} area)
        {
            double reach = area.Radius + 500;
            var points = new List<Vector3>();
            for (double dx = -reach; ; dx = Math.Min(dx + 2000, reach))
            {
                for (double dy = -reach; ; dy = Math.Min(dy + 2000, reach)) {points.Add((area.At + new XY(dx, dy)).Game);if (dy >= reach) break;}
                if (dx >= reach) break;
            }
            world.Require(points, 0);
        }
        else world.RequireAll();
        double mapMs = watch.Elapsed.TotalMilliseconds;
        var samples = new Samples(world);
        var companies = world.Map.MapItems.Values.OfType<Company>().Where(c => c.Prefab is Prefab && c.Node is not null)
            .OrderBy(c => c.CompanyName.ToString(), StringComparer.Ordinal).ThenBy(c => c.CityName.ToString(), StringComparer.Ordinal).ThenBy(c => c.Uid).ToList();
        var allGates = world.Map.MapItems.Values.OfType<Gate>().Where(g => g.Node is not null).OrderBy(g => g.Uid).ToList();
        List<Gate> GatesOf(Yard y)
        {
            if (y.Outlines.Count == 0) return [];
            var all = y.Outlines.SelectMany(o => o).ToList();
            double minX = all.Min(p => p.X) - GateM, maxX = all.Max(p => p.X) + GateM, minY = all.Min(p => p.Y) - GateM, maxY = all.Max(p => p.Y) + GateM;
            return allGates.Where(g =>
            {
                var at = XY.Of(g.Node.Position);
                return at.X >= minX && at.X <= maxX && at.Y >= minY && at.Y <= maxY && OutlineDistance(y.Outlines, at) <= GateM;
            }).ToList();
        }

        if (export)
        {
            Directory.CreateDirectory(outDir!);
            var gameVersion = LaneGraphExport.GameVersion(game);
            var chosen = companies.Where(c => uids.Contains(c.Prefab.Uid)
                || names.Any(n => string.Equals(n.Name, c.CompanyName.ToString(), StringComparison.OrdinalIgnoreCase) && (n.City is null || string.Equals(n.City, c.CityName.ToString(), StringComparison.OrdinalIgnoreCase)))
                || near is {} a && XY.Distance(XY.Of(c.Node.Position), a.At) <= a.Radius).ToList();
            foreach (var missing in uids.Where(x => !companies.Any(c => c.Prefab.Uid == x))) Console.Error.WriteLine($"prefab {missing:x16}: no company item on it");
            foreach (var missing in names.Where(n => !chosen.Any(c => string.Equals(n.Name, c.CompanyName.ToString(), StringComparison.OrdinalIgnoreCase)
                && (n.City is null || string.Equals(n.City, c.CityName.ToString(), StringComparison.OrdinalIgnoreCase)))))
                Console.Error.WriteLine($"company {missing.Name}{(missing.City is null ? "" : "." + missing.City)}: not in the map");
            if (chosen.Count == 0) Console.Error.WriteLine("no company item chosen");
            foreach (var c in chosen)
            {
                var y = Build(world, samples, c);
                var gates = GatesOf(y);
                var nearby = samples.Around(XY.Of(c.Node.Position), y.Prefab.Uid, nearbyRadius);
                var file = Path.Combine(outDir!, y.Name + ".json");
                var text = JsonSerializer.Serialize(Json(y, gates, nearby, nearbyRadius, gameVersion));
                RollingLane.Replace(file, text);
                if (y.View is null) Console.Error.WriteLine($"{y.Name}: no usable descriptor ({y.Descriptor ?? "none"}): spots only");
                Console.WriteLine(JsonSerializer.Serialize(new {file, company = c.CompanyName.ToString(), city = c.CityName.ToString(), prefab_uid = Hex(y.Prefab.Uid), descriptor = y.Descriptor,
                    spots = y.Spots.Count, outlines = y.Outlines.Count, obstacles = y.Obstacles.Count, entrances = y.Entrances.Count, entrance_how = y.Entrances.Select(e => e.How).ToList(),
                    entrance_miss = y.Miss, gates = gates.Count, triggers = y.View?.D.TriggerPoints.Count ?? 0, nearby_roads = nearby.Roads.Count, nearby_curves = nearby.Curves.Count, bytes = text.Length}));
            }
        }

        if (catalog is not null)
        {
            var sb = new StringBuilder("company,city,company_item_uid,prefab_uid,descriptor,x,y,load,easy,medium,hard,rigid,entrances,entrance_how,has_nav_curves,outlines,entrance_miss,entrance_gap_m\n");
            var yards = new List<Yard>();
            foreach (var c in companies)
            {
                var y = Build(world, samples, c);
                yards.Add(y);
                int Count(string? difficulty) => y.Spots.Count(s => s.S.DepotType == CompanyDepotType.Unload && Difficulty(s.S, s.Rigid) == difficulty);
                var at = XY.Of(c.Node.Position);
                sb.Append(string.Join(',', c.CompanyName, c.CityName, Hex(c.Uid), Hex(y.Prefab.Uid), y.Descriptor ?? "", R(at.X, 2).ToString(CultureInfo.InvariantCulture), R(at.Y, 2).ToString(CultureInfo.InvariantCulture),
                    y.Spots.Count(s => s.S.DepotType == CompanyDepotType.Load), Count("easy"), Count("medium"), Count("hard"), Count("rigid"),
                    y.Entrances.Count, string.Join(';', y.Entrances.Select(e => e.How).Distinct()), y.HasCurves ? 1 : 0, y.Outlines.Count, y.Miss ?? "",
                    y.Entrances.Count > 0 ? R(y.Entrances.Max(e => e.Gap), 1).ToString(CultureInfo.InvariantCulture) : "")).Append('\n');
            }
            Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(catalog))!);
            RollingLane.Replace(catalog, sb.ToString());
            var unload = yards.SelectMany(y => y.Spots).Where(s => s.S.DepotType == CompanyDepotType.Unload).ToList();
            var without = yards.Where(y => y.Entrances.Count == 0).ToList();
            Console.WriteLine(JsonSerializer.Serialize(new
            {
                catalog, companies = yards.Count,
                load = yards.Sum(y => y.Spots.Count(s => s.S.DepotType == CompanyDepotType.Load)),
                easy = unload.Count(s => Difficulty(s.S, s.Rigid) == "easy"), medium = unload.Count(s => Difficulty(s.S, s.Rigid) == "medium"),
                hard = unload.Count(s => Difficulty(s.S, s.Rigid) == "hard"), rigid = unload.Count(s => s.Rigid), unload_without_difficulty = unload.Count(s => Difficulty(s.S, s.Rigid) is null),
                // Rigid spots by their map flag, and spots without a descriptor spawn point at them.
                rigid_by_flag = unload.Where(s => s.Rigid).GroupBy(s => s.S.Difficulty.ToString()).OrderBy(g => g.Key).ToDictionary(g => g.Key, g => g.Count()),
                rigid_on_load_spots = yards.SelectMany(y => y.Spots).Count(s => s.S.DepotType == CompanyDepotType.Load && s.Rigid),
                spots_without_ppd_point = yards.Sum(y => y.Spots.Count(s => s.PpdType is null)),
                with_entrance = yards.Count - without.Count, without_entrance = without.Count, entrances = yards.Sum(y => y.Entrances.Count),
                with_entrance_beyond_3m = yards.Count(y => y.Entrances.Count > 0 && y.Entrances.All(e => e.Gap > OnOutlineM)),
                companies_by_entrance_how = yards.SelectMany(y => y.Entrances.Select(e => e.How).Distinct()).GroupBy(x => x).OrderBy(g => g.Key).ToDictionary(g => g.Key, g => g.Count()),
                without_entrance_by_miss = without.GroupBy(y => y.Miss ?? "").OrderBy(g => g.Key).ToDictionary(g => g.Key, g => g.Count()),
                without_entrance_by_descriptor = without.GroupBy(y => y.Descriptor ?? "").OrderByDescending(g => g.Count()).ThenBy(g => g.Key, StringComparer.Ordinal).Select(g => new
                {
                    descriptor = g.Key, companies = g.Count(), of = yards.Count(y => (y.Descriptor ?? "") == g.Key),
                    miss = g.GroupBy(y => y.Miss).OrderBy(x => x.Key).ToDictionary(x => x.Key ?? "", x => x.Count()), example = Hex(g.First().Prefab.Uid),
                }).ToList(),
                no_descriptor = yards.Count(y => y.View is null), with_nav_curves = yards.Count(y => y.HasCurves),
                light_polygons_without_road_over = yards.Sum(y => y.LightWithoutRoadOver), gates_near_outlines = yards.Sum(y => GatesOf(y).Count),
                map_ms = Math.Round(mapMs), ms = Math.Round(watch.Elapsed.TotalMilliseconds),
            }, new JsonSerializerOptions {WriteIndented = true}));
        }
        return 0;
    }

    // ---- self test (synthetic input, no game files) ----
    public static int SelfTest()
    {
        int failed = 0;
        void Check(string name, bool ok, string detail = "")
        {
            Console.WriteLine($"{(ok ? "pass" : "FAIL")} {name}{(detail.Length > 0 ? ": " + detail : "")}");
            if (!ok) ++failed;
        }
        static bool Near(double a, double b, double tol = 1e-6) => Math.Abs(a - b) <= tol;
        static string Show(Entrance e) => FormattableString.Invariant($"({e.At.X:F2}, {e.At.Y:F2}) yaw_in {e.YawIn:F4} {e.How}");
        // Map points: a square ring 0-3 (polygon), a triangle 4-6 (polygon), a polygon pair 7-8 (too short), and lines:
        // 9-10-11-12 with a branch 10-13, and a closed line 14-15-16.
        bool[] polygon = [true, true, true, true, true, true, true, true, true, false, false, false, false, false, false, false, false];
        int[][] neighbours = [[1, 3], [0, 2], [1, 3], [2, 0], [5, 6], [4, 6], [5, 4], [8], [7], [10], [9, 11, 13], [10, 12], [11], [], [15], [14, 16], [15, 14]];
        var loops = Loops(polygon, neighbours);
        Check("loops: the ring and the triangle, not the pair", loops.Count == 2 && loops[0].SequenceEqual([0, 1, 2, 3]) && loops[1].SequenceEqual([4, 5, 6]),
            string.Join(" | ", loops.Select(l => string.Join(",", l))));
        var chains = Chains(polygon, neighbours);
        var text = chains.Select(c => string.Join("-", c)).ToList();
        // 13 names nobody but 10 names it: still one segment.
        Check("chains: three from the branch point and the closed line", text.SequenceEqual(["9-10", "10-11-12", "10-13", "14-15-16-14"]), string.Join(" | ", text));
        // Outline 100 x 50 (counter-clockwise); traffic only below it (y < 0).
        var outline = new List<XY> {new(0, 0), new(100, 0), new(100, 50), new(0, 50)};
        Func<XY, bool> below = p => p.Y < 0;
        var candidates = new List<Candidate>
        {
            new(new(50, 25), "node_joins_road", 1, 2),        // inside, 25 m from the outline
            new(new(50, -1), "node_joins_road", 3, 4),        // 1 m below the bottom edge
            new(new(51, -0.5), "prefab_exit", null, null),     // 1 m from the one before: the same entrance
            new(new(0.5, 25), "prefab_exit", null, null),      // on the left edge, no traffic
            new(new(98, -2.5), "prefab_exit", null, null),     // 2.5 m below the bottom edge
        };
        var (found, miss) = Entrances([outline], candidates, below);
        Check("entrances: two, in candidate order", found.Count == 2 && miss is null, $"{found.Count} {miss}");
        if (found.Count == 2)
        {
            Check("entrance: foot on the bottom edge, inward +y", Near(found[0].At.X, 50) && Near(found[0].At.Y, 0) && Near(found[0].YawIn, Math.PI / 2) && found[0].Node == 3 && found[0].How == "node_joins_road",
                Show(found[0]));
            Check("entrance: second foot (98, 0), an exit point", Near(found[1].At.X, 98) && Near(found[1].At.Y, 0) && Near(found[1].YawIn, Math.PI / 2) && found[1].How == "prefab_exit" && found[1].Node is null,
                Show(found[1]));
        }
        var clockwise = Enumerable.Reverse(outline).ToList();
        var (cw, _) = Entrances([clockwise], [candidates[1]], below);
        Check("entrance: inward on a clockwise outline too", cw.Count == 1 && Near(cw[0].YawIn, Math.PI / 2), cw.Count == 1 ? $"{cw[0].YawIn}" : "none");
        Check("miss: off_outline (25 m)", Entrances([outline], [candidates[0]], below).Miss == "off_outline");
        // Nothing within 3 m: within 10 m; a yard with one within 3 m does not take the farther one.
        var (wide, _) = Entrances([outline], [new(new(50, 57), "prefab_exit", null, null)], p => p.Y > 50);
        Check("entrance: 7 m off when none is within 3 m, inward -y", wide.Count == 1 && Near(wide[0].Gap, 7) && Near(wide[0].At.Y, 50) && Near(wide[0].YawIn, -Math.PI / 2),
            wide.Count == 1 ? Show(wide[0]) : "none");
        var (both, _) = Entrances([outline], [new(new(50, 57), "prefab_exit", null, null), candidates[1]], p => p.Y > 50 || p.Y < 0);
        Check("entrance: the 3 m one only when there is one", both.Count == 1 && Near(both[0].Gap, 1), string.Join(", ", both.Select(Show)));
        Check("floor colour: Light with or without the fourth bit", FloorColour(1) && FloorColour(9) && !FloorColour(0) && !FloorColour(2) && !FloorColour(8) && !FloorColour(10) && !FloorColour(12));
        Check("miss: no_traffic", Entrances([outline], [candidates[3]], below).Miss == "no_traffic");
        Check("miss: no_candidate / no_outline", Entrances([outline], [], below).Miss == "no_candidate" && Entrances([], candidates, below).Miss == "no_outline");
        Check("gate reach: inside 0, 20 m out, 40 m out", OutlineDistance([outline], new(50, 25)) == 0 && Near(OutlineDistance([outline], new(50, 70)), 20) && Near(OutlineDistance([outline], new(50, 90)), 40));
        // Spot flags: difficulty bits 0-1, depot bit 2 (load), length bits 4-7 (value + 14 m, 15 unlimited).
        var load = new CompanySpawnPoint(null!, 0b0100u | 15u << 4);
        var medium25 = new CompanySpawnPoint(null!, 2u | 11u << 4);
        var hard = new CompanySpawnPoint(null!, 3u | 15u << 4);
        Check("spot: load has no difficulty, unlimited length null", Difficulty(load, false) is null && TrailerLength(load) is null && Difficulty(load, true) is null);
        Check("spot: unload medium 25 m", Difficulty(medium25, false) == "medium" && TrailerLength(medium25) == 25);
        Check("spot: rigid from the descriptor wins over the flag", Difficulty(hard, true) == "rigid" && Difficulty(hard, false) == "hard");
        Check("names: snake case", Snake("UnloadRigid") == "unload_rigid" && Snake("DumpAndBulk") == "dump_and_bulk" && Snake("Any") == "any" && Snake("TriggerActivated") == "trigger_activated");
        double quarter = Yaw(Quaternion.CreateFromAxisAngle(Vector3.UnitY, MathF.PI / 2));
        Check("yaw: identity faces +y, a quarter turn left faces -x, -pi wraps to pi",
            Near(Yaw(Quaternion.Identity), Math.PI / 2) && Near(Wrap(quarter - Math.PI), 0, 1e-6) && quarter > -Math.PI && quarter <= Math.PI && Wrap(-Math.PI) == Math.PI && Near(Wrap(3 * Math.PI), Math.PI),
            $"{quarter}");
        Console.WriteLine(failed == 0 ? "yard selftest: all passed" : $"yard selftest: {failed} failed");
        return failed == 0 ? 0 : 1;
    }
}
