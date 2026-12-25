using System.Diagnostics;
using System.Globalization;
using System.Numerics;
using System.Reflection;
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
//   Obstacles that are floor after all (S40 mass test, S45; dropped_obstacles with why, obstacle_colors the kept ones'
//   colours): a polygon holding 2 of the 3 points 2, 6.8 and 11.6 m ahead of a spot point (not a custom spawn point)
//   on its axis ("spot": a trailer stands in it), or a point 0.5-4.5 m inside an entrance on its yaw_in axis
//   ("entrance": the truck drives through it), then the spot rule on the custom spawn points ("custom_spot", S45),
//   then a polygon covering 40 % of a spot's rig box, 0.3 m behind to 21.5 m ahead and 3.2 m wide ("spot_box", S45),
//   then the polygon holding the marker ("marker", S45).
// - Entrances: control nodes joined to a road or another prefab, then UI map exit points without neighbours, within
//   3 m of an outline and with a road or another prefab's nav curve within 15 m. The entrance is the nearest point of
//   the outline; yaw_in the outline normal pointing into it. Entrances within 2 m of an earlier one are dropped.
//   A yard without one within 3 m takes those within 10 m (the exit point of construction sites, the NBFC depot and
//   some quarries lies 3.4-9.5 m off the floor polygon); outline_gap_m tells how far the candidate was. When every
//   lane touching the entrance at a node within 10 m heads against yaw_in, yaw_in turns round (yaw_in_by "lanes"; in
//   quarry_sc_03 the candidate is as far from a small Light apron as from the yard floor, and the apron won, S45).
// - Marker (the unload select activation point, research/job_target 9.4): the prefab model's locator comp_off placed
//   like the descriptor; without one the game keeps the company item's own position (0x6E5A80 zeroes the offset,
//   0x6E3EF0 sets it only on comp_off), source company_point.
// - Gates: map Gate items within 30 m of an outline (or inside); triggers: the descriptor's TriggerPoints placed.
// - Entrance lanes (lanes_in, lanes_out; contract C8): YardLanes.cs.
// --export-yard-library <root> [--force] (contract C8): every company item's yard file, companies.csv (the catalog) and
// index.json under <root>/<game version>/, written to <game version>.tmp-<pid> and renamed; nothing when that folder's
// index is this format and version; --force (or a stale folder) moves the old folder to <game version>.old-<time>.
static partial class YardExport
{
    const double OnOutlineM = 3, WideOutlineM = 10, TrafficM = 15, GateM = 30, ProbeM = 2, SameEntranceM = 2, SpotMatchM = .1;
    // Prefabs whose curves may pass within the traffic reach: those with a node this near (cells of the item index).
    const float PrefabReachM = 500;

    public const int IndexVersion = 5;
    static readonly int SurfaceJobs = Math.Clamp(Environment.ProcessorCount / 2, 1, 8);
    public static bool Handles(Dictionary<string, string> options) => options.ContainsKey("--export-yard") || options.ContainsKey("--export-yard-catalog") || options.ContainsKey("--export-yard-library")
        || options.ContainsKey("--export-surface");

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
    public record Entrance(XY At, double YawIn, string How, ulong? Node, ulong? Joins, XY Point, int Outline, double Gap, string YawInBy = "outline");
    // A UI map polygon that is not floor (its first point's colour), and one left out of the obstacles with the rule's name.
    public record Obstacle(List<XY> Points, int Color);
    public record Dropped(List<XY> Points, int Color, string Why);
    public static readonly double[] SpotAxisM = [2, 6.8, 11.6], EntranceAxisM = [0.5, 1.5, 2.5, 3.5, 4.5];
    // The rig box of a spot (trailer and tractor: 0.3 m behind the spot point to 21.5 m ahead, 1.6 m each side) and the
    // share of it a polygon must cover to be dropped as "spot_box" (S45; on 1.62.3.3 no polygon of a yard with an
    // entrance lies between 26 % and 43 %).
    public const double RigBackM = .3, RigFrontM = 21.5, RigHalfM = 1.6, RigShare = .4;
    const double LaneYawM = 10, LaneAgainstCos = -.5;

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

    // The in-game selector opens only when the tractor is over the marker.
    public static string? DropWhy(IReadOnlyList<XY> poly, IEnumerable<(XY At, double Yaw)> spots, IEnumerable<(XY At, double Yaw)> entrances,
        IEnumerable<(XY At, double Yaw)>? customSpots = null, XY? marker = null)
    {
        static XY Ahead(XY at, double yaw, double m) => at + new XY(Math.Cos(yaw), Math.Sin(yaw)) * m;
        foreach (var (at, yaw) in spots)
            if (SpotAxisM.Count(m => Inside(poly, Ahead(at, yaw, m))) >= 2) return "spot";
        foreach (var (at, yaw) in entrances)
            if (EntranceAxisM.Any(m => Inside(poly, Ahead(at, yaw, m)))) return "entrance";
        foreach (var (at, yaw) in customSpots ?? [])
            if (SpotAxisM.Count(m => Inside(poly, Ahead(at, yaw, m))) >= 2) return "custom_spot";
        foreach (var (at, yaw) in spots.Concat(customSpots ?? []))
            if (Overlap(poly, RigBox(at, yaw)) >= RigShare * (RigBackM + RigFrontM) * 2 * RigHalfM) return "spot_box";
        if (marker is XY m && Inside(poly, m)) return "marker";
        return null;
    }
    public static List<XY> RigBox(XY at, double yaw)
    {
        XY f = new(Math.Cos(yaw), Math.Sin(yaw)), l = new(-f.Y, f.X);
        return [at - f * RigBackM - l * RigHalfM, at + f * RigFrontM - l * RigHalfM, at + f * RigFrontM + l * RigHalfM, at - f * RigBackM + l * RigHalfM];
    }
    // Area of a polygon (any shape) inside a convex counter-clockwise one (Sutherland-Hodgman clipping, then the shoelace).
    public static double Overlap(IReadOnlyList<XY> poly, IReadOnlyList<XY> convex)
    {
        var cut = poly.ToList();
        for (int i = 0; i < convex.Count && cut.Count > 0; i++)
        {
            XY a = convex[i], b = convex[(i + 1) % convex.Count];
            double Side(XY p) => (b.X - a.X) * (p.Y - a.Y) - (b.Y - a.Y) * (p.X - a.X);
            XY Cross(XY s, XY e)
            {
                double ds = Side(s), de = Side(e);
                return s + (e - s) * (ds / (ds - de));
            }
            var input = cut; cut = [];
            var prev = input[^1];
            foreach (var cur in input)
            {
                if (Side(cur) >= 0)
                {
                    if (Side(prev) < 0) cut.Add(Cross(prev, cur));
                    cut.Add(cur);
                }
                else if (Side(prev) >= 0) cut.Add(Cross(prev, cur));
                prev = cur;
            }
        }
        double twice = 0;
        for (int i = 0, j = cut.Count - 1; i < cut.Count; j = i++) twice += cut[j].X * cut[i].Y - cut[i].X * cut[j].Y;
        return cut.Count < 3 ? 0 : Math.Abs(twice) / 2;
    }
    public static (List<Obstacle> Kept, List<Dropped> Dropped) Classify(IEnumerable<Obstacle> obstacles, IReadOnlyList<(XY At, double Yaw)> spots, IReadOnlyList<(XY At, double Yaw)> entrances,
        IReadOnlyList<(XY At, double Yaw)>? customSpots = null, XY? marker = null)
    {
        var kept = new List<Obstacle>();var dropped = new List<Dropped>();
        foreach (var o in obstacles)
        {
            if (DropWhy(o.Points, spots, entrances, customSpots, marker) is {} why) dropped.Add(new(o.Points, o.Color, why));
            else kept.Add(o);
        }
        return (kept, dropped);
    }
    // Whether yaw_in turns round: every lane touching at a node within 10 m (lanes_in: the last step, In; lanes_out: the
    // first, reversed) heads against it (cos <= -0.5), and there is one.
    public static bool LanesAgainst(double yawIn, IEnumerable<(XY A, XY B, bool In)> steps)
    {
        int n = 0;
        foreach (var (a, b, into) in steps)
        {
            var d = b - a;
            if (d.Length < 1e-9) continue;
            if ((d.X * Math.Cos(yawIn) + d.Y * Math.Sin(yawIn)) / d.Length * (into ? 1 : -1) > LaneAgainstCos) return false;
            ++n;
        }
        return n > 0;
    }
    static List<Entrance> TurnByLanes(List<Entrance> entrances, List<EntranceLanes> lanes) => entrances.Select((e, i) =>
    {
        if (i >= lanes.Count) return e;
        var steps = lanes[i].In.Where(l => l.Touch == "node" && l.Gap <= LaneYawM && l.Pts.Count >= 2).Select(l => (l.Pts[^2], l.Pts[^1], true))
            .Concat(lanes[i].Out.Where(l => l.Touch == "node" && l.Gap <= LaneYawM && l.Pts.Count >= 2).Select(l => (l.Pts[0], l.Pts[1], false)));
        return LanesAgainst(e.YawIn, steps) ? e with {YawIn = Wrap(e.YawIn + Math.PI), YawInBy = "lanes"} : e;
    }).ToList();
    // The first locator named comp_off (model space), null without one.
    public static Vector3? CompOff(IEnumerable<(string Name, Vector3 Position)> locators)
    {
        foreach (var (name, at) in locators) if (name == "comp_off") return at;
        return null;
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

    record Spot(int Index, CompanySpawnPoint? S, string? PpdType, XY At, double Z, double Yaw)
    {
        public string Depot => S is null ? "service" : S.DepotType == CompanyDepotType.Load ? "load" : "unload";
        public string? Rating => S is null ? null : Difficulty(S, Rigid);
        public bool Rigid => PpdType == "unload_rigid";
    }
    sealed record Yard(Company? Company, string Kind, Prefab Prefab, PrefabView? View, string? Descriptor, List<Spot> Spots, List<List<XY>> Outlines, List<Obstacle> Obstacles,
        List<List<XY>> Roads, List<Entrance> Entrances, string? Miss, int LightWithoutRoadOver, Vector3 MarkerAt, string MarkerSource)
    {
        public Vector3 Anchor => Company?.Node.Position ?? MarkerAt;
        public string Name => Company is null ? $"{Kind}_{Prefab.Uid:x16}" : $"{Company.CompanyName}_{Company.CityName}_{Prefab.Uid:x16}";
        public bool Roadside => Company is null && View is {} v && v.D.Nodes.SelectMany(n => n.InputLines).Any(v.Valid);
        public bool HasCurves => View?.D.NavCurves.Count > 0;
    }

    static readonly HashSet<SpawnPointType> CompanySpawnTypes = [SpawnPointType.Trailer, SpawnPointType.LongTrailer, SpawnPointType.UnloadEasy, SpawnPointType.UnloadMedium,
        SpawnPointType.UnloadHard, SpawnPointType.UnloadRigid, SpawnPointType.Custom, SpawnPointType.CompanyUnload, SpawnPointType.TrailerSpawn];

    static Yard Build(World world, Samples samples, Company c)
    {
        return Build(world, samples, (Prefab)c.Prefab, "company", c);
    }

    static IEnumerable<(Prefab Prefab, string Kind)> ServiceSites(World world)
    {
        foreach (var p in world.Map.MapItems.Values.OfType<Prefab>().OrderBy(p => p.Uid))
        {
            if (world.Site(p) is not {} site || site.Kind is not ("service_station" or "truck_dealer" or "garage" or "recruitment" or "parking" or "gas_station")) continue;
            var v = PrefabView.Of(world, p);
            if (v is null || !v.D.Nodes.SelectMany(n => n.InputLines).Any(v.Valid) ||
                ServiceStop.Supports(site.Kind) && LaneWalker.NeedsApproach(world, p, v, site.Kind)) yield return (p, site.Kind);
        }
    }

    static List<Spot> ServiceSpots(PrefabView? view, string kind)
    {
        var spots = new List<Spot>();
        if (view is null) return spots;
        for (int i = 0; i < view.D.SpawnPoints.Count; ++i)
        {
            var s = view.D.SpawnPoints[i];
            var type = Snake(s.Type.ToString());
            if (type != (kind == "garage" ? "garage_point" : kind)) continue;
            var at = view.ToWorld(s.Position);
            var f = view.Rotate(Vector3.Transform(-Vector3.UnitZ, s.Rotation));
            double yaw = Math.Atan2(-f.Z, f.X), gap = World.LaneSpacing / 2;
            if (view.D.Nodes.SelectMany(n => n.InputLines).Any(view.Valid))
            for (int curve = 0; curve < view.D.NavCurves.Count; ++curve)
            {
                if (!view.Valid(curve)) continue;
                var line = new List<Vector3>();
                ServiceStop.Append(line, view, curve, 0, true);
                for (int j = 1; j < line.Count; ++j)
                {
                    var d = line[j] - line[j-1];
                    if (d.LengthSquared() == 0) continue;
                    var q = line[j-1] + d * Math.Clamp(Vector3.Dot(at - line[j-1], d) / d.LengthSquared(), 0, 1);
                    if (Vector3.Distance(at, q) >= gap) continue;
                    gap = Vector3.Distance(at, q);yaw = Math.Atan2(-d.Z, d.X);
                }
            }
            spots.Add(new(i, null, type, XY.Of(at), at.Y, yaw));
        }
        return spots;
    }

    static Yard Build(World world, Samples samples, Prefab prefab, string kind, Company? c)
    {
        var view = PrefabView.Of(world, prefab, curves: false);
        var d = view?.D;
        // The descriptor's company spawn points at each spot (the same place to 0.00 m in the research).
        var ppd = d is null ? [] : d.SpawnPoints.Where(s => CompanySpawnTypes.Contains(s.Type)).Select(s => (Type: Snake(s.Type.ToString()), At: XY.Of(view!.ToWorld(s.Position)))).ToList();
        var spots = c is null ? ServiceSpots(view, kind) : c.SpawnPoints.Select((s, i) =>
        {
            var at = XY.Of(s.Node.Position);
            var match = ppd.Where(x => XY.Distance(x.At, at) <= SpotMatchM).OrderBy(x => XY.Distance(x.At, at)).Select(x => x.Type).FirstOrDefault();
            return new Spot(i, s, match, at, s.Node.Position.Y, Yaw(s.Node.Rotation));
        }).ToList();
        var outlines = new List<List<XY>>();var obstacles = new List<Obstacle>();var roads = new List<List<XY>>();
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
                var poly = loop.Select(k => at[k]).ToList();
                if (light) outlines.Add(poly);
                else obstacles.Add(new(poly, (int)first.Color));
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
        var marker = c is null ? (At: spots.FirstOrDefault() is {} spot ? new Vector3((float)spot.At.X, (float)spot.Z, -(float)spot.At.Y) : prefab.Nodes[0].Position, Source: "service") :
            view is not null && world.CompOff(prefab) is Vector3 local ? (At: view.ToWorld(local), Source: "comp_off") : (At: c.Node.Position, Source: "company_point");
        return new(c, kind, prefab, view, world.DescriptorPath(prefab), spots, outlines, obstacles, roads, entrances, miss, lightWithoutRoadOver, marker.At, marker.Source);
    }
    // The obstacle rule's input: the spots other than custom spawn points, the entrances (x, y, yaw_in), the custom spots,
    // the marker.
    static (List<Obstacle> Kept, List<Dropped> Dropped) Classify(Yard y, List<Entrance> entrances) =>
        Classify(y.Obstacles, y.Spots.Where(s => s.PpdType != "custom").Select(s => (s.At, s.Yaw)).ToList(), entrances.Select(e => (e.At, e.YawIn)).ToList(),
            y.Spots.Where(s => s.PpdType == "custom").Select(s => (s.At, s.Yaw)).ToList(), XY.Of(y.MarkerAt));

    static string Hex(ulong uid) => uid.ToString("x16");
    static double R(double v, int digits = 3) => Math.Round(v, digits);
    static double[][] Line(IEnumerable<XY> points) => points.Select(p => p.Json).ToArray();

    static object LaneJson(EntranceLane l) => new
    {
        lane = l.Lane, width_m = R(l.Width, 2), pts = Line(l.Pts), lane_ids = l.Ids, touch = l.Touch, gap_m = R(l.Gap, 2), way_m = l.Way is double w ? R(w, 1) : (double?)null, drawn = l.Drawn,
    };

    static object Json(Yard y, Exported x, (List<XY[]> Roads, List<XY[]> Curves) nearby, double nearbyRadius, string gameVersion)
    {
        var c = y.Company;
        var v = y.View;
        var lanes = x.Lanes;
        return new
        {
            format = "ets2-yard", version = 1, frame_id = "world",
            created = DateTime.UtcNow.ToString("yyyy-MM-ddTHH:mm:ss.fffZ", CultureInfo.InvariantCulture), game_version = gameVersion,
            kind = y.Kind, company = c?.CompanyName.ToString(), city = c?.CityName.ToString(), company_item_uid = c is null ? null : Hex(c.Uid), prefab_uid = Hex(y.Prefab.Uid),
            descriptor = y.Descriptor, model = y.Prefab.Model.ToString(),
            company_point = XY.Of(y.Anchor).Json, height_m = R(y.Anchor.Y),
            marker = new {x = R(y.MarkerAt.X), y = R(-y.MarkerAt.Z), z = R(y.MarkerAt.Y), source = y.MarkerSource},
            spots = y.Spots.Select(s => new
            {
                index = s.Index, uid = s.S is null ? null : Hex(s.S.Node.Uid), depot = s.Depot, difficulty = s.Rating,
                trailer_length_m = s.S is null ? null : TrailerLength(s.S), trailer_type = s.S is null ? null : Snake(s.S.TrailerType.ToString()), x = R(s.At.X), y = R(s.At.Y), z = R(s.Z), yaw = R(s.Yaw, 6),
                ppd_type = s.PpdType,
            }).ToList(),
            outlines = y.Outlines.Select(Line).ToList(),
            obstacles = x.Kept.Select(o => Line(o.Points)).ToList(),
            obstacle_colors = x.Kept.Select(o => o.Color).ToList(),
            solids = Array.Empty<double[]>(), solids_movable = Array.Empty<double[]>(),
            dropped_obstacles = x.Dropped.Select(o => new {points = Line(o.Points), color = o.Color, why = o.Why}).ToList(),
            yard_roads = y.Roads.Select(Line).ToList(),
            entrances = x.Entrances.Select((e, i) => new
            {
                x = R(e.At.X), y = R(e.At.Y), yaw_in = R(e.YawIn, 6), how = e.How, node_uid = e.Node is ulong n ? Hex(n) : null, joins_uid = e.Joins is ulong j ? Hex(j) : null,
                point = e.Point.Json, outline = e.Outline, outline_gap_m = R(e.Gap, 2), yaw_in_by = e.YawInBy,
                lanes_in = i < lanes.Count ? lanes[i].In.Select(LaneJson).ToList() : [], lanes_out = i < lanes.Count ? lanes[i].Out.Select(LaneJson).ToList() : [],
            }).ToList(),
            gates = x.Gates.Select(g => new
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

    // Company items with a prefab, by company, city and uid (the catalog and library order).
    static List<Company> Companies(World world) => world.Map.MapItems.Values.OfType<Company>().Where(c => c.Prefab is Prefab && c.Node is not null)
        .OrderBy(c => c.CompanyName.ToString(), StringComparer.Ordinal).ThenBy(c => c.CityName.ToString(), StringComparer.Ordinal).ThenBy(c => c.Uid).ToList();
    static List<Gate> Gates(World world) => world.Map.MapItems.Values.OfType<Gate>().Where(g => g.Node is not null).OrderBy(g => g.Uid).ToList();
    // Map Gate items inside an outline or within GateM of one.
    static List<Gate> GatesOf(Yard y, List<Gate> allGates)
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
    const string CatalogHeader = "company,city,company_item_uid,prefab_uid,descriptor,x,y,load,easy,medium,hard,rigid,entrances,entrance_how,has_nav_curves,outlines,entrance_miss,entrance_gap_m\n";
    static string CatalogRow(Yard y)
    {
        var c = y.Company!;
        int Count(string? difficulty) => y.Spots.Count(s => s.S?.DepotType == CompanyDepotType.Unload && s.Rating == difficulty);
        var at = XY.Of(c.Node.Position);
        return string.Join(',', c.CompanyName, c.CityName, Hex(c.Uid), Hex(y.Prefab.Uid), y.Descriptor ?? "", R(at.X, 2).ToString(CultureInfo.InvariantCulture), R(at.Y, 2).ToString(CultureInfo.InvariantCulture),
            y.Spots.Count(s => s.S?.DepotType == CompanyDepotType.Load), Count("easy"), Count("medium"), Count("hard"), Count("rigid"),
            y.Entrances.Count, string.Join(';', y.Entrances.Select(e => e.How).Distinct()), y.HasCurves ? 1 : 0, y.Outlines.Count, y.Miss ?? "",
            y.Entrances.Count > 0 ? R(y.Entrances.Max(e => e.Gap), 1).ToString(CultureInfo.InvariantCulture) : "") + "\n";
    }
    // One yard file's text and what it holds beside Build's yard: the gates, the nearby roads and curves, the entrance
    // lanes, the entrances with yaw_in from the lanes, the obstacles kept and dropped (by those entrances), and the input
    // of its surface kinds (null: no usable prefab model). Text has no surface fields; Finish adds them.
    sealed record Exported(string Text, List<Gate> Gates, (List<XY[]> Roads, List<XY[]> Curves) Nearby, List<EntranceLanes> Lanes, List<Entrance> Entrances,
        List<Obstacle> Kept, List<Dropped> Dropped, YardSurface.Input? Surface = null, YardSolid.Input? Solid = null, bool Roadside = false);
    static Exported Export(World world, Samples samples, Yard y, List<Gate> allGates, double nearbyRadius, string gameVersion, YardSurface.Source? surface)
    {
        var gates = GatesOf(y, allGates);
        var nearby = samples.Around(XY.Of(y.Anchor), y.Prefab.Uid, nearbyRadius);
        var lanes = LanesOf(world, samples, y, nearbyRadius);
        var entrances = TurnByLanes(y.Entrances, lanes);
        var (kept, dropped) = Classify(y, entrances);
        var x = new Exported("", gates, nearby, lanes, entrances, kept, dropped, surface?.Gather(y.Prefab));
        if (surface is not null) x = x with {Solid = SolidInput(world, surface, y, lanes, x.Surface), Roadside = y.Roadside};
        return x with {Text = JsonSerializer.Serialize(Json(y, x, nearby, nearbyRadius, gameVersion))};
    }
    const double LaneSideM = 4;
    // The window: the outlines and spots with YardSolid's margin, the entrance lanes, and what the surface kinds cover.
    static YardSolid.Input? SolidInput(World world, YardSurface.Source source, Yard y, List<EntranceLanes> lanes, YardSurface.Input? surface)
    {
        var seeds = y.Spots.Select(s => new YardSolid.Point(s.At.X, s.At.Y, s.Z)).Concat(NodeSeeds(y.Prefab)).Concat(lanes.SelectMany(l => l.Ground)).ToList();
        var at = y.Outlines.SelectMany(o => o).Concat(y.Spots.Select(s => s.At)).ToList();
        if (at.Count == 0) return null;
        double x0 = at.Min(p => p.X) - YardSolid.MarginM, y0 = at.Min(p => p.Y) - YardSolid.MarginM, x1 = at.Max(p => p.X) + YardSolid.MarginM, y1 = at.Max(p => p.Y) + YardSolid.MarginM;
        foreach (var p in lanes.SelectMany(l => l.In.Concat(l.Out)).SelectMany(l => l.Pts)) {x0 = Math.Min(x0, p.X - LaneSideM);y0 = Math.Min(y0, p.Y - LaneSideM);x1 = Math.Max(x1, p.X + LaneSideM);y1 = Math.Max(y1, p.Y + LaneSideM);}
        if (surface is not null) {x0 = Math.Min(x0, surface.X0);y0 = Math.Min(y0, surface.Y0);x1 = Math.Max(x1, surface.X1);y1 = Math.Max(y1, surface.Y1);}
        return YardSolid.Gather(source.Items, source.Game, Math.Floor(x0), Math.Floor(y0), Math.Ceiling(x1), Math.Ceiling(y1), seeds);
    }
    // The nodes where a road or another prefab joins: at the height of its road.
    static IEnumerable<YardSolid.Point> NodeSeeds(Prefab p) => p.Nodes.Where(n => Other(n, p.Uid) is Road or Prefab).Select(n => new YardSolid.Point(n.Position.X, -n.Position.Z, n.Position.Y));
    // The surface kinds of a prefab alone (a toll plaza), its floor from its own nodes.
    static YardSurface.Result? SurfaceOf(YardSurface.Source source, Prefab prefab, YardSurface.Input? input)
    {
        if (input is null) return null;
        var solid = YardSolid.Gather(source.Items, source.Game, input.X0, input.Y0, input.X1, input.Y1, NodeSeeds(prefab).ToList());
        return YardSurface.Compute(input, solid is null ? null : YardSolid.Compute(solid).Floor);
    }
    // The yard file's text with its surface fields and whether it has them.
    static (string Text, bool HasSurfaces) Finish(Exported x)
    {
        var solid = x.Solid is null ? null : YardSolid.Compute(x.Solid);
        var own = solid is null ? x.Text : x.Text.Replace("\"solids\":[],\"solids_movable\":[]", $"\"solids\":{JsonSerializer.Serialize(solid.Solids)},\"solids_movable\":{JsonSerializer.Serialize(solid.Movable)}");
        if (x.Roadside && solid is not null) own = own.Replace("\"solids\":", $"\"floor_boxes\":{JsonSerializer.Serialize(solid.Floor.Reached)},\"solids\":");
        var text = YardSurface.With(own, x.Surface is null ? null : YardSurface.Compute(x.Surface, solid?.Floor));
        return (text, !ReferenceEquals(text, own));
    }

    public static int Run(Dictionary<string, string> options, string game)
    {
        double nearbyRadius = options.TryGetValue("--nearby-radius-m", out var nr) ? double.Parse(nr, CultureInfo.InvariantCulture) : 160;
        if (options.TryGetValue("--export-yard-library", out var library))
        {
            if (options.ContainsKey("--export-yard") || options.ContainsKey("--export-yard-catalog")) throw new ArgumentException("--export-yard-library runs alone (it writes the catalog as companies.csv)");
            return Library(game, library, options.ContainsKey("--force"), nearbyRadius);
        }
        var watch = Stopwatch.StartNew();
        bool export = options.ContainsKey("--export-yard");
        string? catalog = options.GetValueOrDefault("--export-yard-catalog");
        string? outDir = options.GetValueOrDefault("--out");
        if (export && outDir is null) throw new ArgumentException("--export-yard needs --out <folder>");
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
        bool surfaceOnly = options.ContainsKey("--export-surface");
        if (surfaceOnly && (outDir is null || uids.Count == 0)) throw new ArgumentException("--export-surface needs --prefab-uid <hex>[,...] and --out <folder>");

        using var world = new World(game);
        // Only --near (with --export-surface: whatever the uids): the sectors around it (a point every 2 km over the
        // square, so none is skipped); else the whole map.
        if (catalog is null && (export ? uids.Count == 0 && names.Count == 0 : surfaceOnly) && near is {} area)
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
        var companies = Companies(world);
        var allGates = Gates(world);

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
            using var surface = new YardSurface.Source(world, game);
            foreach (var c in chosen)
            {
                var y = Build(world, samples, c);
                var x = Export(world, samples, y, allGates, nearbyRadius, gameVersion, surface);
                var (text, hasSurfaces) = Finish(x);
                var file = Path.Combine(outDir!, y.Name + ".json");
                RollingLane.Replace(file, text);
                if (y.View is null) Console.Error.WriteLine($"{y.Name}: no usable descriptor ({y.Descriptor ?? "none"}): spots only");
                Console.WriteLine(JsonSerializer.Serialize(new {file, company = c.CompanyName.ToString(), city = c.CityName.ToString(), prefab_uid = Hex(y.Prefab.Uid), descriptor = y.Descriptor,
                    spots = y.Spots.Count, outlines = y.Outlines.Count, obstacles = x.Kept.Count, dropped_obstacles = x.Dropped.Count, entrances = y.Entrances.Count,
                    entrance_how = y.Entrances.Select(e => e.How).ToList(), yaw_in_by_lanes = x.Entrances.Count(e => e.YawInBy == "lanes"),
                    entrance_miss = y.Miss, gates = x.Gates.Count, triggers = y.View?.D.TriggerPoints.Count ?? 0, nearby_roads = x.Nearby.Roads.Count, nearby_curves = x.Nearby.Curves.Count,
                    lanes_in = x.Lanes.Select(l => l.In.Count).ToList(), lanes_out = x.Lanes.Select(l => l.Out.Count).ToList(), marker = y.MarkerSource, has_surfaces = hasSurfaces,
                    bytes = text.Length}));
            }
        }

        // --export-surface: the surface fields of any prefab (toll plazas, ports), <out>/prefab_<uid>.surface.json.
        if (surfaceOnly && !export)
        {
            Directory.CreateDirectory(outDir!);
            using var surface = new YardSurface.Source(world, game);
            float margin = options.TryGetValue("--margin-m", out var mt) ? float.Parse(mt, CultureInfo.InvariantCulture) : YardSurface.MarginM;
            foreach (var uid in uids)
            {
                var t = Stopwatch.StartNew();
                if (!world.Map.MapItems.TryGetValue(uid, out var item) || item is not Prefab prefab) {Console.Error.WriteLine($"prefab {uid:x16}: not in the map");continue;}
                var input = surface.Gather(prefab, margin);
                double gatherMs = t.Elapsed.TotalMilliseconds;
                var result = SurfaceOf(surface, prefab, input);
                var text = YardSurface.With(JsonSerializer.Serialize(new {format = "ets2-surface", prefab_uid = Hex(uid), descriptor = world.DescriptorPath(prefab)}), result);
                var file = Path.Combine(outDir!, $"prefab_{uid:x16}.surface.json");
                RollingLane.Replace(file, text);
                // --surface-cells: the cell kinds before the polygons (row j from the window's lowest y; YardSurface.Kinds).
                if (options.ContainsKey("--surface-cells") && result is not null)
                    RollingLane.Replace(Path.Combine(outDir!, $"prefab_{uid:x16}.cells.json"), JsonSerializer.Serialize(new
                    {
                        x0 = result.X0, y0 = result.Y0, cell_m = YardSurface.CellM, nx = result.Nx, ny = result.Ny, kinds = YardSurface.Kinds, label = Convert.ToBase64String(result.Label),
                    }));
                Console.WriteLine(JsonSerializer.Serialize(new {file, prefab_uid = Hex(uid), model = input?.Model, gather_ms = Math.Round(gatherMs), ms = Math.Round(t.Elapsed.TotalMilliseconds), bytes = text.Length}));
            }
        }

        if (catalog is not null)
        {
            var sb = new StringBuilder(CatalogHeader);
            var yards = new List<Yard>();
            foreach (var c in companies)
            {
                var y = Build(world, samples, c);
                yards.Add(y);
                sb.Append(CatalogRow(y));
            }
            Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(catalog))!);
            RollingLane.Replace(catalog, sb.ToString());
            var unload = yards.SelectMany(y => y.Spots).Where(s => s.S?.DepotType == CompanyDepotType.Unload).ToList();
            var without = yards.Where(y => y.Entrances.Count == 0).ToList();
            Console.WriteLine(JsonSerializer.Serialize(new
            {
                catalog, companies = yards.Count,
                load = yards.Sum(y => y.Spots.Count(s => s.S?.DepotType == CompanyDepotType.Load)),
                easy = unload.Count(s => s.Rating == "easy"), medium = unload.Count(s => s.Rating == "medium"),
                hard = unload.Count(s => s.Rating == "hard"), rigid = unload.Count(s => s.Rigid), unload_without_difficulty = unload.Count(s => s.Rating is null),
                // Rigid spots by their map flag, and spots without a descriptor spawn point at them.
                rigid_by_flag = unload.Where(s => s.Rigid).GroupBy(s => s.S!.Difficulty.ToString()).OrderBy(g => g.Key).ToDictionary(g => g.Key, g => g.Count()),
                rigid_on_load_spots = yards.SelectMany(y => y.Spots).Count(s => s.S?.DepotType == CompanyDepotType.Load && s.Rigid),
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
                light_polygons_without_road_over = yards.Sum(y => y.LightWithoutRoadOver), gates_near_outlines = yards.Sum(y => GatesOf(y, allGates).Count),
                map_ms = Math.Round(mapMs), ms = Math.Round(watch.Elapsed.TotalMilliseconds),
            }, new JsonSerializerOptions {WriteIndented = true}));
        }
        return 0;
    }

    // ---- the library (contract C8) ----

    // The yard count of folder/index.json when it is a yard index of this index version for this game version; null
    // otherwise (none, unreadable, another version).
    public static int? IndexYards(string folder, string gameVersion)
    {
        var file = Path.Combine(folder, "index.json");
        if (!File.Exists(file)) return null;
        try
        {
            using var doc = JsonDocument.Parse(File.ReadAllText(file));
            var r = doc.RootElement;
            return r.GetProperty("format").GetString() == "ets2-yard-index" && r.GetProperty("version").GetInt32() == IndexVersion
                && r.GetProperty("game_version").GetString() == gameVersion ? r.GetProperty("yards").GetArrayLength() : null;
        }
        catch (Exception) {return null;}
    }
    // <root>/<gameVersion>: "up to date" (nothing written) when its index is this version, unless force; else write
    // fills <root>/<gameVersion>.tmp-<pid> (returns the yard count), the folder there moves to
    // <gameVersion>.old-<local time> (never deleted) and the new one takes its name.
    public static (string Status, string Folder, string? Old, int Yards) WriteLibrary(string root, string gameVersion, bool force, Func<string, int> write)
    {
        var final = Path.Combine(root, gameVersion);
        if (!force && IndexYards(final, gameVersion) is int n) return ("up to date", final, null, n);
        Directory.CreateDirectory(root);
        var tmp = Path.Combine(root, $"{gameVersion}.tmp-{Environment.ProcessId}");
        if (Directory.Exists(tmp)) Directory.Delete(tmp, true);   // left by an earlier run with the same process id
        Directory.CreateDirectory(tmp);
        int yards;
        try {yards = write(tmp);}
        catch {try {Directory.Delete(tmp, true);} catch (IOException) {}throw;}
        string? old = null;
        if (Directory.Exists(final))
        {
            var stamp = DateTime.Now.ToString("yyyyMMdd-HHmmss", CultureInfo.InvariantCulture);
            old = Path.Combine(root, $"{gameVersion}.old-{stamp}");
            for (int k = 2; Directory.Exists(old); ++k) old = Path.Combine(root, $"{gameVersion}.old-{stamp}-{k}");
            Directory.Move(final, old);
        }
        try {Directory.Move(tmp, final);}
        catch {if (old is not null && !Directory.Exists(final)) Directory.Move(old, final);throw;}
        return ("written", final, old, yards);
    }
    // The provider build: its informational version (with the git commit when built in the repository) and build time.
    static string ProviderStamp()
    {
        var assembly = typeof(YardExport).Assembly;
        var version = assembly.GetCustomAttribute<AssemblyInformationalVersionAttribute>()?.InformationalVersion ?? assembly.GetName().Version?.ToString() ?? "";
        var built = File.Exists(assembly.Location) ? File.GetLastWriteTimeUtc(assembly.Location).ToString("yyyy-MM-ddTHH:mm:ssZ", CultureInfo.InvariantCulture) : "";
        return $"map_lane_provider {version} built {built}";
    }
    // An index.json entry: the yard file's fields, its spots for matching, and a world box over its outlines, spots and
    // entrances (without outlines: spots, entrances and the company point), from the rounded values the file has.
    static object IndexEntry(Yard y, string file, bool hasSurfaces)
    {
        var c = y.Company;
        var points = new List<double[]>();
        if (y.Outlines.Count > 0) points.AddRange(y.Outlines.SelectMany(o => o).Select(p => p.Json));
        else points.Add(XY.Of(y.Anchor).Json);
        points.AddRange(y.Spots.Select(s => new[] {R(s.At.X), R(s.At.Y)}));
        points.AddRange(y.Entrances.Select(e => new[] {R(e.At.X), R(e.At.Y)}));
        return new
        {
            file, kind = y.Kind, company = c?.CompanyName.ToString(), city = c?.CityName.ToString(), company_item_uid = c is null ? null : Hex(c.Uid), prefab_uid = Hex(y.Prefab.Uid),
            company_point = XY.Of(y.Anchor).Json,
            bbox = new[] {points.Min(p => p[0]), points.Min(p => p[1]), points.Max(p => p[0]), points.Max(p => p[1])},
            spots = y.Spots.Select(s => new {index = s.Index, depot = s.Depot, difficulty = s.Rating, x = R(s.At.X), y = R(s.At.Y), yaw = R(s.Yaw, 6)}).ToList(),
            approach = y.Roadside && y.Entrances.FirstOrDefault() is {} e && e.Joins is {} item
                ? new {item = Hex(item), x = R(e.At.X), y = R(e.At.Y), yaw = R(e.YawIn, 6)} : null,
            entrances = y.Entrances.Count, outlines = y.Outlines.Count, has_surfaces = hasSurfaces,
        };
    }
    static int Library(string game, string root, bool force, double nearbyRadius)
    {
        var watch = Stopwatch.StartNew();
        var gameVersion = LaneGraphExport.GameVersion(game);
        if (gameVersion.Length == 0) {gameVersion = "unknown";Console.Error.WriteLine("no game version (bin/win_x64/eurotrucks2.exe not found): the library goes under 'unknown'");}
        object? summary = null;
        var (status, folder, old, count) = WriteLibrary(root, gameVersion, force, tmp =>
        {
            using var world = new World(game);
            world.RequireAll();
            double mapMs = watch.Elapsed.TotalMilliseconds;
            var samples = new Samples(world);
            var sites = Companies(world).Select(c => (Prefab: (Prefab)c.Prefab, Kind: "company", Company: (Company?)c))
                .Concat(ServiceSites(world).Select(s => (s.Prefab, s.Kind, Company: (Company?)null))).ToList();
            var allGates = Gates(world);
            var index = new List<object>();
            long bytes = 0;
            int entrances = 0, withIn = 0, withOut = 0, withBoth = 0, withNeither = 0, cut = 0, yardsWithLanes = 0;
            var byTouch = new SortedDictionary<string, int>(StringComparer.Ordinal);
            var neither = new SortedDictionary<string, int>(StringComparer.Ordinal);
            int kept = 0, turned = 0;
            var dropped = new SortedDictionary<string, int>(StringComparer.Ordinal);
            var markers = new SortedDictionary<string, int>(StringComparer.Ordinal);
            // The map and the archives are read on this thread; the surface kinds are computed and the files written by
            // the workers (a bounded queue holds the gathered input).
            using var surface = new YardSurface.Source(world, game);
            foreach (var prefab in world.Map.MapItems.Values.OfType<Prefab>())
                if (world.Site(prefab) is {} info && ServiceStop.Supports(info.Kind) && PrefabView.Of(world, prefab) is {} view &&
                    view.D.Nodes.SelectMany(n => n.InputLines).Any(view.Valid))
                    ServiceClearance.Export(world, surface, tmp, prefab, view);
            var hasSurfaces = new bool[sites.Count];var fileBytes = new long[sites.Count];
            var yards = new List<(Yard Yard, string File)>();
            double exportMs = 0;long computeMs = 0;
            var queue = new System.Collections.Concurrent.BlockingCollection<(int Index, string File, Exported X)>(2 * SurfaceJobs);
            var workers = Enumerable.Range(0, SurfaceJobs).Select(_ => Task.Run(() =>
            {
                foreach (var (i, file, x) in queue.GetConsumingEnumerable())
                {
                    var compute = Stopwatch.StartNew();
                    var (text, has) = Finish(x);
                    Interlocked.Add(ref computeMs, compute.ElapsedMilliseconds);
                    File.WriteAllText(Path.Combine(tmp, file), text);
                    hasSurfaces[i] = has;fileBytes[i] = Encoding.UTF8.GetByteCount(text);
                }
            })).ToArray();
            try
            {
                foreach (var site in sites)
                {
                    var y = Build(world, samples, site.Prefab, site.Kind, site.Company);
                    var one = Stopwatch.StartNew();
                    var x = Export(world, samples, y, allGates, nearbyRadius, gameVersion, surface);
                    exportMs += one.Elapsed.TotalMilliseconds;
                    yards.Add((y, y.Name + ".json"));
                    // Adding blocks while the queue is full; a failed worker ends the run.
                    while (!queue.TryAdd((yards.Count - 1, yards[^1].File, x), 1000)) if (workers.FirstOrDefault(w => w.IsFaulted) is {} failed) failed.GetAwaiter().GetResult();
                    Tally(y, x);
                }
            }
            finally {queue.CompleteAdding();}
            Task.WaitAll(workers);
            queue.Dispose();
            var csv = new StringBuilder(CatalogHeader[..^1] + ",has_surfaces\n");
            for (int i = 0; i < yards.Count; ++i)
            {
                if (yards[i].Yard.Company is not null) csv.Append(CatalogRow(yards[i].Yard)[..^1]).Append(hasSurfaces[i] ? ",1\n" : ",0\n");
                index.Add(IndexEntry(yards[i].Yard, yards[i].File, hasSurfaces[i]));
            }
            bytes = fileBytes.Sum();
            void Tally(Yard y, Exported x)
            {
                var lanes = x.Lanes;
                kept += x.Kept.Count;
                turned += x.Entrances.Count(e => e.YawInBy == "lanes");
                foreach (var d in x.Dropped) dropped[d.Why] = dropped.GetValueOrDefault(d.Why) + 1;
                markers[y.MarkerSource] = markers.GetValueOrDefault(y.MarkerSource) + 1;
                entrances += lanes.Count;
                bool any = false;
                for (int i = 0; i < lanes.Count; ++i)
                {
                    var l = lanes[i];
                    cut += l.BranchesCut;
                    if (l.In.Count > 0) ++withIn;
                    if (l.Out.Count > 0) ++withOut;
                    if (l.In.Count > 0 && l.Out.Count > 0) ++withBoth;
                    if (l.In.Count + l.Out.Count == 0) {++withNeither;var key = y.Entrances[i].How;neither[key] = neither.GetValueOrDefault(key) + 1;}
                    else any = true;
                    foreach (var t in l.In.Concat(l.Out).Select(e => e.Touch).Distinct()) byTouch[t] = byTouch.GetValueOrDefault(t) + 1;
                }
                if (any) ++yardsWithLanes;
            }
            File.WriteAllText(Path.Combine(tmp, "companies.csv"), csv.ToString());
            var indexText = JsonSerializer.Serialize(new
            {
                format = "ets2-yard-index", version = IndexVersion, game_version = gameVersion,
                created = DateTime.UtcNow.ToString("yyyy-MM-ddTHH:mm:ss.fffZ", CultureInfo.InvariantCulture), provider = ProviderStamp(), yards = index,
            });
            File.WriteAllText(Path.Combine(tmp, "index.json"), indexText);
            bytes += Encoding.UTF8.GetByteCount(indexText) + Encoding.UTF8.GetByteCount(csv.ToString());
            summary = new
            {
                yards = index.Count, yards_with_entrance_lanes = yardsWithLanes, entrances, entrances_with_lanes_in = withIn, entrances_with_lanes_out = withOut,
                entrances_with_both = withBoth, entrances_without_lanes = withNeither, entrances_without_lanes_by_how = neither, entrances_by_touch = byTouch, branches_cut = cut,
                obstacles = kept, dropped_obstacles = dropped, yaw_in_by_lanes = turned, markers, yards_with_surfaces = hasSurfaces.Count(h => h), bytes, map_ms = Math.Round(mapMs),
                export_ms = Math.Round(exportMs), surface_compute_ms = computeMs, surface_jobs = SurfaceJobs,
            };
            return index.Count;
        });
        Console.WriteLine(JsonSerializer.Serialize(new {library = folder, status, game_version = gameVersion, yards = count, old, summary, ms = Math.Round(watch.Elapsed.TotalMilliseconds)}));
        return 0;
    }

    // Surface kinds against other game data: the trailer spots of two company yards (map company items, the box 0.5-13.5 m
    // ahead of the spot point and 1.2 m each side) lie on paved ground, and the AI curves of a toll plaza (its descriptor)
    // run on paved ground.
    static void SurfaceGameChecks(string game, Action<string, bool, string> check)
    {
        var watch = Stopwatch.StartNew();
        using var world = new World(game);
        XY kaarfor = new(-24414, -23781), stokes = new(-29844, 4911), toll = new(-36924, -26337);
        world.Require([kaarfor.Game, stokes.Game, toll.Game], 1000);
        using var surface = new YardSurface.Source(world, game);
        static bool Paved(string kind) => kind is "asphalt" or "concrete" or "pavers";
        foreach (var (uid, name) in new[] {(0x40c8c804fe4f1977UL, "kaarfor lyon"), (0x002935dec6108589UL, "stokes calais")})
        {
            var company = world.Map.MapItems.Values.OfType<Company>().FirstOrDefault(c => c.Prefab?.Uid == uid);
            var input = company is null ? null : surface.Gather((Prefab)company.Prefab);
            if (company is null || input is null) {check($"surface game data: {name} yard", false, "company or its model not found");continue;}
            var sampler = new YardSurface.Sampler(SurfaceOf(surface, (Prefab)company.Prefab, input)!.Surfaces);
            var kinds = new SortedDictionary<string, int>(StringComparer.Ordinal);
            foreach (var s in company.SpawnPoints)
            {
                var at = XY.Of(s.Node.Position);double yaw = Yaw(s.Node.Rotation), c = Math.Cos(yaw), n = Math.Sin(yaw);
                for (int k = 1; k <= 27; ++k)
                    foreach (var b in new[] {-1.2, 0, 1.2})
                    {
                        var kind = sampler.KindAt(at.X + k * .5 * c - b * n, at.Y + k * .5 * n + b * c);
                        kinds[kind] = kinds.GetValueOrDefault(kind) + 1;
                    }
            }
            check($"surface game data: every spot box sample of {name} ({company.SpawnPoints.Count} spots) on paved ground",
                company.SpawnPoints.Count > 0 && kinds.All(kv => Paved(kv.Key)), string.Join(", ", kinds.Select(kv => $"{kv.Key} {kv.Value}")));
        }
        if (world.Map.MapItems.GetValueOrDefault(0x04df141890370001UL) is Prefab plaza && PrefabView.Of(world, plaza, curves: false) is {} view && surface.Gather(plaza) is {} plazaInput)
        {
            var sampler = new YardSurface.Sampler(SurfaceOf(surface, plaza, plazaInput)!.Surfaces);
            int paved = 0, total = 0;
            for (int c = 0; c < view.D.NavCurves.Count; ++c)
            {
                int steps = Math.Max(2, (int)Math.Ceiling(view.D.NavCurves[c].Length / .5));
                for (int k = 0; k <= steps; ++k) {var p = XY.Of(view.Point(c, (float)k / steps));++total;if (Paved(sampler.KindAt(p.X, p.Y))) ++paved;}
            }
            check("surface game data: 99 % of the toll plaza 04df141890370001 nav curve points on paved ground", total > 1000 && paved >= .99 * total, $"{paved}/{total}");
        }
        else check("surface game data: toll plaza 04df141890370001", false, "prefab, descriptor or model not found");
        Console.WriteLine($"surface game data checks: {watch.ElapsedMilliseconds} ms");
    }

    // ---- self test (synthetic input; with a game folder also the surface game data checks) ----
    public static int SelfTest(string? game = null)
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
        // Obstacle rule (S45): a spot at (0, 0) heading +x (axis points 2, 6.8, 11.6 m), an entrance at (0, -20) heading +y
        // (axis points 0.5-4.5 m: y -19.5 .. -15.5).
        (XY, double)[] spotAt = [(new(0, 0), 0)], entranceAt = [(new(0, -20), Math.PI / 2)];
        static List<XY> Box(double x0, double y0, double x1, double y1) => [new(x0, y0), new(x1, y0), new(x1, y1), new(x0, y1)];
        Check("drop: a polygon holding all three spot axis points is spot, two of them too, one is kept",
            DropWhy(Box(-1, -2, 14, 2), spotAt, entranceAt) == "spot" && DropWhy(Box(5, -2, 14, 2), spotAt, entranceAt) == "spot" && DropWhy(Box(-1, -2, 5, 2), spotAt, entranceAt) is null);
        Check("drop: beside the spot axis is kept; across the entrance axis 1-3 m in is entrance; beside it kept",
            DropWhy(Box(0, 0.5, 14, 4), spotAt, entranceAt) is null && DropWhy(Box(-6, -19, 6, -17), spotAt, entranceAt) == "entrance"
            && DropWhy(Box(1, -19, 6, -17), spotAt, entranceAt) is null && DropWhy(Box(-6, -14, 6, -12), spotAt, entranceAt) is null);
        Check("drop: spot before entrance", DropWhy(Box(-1, -20, 14, 2), spotAt, entranceAt) == "spot");
        (XY, double)[] customAt = [(new(0, 30), Math.PI)];   // a custom spot at (0, 30) heading -x: axis points x -2, -6.8, -11.6
        Check("drop: custom spots by the spot rule after the entrance, not without them",
            DropWhy(Box(-14, 28, 1, 32), [], entranceAt, customAt) == "custom_spot" && DropWhy(Box(-14, 28, 1, 32), [], entranceAt) is null
            && DropWhy(Box(-6, -19, 6, 32), [], entranceAt, customAt) == "entrance" && DropWhy(Box(-5, 28, 1, 32), [], entranceAt, customAt) is null);
        // Rig box of the spot at (0, 0): x -0.3 .. 21.5, y -1.6 .. 1.6 (69.76 m2); 40 % = 27.9 m2.
        Check("rig box overlap: inside, half, beside, concave, rotated",
            Math.Abs(Overlap(Box(-10, -10, 30, 10), RigBox(new(0, 0), 0)) - 69.76) < 1e-9 && Math.Abs(Overlap(Box(-1, 0, 30, 5), RigBox(new(0, 0), 0)) - 34.88) < 1e-9
            && Overlap(Box(0, 2, 20, 5), RigBox(new(0, 0), 0)) == 0
            && Math.Abs(Overlap([new(0, -5), new(10, -5), new(10, 5), new(5, 5), new(5, 0), new(0, 0)], RigBox(new(0, 0), 0)) - 24) < 1e-9
            && Math.Abs(Overlap(Box(-10, -10, 10, 30), RigBox(new(0, 0), Math.PI / 2)) - 69.76) < 1e-9);
        Check("drop: spot_box from 40 % of the rig box after the axis rules (one axis point 48 %, none 44 % and 47 %), 39 % kept",
            DropWhy(Box(11, -2, 30, 2), spotAt, []) == "spot_box" && DropWhy(Box(12, -2, 30, 2), spotAt, []) == "spot_box"
            && DropWhy(Box(-1, 0.1, 25, 4), spotAt, []) == "spot_box" && DropWhy(Box(13, -2, 30, 2), spotAt, []) is null
            && DropWhy(Box(-1, -2, 14, 2), spotAt, []) == "spot");
        Check("drop: marker last, only with a marker inside",
            DropWhy(Box(40, 40, 50, 50), spotAt, entranceAt, null, new XY(45, 45)) == "marker" && DropWhy(Box(40, 40, 50, 50), spotAt, entranceAt, null, new XY(55, 45)) is null
            && DropWhy(Box(40, 40, 50, 50), spotAt, entranceAt) is null && DropWhy(Box(-1, -2, 14, 2), spotAt, entranceAt, null, new XY(5, 0)) == "spot");
        var (keptObs, droppedObs) = Classify([new(Box(-1, -2, 14, 2), 2), new(Box(20, 20, 30, 30), 4), new(Box(-6, -19, 6, -17), 10), new(Box(40, 0, 50, 5), 12)], spotAt, entranceAt);
        Check("classify: kept in order with colours, dropped in order with colour and why",
            keptObs.Select(o => o.Color).SequenceEqual([4, 12]) && droppedObs.Select(o => $"{o.Color} {o.Why}").SequenceEqual(["2 spot", "10 entrance"]) && droppedObs[0].Points[2] == new XY(14, 2),
            string.Join(", ", droppedObs.Select(o => $"{o.Color} {o.Why}")));
        // yaw_in from the lanes: yaw_in +y; lanes heading -y (lanes_in last step, lanes_out first step reversed) turn it.
        Check("yaw_in: turns when every node lane heads against it, not when one agrees, not across, not without lanes",
            LanesAgainst(Math.PI / 2, [(new(0, 5), new(0, 3), true), (new(1, -3), new(1, -1), false)])
            && !LanesAgainst(Math.PI / 2, [(new(0, 5), new(0, 3), true), (new(0, 3), new(0, 5), true)])
            && !LanesAgainst(Math.PI / 2, [(new(0, 0), new(2, 0), true)]) && !LanesAgainst(Math.PI / 2, []));
        Check("marker: the first locator comp_off, none without",
            CompOff([("ml1", new(1, 2, 3)), ("comp_off", new(4, 5, 6)), ("comp_off", new(7, 8, 9))]) == new Vector3(4, 5, 6) && CompOff([("comp_offx", Vector3.One)]) is null);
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
        // Entrance lanes (C8): A (0,0)-(30,0) goes on to B (30,0)-(60,0) and C (30,0)-(30,30); D (-30,0)-(0,0) leads into A.
        static List<XY> Points(params (double X, double Y)[] p) => p.Select(q => new XY(q.X, q.Y)).ToList();
        static string Ids(List<string> ids) => string.Join(" ", ids);
        static bool Spaced(List<XY> p, double step) {for (int i = 0; i + 1 < p.Count; ++i) {double d = XY.Distance(p[i], p[i + 1]);if (i + 2 < p.Count ? Math.Abs(d - step) > 1e-6 : d > step + 1e-6 || d < 1e-9) return false;}return true;}
        var la = new ChainLane("A", 4.5, Points((0, 0), (10, 0), (20, 0), (30, 0)));
        var lb = new ChainLane("B", 4.5, Points((30, 0), (60, 0)));
        var lc = new ChainLane("C", 3.5, Points((30, 0), (30, 15), (30, 30)));
        var ld = new ChainLane("D", 4.5, Points((-30, 0), (0, 0)));
        ChainLane.Link(la, lb);ChainLane.Link(la, lc);ChainLane.Link(ld, la);
        var (outA, cutA) = Follow(la, 0, true, LaneSpanM, LaneStepM, 8);
        Check("lanes_out: a branch each way on, 40 m in 2 m steps from the touching point",
            outA.Count == 2 && cutA == 0 && outA.All(w => w.Pts.Count == 21 && Spaced(w.Pts, 2) && w.Pts[0] == new XY(0, 0)) && Ids(outA[0].Ids) == "A B" && Ids(outA[1].Ids) == "A C"
            && XY.Distance(outA[0].Pts[^1], new(40, 0)) < 1e-9 && XY.Distance(outA[1].Pts[^1], new(30, 10)) < 1e-9 && XY.Distance(outA[1].Pts[15], new(30, 0)) < 1e-9,
            string.Join(" | ", outA.Select(w => $"{Ids(w.Ids)} {w.Pts.Count} pts, last ({w.Pts[^1].X:F2}, {w.Pts[^1].Y:F2})")));
        var (inB, _) = Follow(lb, lb.Length, false, LaneSpanM, LaneStepM, 8);
        Check("lanes_in: 40 m back along the previous lane, travel order, the last point at the touching point",
            inB.Count == 1 && inB[0].Pts.Count == 21 && Spaced(inB[0].Pts, 2) && XY.Distance(inB[0].Pts[0], new(20, 0)) < 1e-9 && inB[0].Pts[^1] == new XY(60, 0) && Ids(inB[0].Ids) == "A B",
            inB.Count == 1 ? $"{Ids(inB[0].Ids)} {inB[0].Pts.Count} pts from ({inB[0].Pts[0].X:F2}, {inB[0].Pts[0].Y:F2})" : $"{inB.Count} ways");
        var (outB, _) = Follow(lb, 0, true, LaneSpanM, LaneStepM, 8);
        Check("lanes_out: a dead end before 40 m keeps its end point", outB.Count == 1 && outB[0].Pts.Count == 16 && outB[0].Pts[^1] == new XY(60, 0) && Ids(outB[0].Ids) == "B",
            outB.Count == 1 ? $"{outB[0].Pts.Count} pts" : $"{outB.Count} ways");
        var (passOut, _) = Follow(la, 25, true, LaneSpanM, LaneStepM, 8);
        var (passIn, _) = Follow(la, 25, false, LaneSpanM, LaneStepM, 8);
        Check("passing lane: lanes_in up to the nearest point (through D), lanes_out from it",
            passOut.Count == 2 && passOut.All(w => w.Pts[0] == new XY(25, 0) && w.Pts.Count == 19) && passOut[0].Pts[^1] == new XY(60, 0) && passOut[1].Pts[^1] == new XY(30, 30)
            && passIn.Count == 1 && passIn[0].Pts.Count == 21 && passIn[0].Pts[^1] == new XY(25, 0) && Ids(passIn[0].Ids) == "D A"
            && XY.Distance(passIn[0].Pts[0], new(-15, 0)) < 1e-9 && Nearest(la.Points, la.Arc, new(25, 7)).S == 25,
            $"{passOut.Count} out, in {(passIn.Count == 1 ? Ids(passIn[0].Ids) : "?")}");
        // A lane already on the way is not taken again: a loop A -> B -> A ends.
        var loopA = new ChainLane("A", 4.5, Points((0, 0), (10, 0)));var loopB = new ChainLane("B", 4.5, Points((10, 0), (0, 0)));
        ChainLane.Link(loopA, loopB);ChainLane.Link(loopB, loopA);
        var (loop, _) = Follow(loopA, 0, true, LaneSpanM, LaneStepM, 8);
        Check("lanes_out: a loop ends where a lane would repeat", loop.Count == 1 && Ids(loop[0].Ids) == "A B" && loop[0].Pts.Count == 11 && loop[0].Pts[^1] == new XY(0, 0));
        // Ids keep only the lanes the 40 m reach: E (0,0)-(40,0) then F; F starts at 40 m and is left out.
        var le = new ChainLane("E", 4.5, Points((0, 0), (40, 0)));var lf = new ChainLane("F", 4.5, Points((40, 0), (80, 0)));var lg = new ChainLane("G", 4.5, Points((40, 0), (40, 40)));
        ChainLane.Link(le, lf);ChainLane.Link(le, lg);
        var (full, _) = Follow(le, 0, true, LaneSpanM, LaneStepM, 8);
        Check("lanes_out: branches beyond 40 m are one element", full.Count == 1 && Ids(full[0].Ids) == "E" && full[0].Pts.Count == 21, string.Join(" | ", full.Select(w => Ids(w.Ids))));
        var (capped, left) = Follow(la, 0, true, LaneSpanM, LaneStepM, 1);
        Check("lanes_out: the branch cap counts what it leaves out", capped.Count == 1 && left == 1);
        var resampled = Resample(Points((0, 0), (3, 0), (3, 4)), 2, 40);
        Check("resample: 2 m steps along the polyline and its end", resampled.Count == 5 && resampled[1] == new XY(2, 0) && XY.Distance(resampled[2], new(3, 1)) < 1e-9 && resampled[^1] == new XY(3, 4),
            string.Join(" ", resampled.Select(p => FormattableString.Invariant($"({p.X:F2},{p.Y:F2})"))));
        var nearEnd = Resample(Points((0, 0), (4.001, 0)), 2, 40);
        Check("resample: no end point within 5 mm of the last step", nearEnd.Count == 3 && nearEnd[^1] == new XY(4, 0), string.Join(" ", nearEnd.Select(p => FormattableString.Invariant($"({p.X:F3},{p.Y:F3})"))));

        // The library folder (C8): written through a temporary folder and renamed, up to date, --force keeps the old one.
        var root = Path.Combine(Path.GetTempPath(), $"yard-selftest-{Environment.ProcessId}");
        try
        {
            if (Directory.Exists(root)) Directory.Delete(root, true);
            int writes = 0;
            bool finalSeenDuringWrite = false;
            string? oldContent = null;
            int Write(string folder, int yards)
            {
                ++writes;
                var final = Path.Combine(root, "9.9.9.9");
                finalSeenDuringWrite = Directory.Exists(final);
                oldContent = File.Exists(Path.Combine(final, "a.json")) ? File.ReadAllText(Path.Combine(final, "a.json")) : null;
                File.WriteAllText(Path.Combine(folder, "a.json"), $"{{\"n\": {writes}}}");
                File.WriteAllText(Path.Combine(folder, "index.json"), JsonSerializer.Serialize(new {format = "ets2-yard-index", version = IndexVersion, game_version = "9.9.9.9", yards = Enumerable.Range(0, yards).Select(i => new {file = "a.json"}).ToList()}));
                return yards;
            }
            var first = WriteLibrary(root, "9.9.9.9", false, f => Write(f, 3));
            var names = Directory.GetDirectories(root).Select(Path.GetFileName).Order(StringComparer.Ordinal).ToList();
            Check("library: written through <version>.tmp-<pid>, renamed, no temporary folder left", first.Status == "written" && first.Yards == 3 && first.Old is null && !finalSeenDuringWrite
                && names.SequenceEqual(["9.9.9.9"]) && File.Exists(Path.Combine(root, "9.9.9.9", "index.json")), $"{first.Status}, folders {string.Join(" ", names)}");
            var second = WriteLibrary(root, "9.9.9.9", false, f => Write(f, 3));
            Check("library: up to date, nothing written", second.Status == "up to date" && second.Yards == 3 && writes == 1, $"{second.Status}, writes {writes}");
            var third = WriteLibrary(root, "9.9.9.9", true, f => Write(f, 2));
            names = Directory.GetDirectories(root).Select(Path.GetFileName).Order(StringComparer.Ordinal).ToList();
            Check("library: --force writes while the old folder stays in place, then moves it to <version>.old-<time>",
                third.Status == "written" && writes == 2 && finalSeenDuringWrite && oldContent == "{\"n\": 1}" && third.Old is not null && names.Count == 2 && names[1]!.StartsWith("9.9.9.9.old-")
                && File.ReadAllText(Path.Combine(third.Old, "a.json")) == "{\"n\": 1}" && File.ReadAllText(Path.Combine(root, "9.9.9.9", "a.json")) == "{\"n\": 2}", string.Join(" ", names));
            // Another index version (or none) is rewritten without --force; the old folder is kept.
            File.WriteAllText(Path.Combine(root, "9.9.9.9", "index.json"), "{\"format\": \"ets2-yard-index\", \"version\": 0, \"game_version\": \"9.9.9.9\", \"yards\": []}");
            var fourth = WriteLibrary(root, "9.9.9.9", false, f => Write(f, 1));
            Check("library: another index version is rewritten, the old folder kept", fourth.Status == "written" && writes == 3 && Directory.GetDirectories(root).Length == 3 && IndexYards(Path.Combine(root, "9.9.9.9"), "9.9.9.9") == 1);
            Check("library: an index of another game version is not up to date", IndexYards(Path.Combine(root, "9.9.9.9"), "9.9.9.8") is null);
            // A failed write leaves the library as it was and removes its temporary folder.
            bool threw = false;
            try {WriteLibrary(root, "9.9.9.9", true, f => {File.WriteAllText(Path.Combine(f, "x"), "");throw new IOException("disk full");});} catch (IOException) {threw = true;}
            Check("library: a failed write keeps the library and drops its temporary folder", threw && Directory.GetDirectories(root).Length == 3 && IndexYards(Path.Combine(root, "9.9.9.9"), "9.9.9.9") == 1
                && !Directory.GetDirectories(root).Any(d => d.Contains(".tmp-")));
        }
        finally {try {Directory.Delete(root, true);} catch (IOException) {}}

        YardSurface.SelfTest(Check);
        if (game is not null && Directory.Exists(game)) SurfaceGameChecks(game, Check);
        else Console.WriteLine("skip surface game data checks: no game folder (--game or ETS2_DIR)");

        Console.WriteLine(failed == 0 ? "yard selftest: all passed" : $"yard selftest: {failed} failed");
        return failed == 0 ? 0 : 1;
    }
}
