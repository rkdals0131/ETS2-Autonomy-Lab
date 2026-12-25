using System.Numerics;
using System.Text.Json;
using TruckLib.ScsMap;

sealed class ServiceClearance(string game)
{
    readonly string root = Path.Combine(Library(game), "lane_solids");

    public static string Library(string game)
    {
        string version = LaneGraphExport.GameVersion(game);
        string root = Path.Combine(Environment.CurrentDirectory, "bridge", "recordings", "yards", version);
        if (Directory.Exists(root)) return root;
        for (var dir = new DirectoryInfo(AppContext.BaseDirectory); dir != null; dir = dir.Parent)
        {
            var folder = Path.Combine(dir.FullName, "recordings", "yards", version);
            if (Directory.Exists(folder)) return folder;
        }
        return root;
    }
    readonly Dictionary<ulong, double[][]> cached = new();

    public static void Export(World world, YardSurface.Source source, string folder, Prefab prefab, PrefabView view)
    {
        var seeds = new List<YardSolid.Point>();
        void Seed(Vector3 p) => seeds.Add(new(p.X, -p.Z, p.Y));
        for (int i = 0; i < view.D.NavCurves.Count; ++i)
            if (view.Valid(i)) for (int k = 0; k <= 10; ++k) Seed(view.Point(i, k / 10f));
        foreach (var service in world.Services(prefab)) Seed(service.Node.Position);
        var margin = YardSolid.MarginM;
        var mesh = YardSolid.Gather(source.Items, source.Game, Math.Floor(seeds.Min(p => p.X) - margin),
            Math.Floor(seeds.Min(p => p.Y) - margin), Math.Ceiling(seeds.Max(p => p.X) + margin),
            Math.Ceiling(seeds.Max(p => p.Y) + margin), seeds);
        if (mesh is null) return;
        var path = Path.Combine(folder, "lane_solids");
        Directory.CreateDirectory(path);
        File.WriteAllText(Path.Combine(path, $"{prefab.Uid:x16}.json"), JsonSerializer.Serialize(YardSolid.Compute(mesh).Solids));
    }

    public void Add(ulong uid, List<Vector3> points, int first, List<(int, LaneNote)> notes)
    {
        if (!cached.TryGetValue(uid, out var boxes))
        {
            var file = Path.Combine(root, $"{uid:x16}.json");
            if (!File.Exists(file)) return;
            boxes = JsonSerializer.Deserialize<double[][]>(File.ReadAllText(file)) ?? [];
            cached[uid] = boxes;
        }
        for (int i = first; i + 1 < points.Count; ++i)
        {
            var p = Lane.Flat(points[i]);var q = Lane.Flat(points[i + 1]);
            var e = Edges(p.X, p.Y, q.X, q.Y, boxes, World.LaneSpacing / 2);
            if (e is {} bounds) notes.Add((i, new LaneNote("service_edges", 0, 0, null) {Edges = bounds}));
        }
    }

    public readonly record struct Span(double Length, double Left, double Right);

    public static Span? Edges(double x, double y, double x1, double y1, double[][] boxes, double half)
    {
        double length = double.Hypot(x1 - x, y1 - y);
        if (length == 0) return null;
        double c = (x1 - x) / length, s = (y1 - y) / length, left = half, right = -half;
        foreach (var box in boxes)
        {
            double dx = box[2] - box[0], dy = box[3] - box[1];
            double px = box[0] - x, py = box[1] - y;
            double u = px * c + py * s, v = py * c - px * s;
            if (u + Math.Max(0, dx*c) + Math.Max(0, dy*s) < 0 || u + Math.Min(0, dx*c) + Math.Min(0, dy*s) > length ||
                v + Math.Min(0, -dx*s) + Math.Min(0, dy*c) > left || v + Math.Max(0, -dx*s) + Math.Max(0, dy*c) < right) continue;
            double lo = double.PositiveInfinity, hi = double.NegativeInfinity;
            void Include(double d) {lo = Math.Min(lo, d);hi = Math.Max(hi, d);}
            void Edge(double a, double b, double da, double db)
            {
                if (a >= 0 && a <= length) Include(b);
                if (da == 0) return;
                double t = -a / da;
                if (t >= 0 && t <= 1) Include(b + t * db);
                t = (length - a) / da;
                if (t >= 0 && t <= 1) Include(b + t * db);
            }
            Edge(u, v, dx*c, -dx*s);
            Edge(u + dx*c, v - dx*s, dy*s, dy*c);
            Edge(u + dx*c + dy*s, v - dx*s + dy*c, -dx*c, dx*s);
            Edge(u + dy*s, v + dy*c, -dy*s, -dy*c);
            if (lo >= 0) left = Math.Min(left, lo);
            else if (hi <= 0) right = Math.Max(right, hi);
            else {left = 0;right = 0;}
        }
        return left < half || right > -half ? new(length, left, right) : null;
    }
}
