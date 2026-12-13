using System.Globalization;
using System.Numerics;
using System.Text.Json;
using TruckLib;
using TruckLib.Models.Ppd;
using TruckLib.ScsMap;

// Right of way data of the prefab descriptors (P2-5a), for reading the values off real junctions:
// --dump-junction-near x,y[,radius] (ROS world, radius 60 m) and/or --dump-junction <uid>[,<uid>...]:
//   per prefab its nodes, every navigation curve (from/to node, length, ends in world, next and
//   previous curves, the right of way fields) and every intersection record (curve, position as
//   given, as a world point, radius, flags), and the map's sign items around it. JSON on stdout.
static class JunctionDump
{
    public static bool Handles(Dictionary<string, string> options) => options.ContainsKey("--dump-junction-near") || options.ContainsKey("--dump-junction");
    public static int Run(Dictionary<string, string> options, string game)
    {
        using var world = new World(game);
        var uids = options.TryGetValue("--dump-junction", out var list)
            ? list.Split(',', StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries).Select(u => ulong.Parse(u.StartsWith("0x") ? u[2..] : u, NumberStyles.HexNumber)).ToList() : [];
        (Vector3 at, float radius)? near = null;
        if (options.TryGetValue("--dump-junction-near", out var area))
        {
            var v = area.Split(',').Select(x => float.Parse(x, CultureInfo.InvariantCulture)).ToArray();
            if (v.Length is not (2 or 3)) throw new ArgumentException("--dump-junction-near takes x,y[,radius] (ROS world, m)");
            near = (new Vector3(v[0], 0, -v[1]), v.Length > 2 ? v[2] : 60);
        }
        if (near is {} n) world.Require([n.at], Math.Max(n.radius, 1) + 200);
        if (uids.Any(u => !world.Map.MapItems.ContainsKey(u))) world.RequireAll();
        var prefabs = new List<Prefab>();
        foreach (var u in uids)
            if (world.Map.MapItems.TryGetValue(u, out var item) && item is Prefab p) prefabs.Add(p);
            else Console.Error.WriteLine($"prefab {u:x16} not in the map");
        if (near is {} m)
            foreach (var p in world.Map.MapItems.Values.OfType<Prefab>().Where(p => p.Nodes.Any(x => Vector2.Distance(Lane.Flat(x.Position), Lane.Flat(m.at)) <= m.radius)).OrderBy(p => p.Uid))
                if (!prefabs.Any(q => q.Uid == p.Uid)) prefabs.Add(p);
        var result = prefabs.Select(p => Prefab(world, p)).ToList();
        // Sign items of the map within 40 m of the prefabs' nodes (give way and stop signs stand beside the approach).
        var points = prefabs.SelectMany(p => p.Nodes.Select(x => Lane.Flat(x.Position))).ToList();
        var signs = world.Map.MapItems.Values.OfType<TruckLib.ScsMap.Sign>().Where(s => s.Node is not null && points.Any(q => Vector2.Distance(q, Lane.Flat(s.Node.Position)) <= 40)).OrderBy(s => s.Uid)
            .Select(s => new {uid = s.Uid.ToString("x"), model = s.Model.ToString(), model_desc = world.SignModel(s.Model.ToString()), variant = s.Variant.ToString(), ros = R(s.Node.Position.X, -s.Node.Position.Z),
                heading_deg = Math.Round(Math.Atan2(-Vector3.Transform(-Vector3.UnitZ, s.Node.Rotation).Z, Vector3.Transform(-Vector3.UnitZ, s.Node.Rotation).X) * 180 / Math.PI, 1)}).ToList();
        Console.WriteLine(JsonSerializer.Serialize(new {area = near is {} a ? new {x = a.at.X, y = -a.at.Z, radius_m = a.radius} : null, prefabs = result, signs}, new JsonSerializerOptions {WriteIndented = true}));
        return 0;
    }

    static double[] R(params double[] v) => v.Select(x => Math.Round(x, 2)).ToArray();
    // Heading change from a to b, left (counter-clockwise on the ROS plane) positive, degrees.
    static double Signed(Vector2 a, Vector2 b) => Math.Atan2(a.X * b.Y - a.Y * b.X, a.X * b.X + a.Y * b.Y) * 180 / Math.PI;
    // Curve parameter at an arc length along a descriptor curve (Hermite, sampled).
    static float ParamAt(NavCurve c, float metres)
    {
        const int n = 200;
        float s = 0;var last = Lane.Curve(c, 0);
        for (int i = 1; i <= n; ++i)
        {
            var p = Lane.Curve(c, (float)i / n);
            float step = Vector3.Distance(last, p);
            if (s + step >= metres) return ((i - 1) + (step > 0 ? (metres - s) / step : 0)) / n;
            s += step;last = p;
        }
        return 1;
    }
    public static string Flags(uint bits) => "0x" + bits.ToString("x8");

    static object Prefab(World world, Prefab p)
    {
        var d = world.Descriptor(p);
        var view = PrefabView.Of(world, p, curves: false);
        if (d is null || view is null)
            return new {uid = p.Uid.ToString("x"), model = p.Model.ToString(), descriptor = world.DescriptorPath(p), error = d is null ? "no descriptor" : $"descriptor nodes {d.Nodes.Count} != prefab nodes {p.Nodes.Count}"};
        int? FromNode(int c) {for (int k = 0; k < d.Nodes.Count; ++k) if (d.Nodes[k].InputLines.Contains(c)) return k;return null;}
        int? ToNode(int c) {for (int k = 0; k < d.Nodes.Count; ++k) if (d.Nodes[k].OutputLines.Contains(c)) return k;return null;}
        var nodes = Enumerable.Range(0, d.Nodes.Count).Select(k =>
        {
            var node = p.Nodes[view.MapIndex(k)];
            var beyond = node.ForwardItem?.Uid == p.Uid ? node.BackwardItem : node.BackwardItem?.Uid == p.Uid ? node.ForwardItem : null;
            var dir = Lane.Flat(view.Rotate(d.Nodes[k].Direction));
            return new
            {
                node = k, map_index = view.MapIndex(k), uid = node.Uid.ToString("x"), ros = R(node.Position.X, -node.Position.Z),
                // The descriptor node direction points out of the prefab.
                out_heading_deg = Math.Round(Math.Atan2(dir.Y, dir.X) * 180 / Math.PI, 1),
                beyond = beyond switch {Road r => $"road {r.Uid:x} {r.RoadType}", Prefab q => $"prefab {q.Uid:x} {q.Model}", null => null, var o => o.GetType().Name},
                input_curves = d.Nodes[k].InputLines.Distinct().ToArray(), output_curves = d.Nodes[k].OutputLines.Distinct().ToArray(),
            };
        }).ToList();
        var curves = d.NavCurves.Select((c, i) =>
        {
            var a = view.Direction(i, 0);var b = view.Direction(i, 1);
            return new
            {
                curve = i, name = c.Name.ToString(), from_node = FromNode(i), to_node = ToNode(i), length_m = Math.Round(c.Length, 2),
                start = R(view.Point(i, 0).X, -view.Point(i, 0).Z), end = R(view.Point(i, 1).X, -view.Point(i, 1).Z),
                start_heading_deg = Math.Round(Math.Atan2(a.Y, a.X) * 180 / Math.PI, 1), turn_deg = Math.Round(Signed(a, b), 1),
                next = c.NextLines.Distinct().ToArray(), prev = c.PreviousLines.Distinct().ToArray(),
                semaphore_id = c.SemaphoreId, traffic_rule = c.TrafficRule.ToString(), traffic_rule_value = "0x" + c.TrafficRule.Value.ToString("x"),
                priority_modifier = (int)(byte)c.PriorityModifier, additive_priority = c.AdditivePriority,
                blinker = c.Blinker.ToString(), blinker_value = (int)c.Blinker, low_probability = c.LowProbability, limit_displacement = c.LimitDisplacement,
                allowed_vehicles = c.AllowedVehicles.ToString(), leads_to_nodes = c.LeadsToNodes.ToString(), nav_node_index = c.NavNodeIndex,
                // About every metre, ROS world.
                points = Enumerable.Range(0, Math.Max(1, (int)Math.Ceiling(c.Length)) + 1).Select(j => {var w = view.Point(i, (float)j / Math.Max(1, (int)Math.Ceiling(c.Length)));return R(w.X, -w.Z);}).ToList(),
            };
        }).ToList();
        var intersections = d.Intersections.Select((x, i) =>
        {
            bool valid = x.CurveId < d.NavCurves.Count;
            var c = valid ? d.NavCurves[(int)x.CurveId] : null;
            object? Point(float t) {var w = view.ToWorld(Lane.Curve(c!, t));return R(w.X, -w.Z);}
            return new
            {
                index = i, curve = x.CurveId, position = Math.Round(x.Position, 3), radius = Math.Round(x.Radius, 3),
                flags = Flags(x.Flags.Bits), flags_bits = Enumerable.Range(0, 32).Where(b => x.Flags[b]).ToArray(), flags_low_byte = x.Flags.GetByte(0), flags_nibbles = Enumerable.Range(0, 8).Select(k => (x.Flags.Bits >> (4 * k)) & 15).ToArray(),
                curve_length_m = valid ? Math.Round(c!.Length, 2) : (double?)null,
                // Position read as metres along the curve, and as the curve parameter (when 0..1).
                at_if_metres = valid ? Point(ParamAt(c!, x.Position)) : null,
                at_if_parameter = valid && x.Position is >= 0 and <= 1 ? Point(x.Position) : null,
            };
        }).ToList();
        return new
        {
            uid = p.Uid.ToString("x"), model = p.Model.ToString(), variant = p.Variant.ToString(), look = p.Look.ToString(), descriptor = world.DescriptorPath(p), origin = p.Origin,
            semaphore_profile = p.SemaphoreProfile.ToString(), nodes, curves, intersections,
            signs = d.Signs.Select(s => new {name = s.Name.ToString(), model = s.Model.ToString(), part = s.Part.ToString(), ros = R(view.ToWorld(s.Position).X, -view.ToWorld(s.Position).Z)}).ToList(),
            semaphores = d.Semaphores.Select(s => new {semaphore_id = s.SemaphoreId, type = world.Resolve(s).ToString(), profile = s.Profile.ToString(), ros = R(view.ToWorld(s.Position).X, -view.ToWorld(s.Position).Z)}).ToList(),
        };
    }
}
