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
// --junction-stats: the whole map (about 40 s): how often each TrafficRule token, Blinker value,
//   PriorityModifier / AdditivePriority and intersection flag value occur, by prefab and by
//   descriptor, with examples; Blinker against the turn of the paths through the curve; intersection
//   records of one descriptor grouped by point (within 0.1 m in descriptor space) against their flags.
static class JunctionDump
{
    public static bool Handles(Dictionary<string, string> options) => options.ContainsKey("--dump-junction-near") || options.ContainsKey("--dump-junction") || options.ContainsKey("--junction-stats") || options.ContainsKey("--junction-signs");

    // --junction-signs <regex>: the map's sign items whose model (token, model path or name) matches,
    // with the nearest prefab within 30 m that has navigation curves: its descriptor, whether it has
    // semaphores, and its nodes. Up to 3 examples per descriptor, 300 in all; counts for all.
    static int Signs(World world, string pattern)
    {
        world.RequireAll();
        var regex = new System.Text.RegularExpressions.Regex(pattern, System.Text.RegularExpressions.RegexOptions.IgnoreCase);
        var prefabs = world.Map.MapItems.Values.OfType<Prefab>().Where(p => p.Nodes.Count >= 3).ToList();
        var cells = new Dictionary<(int, int), List<Prefab>>();
        foreach (var p in prefabs) foreach (var k in p.Nodes.Select(n => ((int)Math.Floor(n.Position.X / 64), (int)Math.Floor(n.Position.Z / 64))).Distinct())
        {if (!cells.TryGetValue(k, out var l)) cells[k] = l = new();l.Add(p);}
        var byDescriptor = new Dictionary<string, List<object>>();var counts = new Dictionary<string, int>();var models = new Dictionary<string, int>();
        foreach (var s in world.Map.MapItems.Values.OfType<TruckLib.ScsMap.Sign>())
        {
            if (s.Node is null) continue;
            string token = s.Model.ToString(), desc = world.SignModel(token) ?? "";
            if (!regex.IsMatch(token + " " + desc)) continue;
            models[token + " " + desc] = models.GetValueOrDefault(token + " " + desc) + 1;
            var at = s.Node.Position;
            int cx = (int)Math.Floor(at.X / 64), cz = (int)Math.Floor(at.Z / 64);
            Prefab? best = null;double bestD = 30;
            for (int dx = -1; dx <= 1; ++dx) for (int dz = -1; dz <= 1; ++dz)
                if (cells.TryGetValue((cx + dx, cz + dz), out var list))
                    foreach (var p in list) {double dd = p.Nodes.Min(n => Vector2.Distance(Lane.Flat(n.Position), Lane.Flat(at)));if (dd < bestD) {bestD = dd;best = p;}}
            string key = best is null ? "(no prefab within 30 m)" : world.DescriptorPath(best) ?? best.Model.ToString();
            counts[key] = counts.GetValueOrDefault(key) + 1;
            if (!byDescriptor.TryGetValue(key, out var ex)) byDescriptor[key] = ex = new();
            if (ex.Count < 3 && byDescriptor.Values.Sum(v => v.Count) < 300 && best is not null)
            {
                var d = world.Descriptor(best);
                ex.Add(new {sign = s.Uid.ToString("x"), model = token, model_desc = desc, ros = R(at.X, -at.Z), prefab = best.Uid.ToString("x"), prefab_model = best.Model.ToString(), distance_m = Math.Round(bestD, 1),
                    semaphores = d?.Semaphores.Count ?? -1, nodes = best.Nodes.Select(n => R(n.Position.X, -n.Position.Z)).ToList()});
            }
        }
        Console.WriteLine(JsonSerializer.Serialize(new {pattern, models = models.OrderByDescending(x => x.Value).ToDictionary(x => x.Key, x => x.Value),
            descriptors = counts.OrderByDescending(x => x.Value).Select(x => new {descriptor = x.Key, signs = x.Value, examples = byDescriptor.GetValueOrDefault(x.Key)}).ToList()}, new JsonSerializerOptions {WriteIndented = true}));
        return 0;
    }

    public static int Run(Dictionary<string, string> options, string game)
    {
        using var world = new World(game);
        if (options.ContainsKey("--junction-stats")) return Stats(world, options.GetValueOrDefault("--out"));
        if (options.TryGetValue("--junction-signs", out var pattern)) return Signs(world, pattern);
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

    sealed class Tally
    {
        public long Records, Prefabs;public readonly HashSet<string> Descriptors = new();public string Example = "";
        public void Add(int prefabs, string descriptor, string example) {Records += prefabs;if (Descriptors.Add(descriptor)) Prefabs += prefabs;if (Example.Length == 0) Example = example;}
    }

    static int Stats(World world, string? out_)
    {
        world.RequireAll();
        // Prefab instances per descriptor, with an example uid and node position.
        var byDescriptor = new Dictionary<string, (int count, Prefab example)>();
        foreach (var p in world.Map.MapItems.Values.OfType<Prefab>().OrderBy(p => p.Uid))
        {
            var path = world.DescriptorPath(p);
            if (path is null) continue;
            byDescriptor[path] = byDescriptor.TryGetValue(path, out var e) ? (e.count + 1, e.example) : (1, p);
        }
        var tables = new Dictionary<string, Dictionary<string, Tally>>();
        void Add(string table, string key, int count, string descriptor, string example)
        {
            if (!tables.TryGetValue(table, out var t)) tables[table] = t = new();
            if (!t.TryGetValue(key, out var x)) t[key] = x = new();
            x.Add(count, descriptor, example);
        }
        int descriptors = 0;long curvesTotal = 0, recordsTotal = 0;
        // --out: one JSON line per descriptor (descriptor space on the ROS plane: x, -z) for offline analysis.
        using var export = out_ is null ? null : new StreamWriter(out_);
        foreach (var (path, (count, example)) in byDescriptor.OrderBy(x => x.Key, StringComparer.Ordinal))
        {
            var d = world.Descriptor(example);
            if (d is null || d.NavCurves.Count == 0) continue;
            ++descriptors;curvesTotal += (long)d.NavCurves.Count * count;recordsTotal += (long)d.Intersections.Count * count;
            var o = Lane.Flat(example.Nodes[0].Position);
            string ex(string what) => $"{example.Uid:x} {example.Model} {what} ({o.X:F0}, {o.Y:F0})";
            bool Any(int c) => c >= 0 && c < d.NavCurves.Count;
            // Every path from an entry curve to an exit (small-vehicle curves too) and its heading change.
            var exitOf = new Dictionary<int, int>();
            for (int k = 0; k < d.Nodes.Count; ++k) foreach (var c in d.Nodes[k].OutputLines.Where(Any)) exitOf.TryAdd(c, k);
            var paths = new List<(int from, int to, List<int> curves, double turn)>();
            for (int k = 0; k < d.Nodes.Count; ++k)
                foreach (var c0 in d.Nodes[k].InputLines.Where(Any).Distinct())
                {
                    var stack = new Stack<List<int>>();stack.Push([c0]);
                    while (stack.Count > 0 && paths.Count < 20000)
                    {
                        var pth = stack.Pop();int last = pth[^1];
                        if (exitOf.TryGetValue(last, out var kOut)) {paths.Add((k, kOut, pth, Signed(Dir(d.NavCurves[pth[0]], 0), Dir(d.NavCurves[last], 1))));continue;}
                        foreach (var nx in d.NavCurves[last].NextLines.Where(Any).Distinct()) if (!pth.Contains(nx) && pth.Count < 48) stack.Push([..pth, nx]);
                    }
                }
            static string TurnClass(double? t) => t is not double v ? "no path" : v > 150 || v < -150 ? "u-turn" : v > 20 ? "left" : v < -20 ? "right" : "straight";
            // A curve's turn: the path through it with the smallest heading change.
            var turnOf = new Dictionary<int, double>();
            foreach (var p in paths) foreach (var c in p.curves) if (!turnOf.TryGetValue(c, out var t0) || Math.Abs(p.turn) < Math.Abs(t0)) turnOf[c] = p.turn;
            for (int c = 0; c < d.NavCurves.Count; ++c)
            {
                var n = d.NavCurves[c];
                string turn = TurnClass(turnOf.TryGetValue(c, out var tt) ? tt : null);
                Add("traffic_rule", n.TrafficRule.ToString(), count, path, ex($"curve {c}"));
                Add("traffic_rule_by_path_turn", $"{n.TrafficRule} / path {turn}", count, path, ex($"curve {c}"));
                Add("blinker", n.Blinker.ToString(), count, path, ex($"curve {c}"));
                Add("priority", $"modifier {(byte)n.PriorityModifier} additive {n.AdditivePriority}", count, path, ex($"curve {c}"));
                Add("priority_by_kind", $"modifier {(byte)n.PriorityModifier} additive {n.AdditivePriority} / {(n.SemaphoreId >= 0 ? "semaphore" : "no semaphore")} / {(d.Nodes.Any(k => k.InputLines.Contains(c)) ? "entry curve" : "inner curve")}", count, path, ex($"curve {c}"));
                Add("low_probability_limit_displacement", $"low_probability {n.LowProbability} limit_displacement {n.LimitDisplacement}", count, path, ex($"curve {c}"));
            }
            // Per path: the blinkers and the non-zero priority modifiers on its curves against its turn.
            foreach (var p in paths)
            {
                var blink = string.Join('+', p.curves.Select(c => d.NavCurves[c].Blinker).Where(b => b != TruckLib.Models.Ppd.BlinkerType.NoBlinker).Distinct().Order());
                var prio = string.Join(',', p.curves.Select(c => (int)(byte)d.NavCurves[c].PriorityModifier).Where(v => v != 0).Distinct().Order());
                bool light = p.curves.Any(c => d.NavCurves[c].SemaphoreId >= 0);
                string turn = TurnClass(p.turn);
                Add("path_blinker_by_turn", $"path {turn} / blinkers [{blink}]", count, path, ex($"path {string.Join(',', p.curves)}"));
                Add("path_priority_by_turn", $"path {turn} / modifiers [{prio}] / {(light ? "semaphore" : "no semaphore")}", count, path, ex($"path {string.Join(',', p.curves)}"));
            }
            // Intersection records: a record with a count n in bits 4-7 opens a group of n records
            // (its followers have flags 0); bits 16-18 the group's kind. Where the records lie on their curves.
            for (int i = 0; i < d.Intersections.Count; ++i)
            {
                var x = d.Intersections[i];
                Add("intersection_flags", Flags(x.Flags.Bits), count, path, ex($"record {i}"));
                uint n = (x.Flags.Bits >> 4) & 15;
                if (n == 0) continue;
                var group = d.Intersections.Skip(i).Take((int)n).ToList();
                bool followers = group.Count == n && group.Skip(1).All(g => g.Flags.Bits == 0);
                string Where(Intersection g) => g.CurveId >= d.NavCurves.Count ? "?" : g.Position < .05f ? "start" : g.Position >= d.NavCurves[(int)g.CurveId].Length - .05f ? "end" : "middle";
                var curves = group.Select(g => (int)g.CurveId).Where(Any).ToList();
                // Crossing angle of the first two records' curves at their points (degrees, 0-90).
                string angle = "";
                if (group.Count >= 2 && curves.Count >= 2)
                {
                    var a = Dir(d.NavCurves[curves[0]], ParamAt(d.NavCurves[curves[0]], group[0].Position));var b = Dir(d.NavCurves[curves[1]], ParamAt(d.NavCurves[curves[1]], group[1].Position));
                    double deg = Math.Abs(Signed(a, b));
                    angle = $" / angle {(deg > 90 ? 180 - deg : deg) switch {< 10 => "<10", < 30 => "10-30", < 60 => "30-60", _ => "60-90"}}";
                }
                bool sameRadius = group.All(g => Math.Abs(g.Radius - group[0].Radius) < .01f);
                Add("intersection_groups", $"kind {x.Flags.Bits >> 16} / count {n} / followers {(followers ? "flags 0" : "other")} / on curves [{string.Join(',', group.Select(Where))}]{angle} / radius {(sameRadius ? "same" : "differs")}", count, path, ex($"record {i}"));
                // The two curves' priority modifiers and path turns (crossings and merges of two).
                if (n == 2 && curves.Count == 2)
                {
                    string Of(int c) => $"{(byte)d.NavCurves[c].PriorityModifier}:{TurnClass(turnOf.TryGetValue(c, out var t) ? t : null)}";
                    var pair = new[] {Of(curves[0]), Of(curves[1])}.Order();
                    Add("intersection_pair_priorities", $"kind {x.Flags.Bits >> 16} / {string.Join(" vs ", pair)}", count, path, ex($"record {i}"));
                }
            }
            if (export is not null)
            {
                Vector2 F(Vector3 v) => new(v.X, -v.Z);
                double[] P(Vector2 v) => R(v.X, v.Y);
                export.WriteLine(JsonSerializer.Serialize(new
                {
                    descriptor = path, prefabs = count, example = example.Uid.ToString("x"), model = example.Model.ToString(), at = P(o),
                    nodes = d.Nodes.Select((n, k) => new {node = k, at = P(F(n.Position)), dir = P(F(n.Direction)), inputs = n.InputLines.Where(Any).Distinct(), outputs = n.OutputLines.Where(Any).Distinct()}),
                    curves = d.NavCurves.Select((c, i) => new
                    {
                        curve = i, length = Math.Round(c.Length, 2), next = c.NextLines.Where(Any).Distinct(), prev = c.PreviousLines.Where(Any).Distinct(),
                        points = Enumerable.Range(0, Math.Max(2, (int)Math.Ceiling(c.Length) + 1)).Select(j => P(F(Lane.Curve(c, (float)j / Math.Max(1, (int)Math.Ceiling(c.Length)))))),
                        semaphore = c.SemaphoreId, rule = c.TrafficRule.ToString(), prio = (int)(byte)c.PriorityModifier, additive = c.AdditivePriority, blinker = (int)c.Blinker,
                        low = c.LowProbability, limit = c.LimitDisplacement, vehicles = (int)c.AllowedVehicles,
                    }),
                    paths = paths.Select(p => new {from = p.from, to = p.to, curves = p.curves, turn = Math.Round(p.turn, 1)}),
                    intersections = d.Intersections.Select(x => new {curve = x.CurveId, position = Math.Round(x.Position, 3), radius = Math.Round(x.Radius, 3), flags = x.Flags.Bits}),
                }, new JsonSerializerOptions {NumberHandling = System.Text.Json.Serialization.JsonNumberHandling.AllowNamedFloatingPointLiterals}));
            }
        }
        var rules = world.DefUnits("traffic_rule");
        object Table(Dictionary<string, Tally> t) => t.OrderByDescending(x => x.Value.Records).Select(x => new {key = x.Key, records = x.Value.Records, prefabs = x.Value.Prefabs, descriptors = x.Value.Descriptors.Count, example = x.Value.Example}).ToList();
        Console.WriteLine(JsonSerializer.Serialize(new
        {
            descriptors, prefabs = byDescriptor.Values.Sum(x => x.count), curves = curvesTotal, intersection_records = recordsTotal,
            note = "records: curves (or paths, records) over all prefab instances; prefabs: instances of the descriptors with it; descriptors: distinct descriptors",
            tables = tables.ToDictionary(t => t.Key, t => Table(t.Value)),
            // The definitions of the curve traffic rule tokens (/def/world/traffic_rule*.sii units ending in the token).
            traffic_rule_definitions = tables["traffic_rule"].Keys.Where(k => k.Length > 0).ToDictionary(k => k, k => rules.Where(u => u.Key == k || u.Key.EndsWith("." + k)).Select(u => u.Key + " = " + u.Value).ToList()),
        }, new JsonSerializerOptions {WriteIndented = true}));
        return 0;
    }
    static Vector2 Dir(NavCurve c, float t) {var v = Lane.Curve(c, t, true);return Vector2.Normalize(new Vector2(v.X, -v.Z));}
}
