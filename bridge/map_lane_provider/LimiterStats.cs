using System.Diagnostics;
using System.Numerics;
using System.Text.Json;
using TruckLib.ScsMap;

// --limiter-stats [--out <file>] (P1-7 review): the whole installed map's walls that close roads to the
// player (PlayerLimiters.cs) and the other building schemes placed across drivable lanes. JSON to stdout:
// - per limiter scheme: items by DLC guard and collision, and where the guarded ones lie (the map
//   archives holding their sector);
// - per scheme (limiters, "event wall" and every other scheme with collision): items that cross a
//   drivable lane at its height (road lanes, truck prefab curves) and how;
// - direction blockers: per item the side the crossing lanes go to (left or right of the item's node ->
//   forward node direction), on one-way roads, two-way roads and prefab curves;
// - prefab exits the walker's check closes, with the first check (straight on 15 m past the exit
//   node) and with the lane the exit leads into (PlayerLimiters.After).
// --out also writes one JSON line per crossing of a limiter or event wall. About 2-4 minutes.
static class LimiterStats
{
    public static bool Handles(Dictionary<string, string> o) => o.ContainsKey("--limiter-stats");
    public static int Run(Dictionary<string, string> options, string game)
    {
        var watch = Stopwatch.StartNew();
        using var world = new World(game);
        world.RequireAll();
        var map = world.Map;
        void Log(string text) => Console.Error.WriteLine($"{watch.Elapsed.TotalSeconds:F0} s: {text}");
        Log($"{world.Sectors} sectors, {map.MapItems.Count} items");
        var units = PlayerLimiters.SchemeUnits(world);
        var limiterNames = units.Where(u => System.Text.RegularExpressions.Regex.IsMatch(u.Value.Body, @"\bplayer_limiter\s*:\s*true\b")).ToDictionary(u => u.Key, u => u.Value.Name);
        var buildings = map.MapItems.Values.OfType<Buildings>().Where(b => b.Node is not null && b.ForwardNode is not null).ToList();
        Log($"{buildings.Count} buildings items, {units.Count} schemes, limiters: {string.Join(", ", limiterNames.Keys)}");

        // 1. Limiter items by scheme, guard and collision; the archives holding a guarded item's sector.
        var archives = world.SectorArchives();
        static (int, int) Sector(Vector3 p) => ((int)Math.Floor(p.X / Map.SectorSize), (int)Math.Floor(p.Z / Map.SectorSize));
        var byKind = buildings.Where(b => limiterNames.ContainsKey(b.Name.ToString()))
            .GroupBy(b => (scheme: b.Name.ToString(), guard: b.DlcGuard, collision: b.Collision))
            .OrderBy(g => g.Key.scheme).ThenBy(g => g.Key.guard).ThenBy(g => g.Key.collision)
            .Select(g => new
            {
                g.Key.scheme, name = limiterNames[g.Key.scheme], g.Key.guard, g.Key.collision, items = g.Count(), km = Math.Round(g.Sum(b => b.Length) / 1000, 2),
                archives = g.SelectMany(b => archives.Where(a => a.Value.Contains(Sector(b.Node.Position))).Select(a => a.Key)).GroupBy(a => a).ToDictionary(a => a.Key, a => a.Count()),
                examples = g.Take(3).Select(b => new {uid = b.Uid.ToString("x"), at = new[] {Math.Round(b.Node.Position.X, 1), Math.Round(-b.Node.Position.Z, 1)}}),
            }).ToList();
        Log("limiter items counted");

        // 2. Crossings with drivable lanes at their height: limiters and the event wall (2 m pieces, all
        // guards and both collision states), every other scheme with collision (6 m pieces).
        var special = limiterNames.Keys.Append("mod_scene_15").ToHashSet();
        var nameOf = units.ToDictionary(u => u.Key, u => u.Value.Name);
        var walls = new PlayerLimiters(map, special.ToDictionary(s => s, s => s), b => true, 2);
        var others = new PlayerLimiters(map, units.Keys.Where(s => !special.Contains(s)).ToDictionary(s => s, s => s), b => b.Collision, 6);
        Log($"indexed {walls.Count} limiter/event walls, {others.Count} other buildings with collision");
        var records = new List<(int Index, bool Other, int Sign, string Lane, bool OneWay, bool Hidden, ulong Item, int Curve)>();
        static int Sign(Vector2 wall, Vector2 travel) => wall.X * travel.Y - wall.Y * travel.X > 0 ? 1 : -1;   // +1: the lane goes to the wall's left
        void Test(List<Vector3> line, string lane, bool oneWay, bool hidden, ulong item, int curve)
        {
            foreach (var (idx, set) in new[] {(walls, false), (others, true)}.Select(x => (x.Item1, x.Item2)))
                foreach (var c in idx.Crossings(line))
                    records.Add((c.Item, set, Sign(c.WallDir, Lane.Flat(line[c.Index + 1]) - Lane.Flat(line[c.Index])), lane, oneWay, hidden, item, curve));
        }
        int roads = 0, curves = 0;
        // --limiter-stats-part exits: only the limiter counts and the exit check (about half the time).
        bool exitsOnly = options.GetValueOrDefault("--limiter-stats-part") == "exits";
        foreach (var road in exitsOnly ? [] : map.MapItems.Values.OfType<Road>())
        {
            LaneGeometry g;
            try {g = world.Geometry(road);} catch (InvalidOperationException) {continue;}
            if (road.Node is null || road.ForwardNode is null) continue;
            bool oneWay = g.Lanes(true).Length == 0 || g.Lanes(false).Length == 0;
            int n = Math.Max(1, (int)Math.Ceiling(road.Length / 3));
            for (int lane = 0; lane < g.Centers.Length; ++lane)
            {
                if (!g.Drivable[lane]) continue;
                var line = Enumerable.Range(0, n + 1).Select(i => Lane.Point(road, g.Forward[lane] ? (float)i / n : 1 - (float)i / n, g.Centers[lane])).ToList();
                Test(line, "road", oneWay, !road.ShowInUiMap, road.Uid, lane);
            }
            ++roads;
        }
        Log($"{roads} roads tested");
        foreach (var prefab in exitsOnly ? [] : map.MapItems.Values.OfType<Prefab>())
        {
            if (prefab.Nodes is null || prefab.Nodes.Any(x => x is not Node) || PrefabView.Of(world, prefab) is not PrefabView view) continue;
            for (int c = 0; c < view.D.NavCurves.Count; ++c)
            {
                if (!view.Valid(c)) continue;
                Test(PlayerLimiters.PathLine(view, [c]), "prefab", true, false, prefab.Uid, c);
                ++curves;
            }
        }
        Log($"{curves} prefab curves tested, {records.Count} crossings");
        var crossingByScheme = records.GroupBy(r => (r.Other, scheme: (r.Other ? others.items : walls.items)[r.Index].Scheme))
            .Select(g => new
            {
                g.Key.scheme, name = nameOf.GetValueOrDefault(g.Key.scheme, ""), limiter = limiterNames.ContainsKey(g.Key.scheme),
                items_crossing = g.Select(r => r.Index).Distinct().Count(),
                items_total = buildings.Count(b => b.Name.ToString() == g.Key.scheme),
                crossings = g.Count(), road_lanes = g.Count(r => r.Lane == "road"), hidden_road_lanes = g.Count(r => r.Lane == "road" && r.Hidden), prefab_curves = g.Count(r => r.Lane == "prefab"),
                by_guard_collision = g.Key.Other ? null : g.GroupBy(r => $"{walls.items[r.Index].Guard}/{(walls.items[r.Index].Collision ? "collision" : "no collision")}").ToDictionary(x => x.Key, x => x.Select(r => r.Index).Distinct().Count()),
            }).OrderByDescending(x => x.items_crossing).ToList();

        // 3. Direction blockers: the sides the crossing lanes go to, per item.
        object Sides(string scheme)
        {
            var per = records.Where(r => !r.Other && walls.items[r.Index].Scheme == scheme && walls.items[r.Index].Collision && walls.items[r.Index].Guard == 0).GroupBy(r => r.Index).ToList();
            string Kind(IEnumerable<int> signs) => signs.Distinct().Count() > 1 ? "both" : signs.First() > 0 ? "left only" : "right only";
            return new
            {
                items = per.Count,
                one_way_road_only = per.Where(g => g.All(r => r.Lane == "road" && r.OneWay)).GroupBy(g => Kind(g.Select(r => r.Sign))).ToDictionary(x => x.Key, x => x.Count()),
                two_way_road = per.Where(g => g.Any(r => r.Lane == "road" && !r.OneWay)).GroupBy(g => Kind(g.Select(r => r.Sign))).ToDictionary(x => x.Key, x => x.Count()),
                prefab_curves_only = per.Where(g => g.All(r => r.Lane == "prefab")).GroupBy(g => Kind(g.Select(r => r.Sign))).ToDictionary(x => x.Key, x => x.Count()),
                mixed = per.Count(g => g.Any(r => r.Lane == "prefab") && g.Any(r => r.Lane == "road")),
            };
        }
        var sample = records.Where(r => !r.Other && walls.items[r.Index].Uid == 0x40f8ca84354f0000UL).Select(r => new {lane = r.Lane, item = r.Item.ToString("x"), curve = r.Curve, side = r.Sign > 0 ? "left" : "right"}).ToList();

        // 4. Prefab exits the walker's check closes: straight on 15 m (the first check) or along the lane
        // the exit leads into, with the walker's walls (PlayerLimiters.Keep).
        var keep = new PlayerLimiters(map, limiterNames);
        // Variants: straight 15 m (the first check), along the lane 15 m (the walker), 30 m and 60 m.
        string[] names = ["straight_15", "along_15", "along_30", "along_60"];
        var closedPaths = new int[names.Length];var closedExits = names.Select(_ => new HashSet<(ulong, int, int)>()).ToArray();
        int paths = 0;
        var exitAll = new HashSet<(ulong, int, int)>();
        var onlyOldExamples = new List<object>();
        foreach (var prefab in map.MapItems.Values.OfType<Prefab>())
        {
            if (prefab.Nodes is null || prefab.Nodes.Any(x => x is not Node) || prefab.Ferry is not null || PrefabView.Of(world, prefab) is not PrefabView view) continue;
            var exitOf = LaneGraph.ExitOf(view);
            for (int k = 0; k < view.N; ++k)
            {
                var inputs = view.D.Nodes[k].InputLines.Where(view.Valid).Distinct().ToArray();
                if (inputs.Length == 0) continue;
                foreach (var g in LaneGraph.Paths(view, inputs, k, exitOf).GroupBy(p => p.exit))
                {
                    var all = names.Select(_ => true).ToArray();
                    foreach (var p in g)
                    {
                        var line = PlayerLimiters.PathLine(view, p.curves);
                        var dir = view.Direction(p.curves[^1], 1);
                        ++paths;
                        for (int v = 0; v < names.Length; ++v)
                        {
                            var beyond = v == 0 ? PlayerLimiters.Straight(line[^1], dir) : PlayerLimiters.After(world, prefab, view, g.Key, line[^1], dir, v == 1 ? 15 : v == 2 ? 30 : 60);
                            bool closed = keep.FirstCrossing([..line, ..beyond]) is not null;
                            if (closed) ++closedPaths[v];
                            all[v] &= closed;
                        }
                    }
                    var key = (prefab.Uid, k, g.Key);exitAll.Add(key);
                    for (int v = 0; v < names.Length; ++v) if (all[v]) closedExits[v].Add(key);
                    if (all[0] && !all[1] && onlyOldExamples.Count < 12)
                    {
                        var at = Lane.Flat(prefab.Nodes[view.MapIndex(g.Key)].Position);
                        onlyOldExamples.Add(new {prefab = prefab.Uid.ToString("x"), model = prefab.Model.ToString(), entry = k, exit = g.Key, at = new[] {Math.Round(at.X, 1), Math.Round(at.Y, 1)}, along_30 = all[2]});
                    }
                }
            }
        }
        Log($"{exitAll.Count} prefab exits checked");
        var result = new
        {
            seconds = Math.Round(watch.Elapsed.TotalSeconds),
            buildings = buildings.Count, limiter_schemes = limiterNames, limiter_items = byKind,
            crossings = crossingByScheme,
            direction = new {scheme30 = Sides("scheme30"), scheme29 = Sides("scheme29"), scheme18 = Sides("scheme18"), truck_hit_40f8ca84354f0000 = sample},
            exits = new {checked_exits = exitAll.Count, paths, closed_exits = names.Select((n, v) => (n, v)).ToDictionary(x => x.n, x => closedExits[x.v].Count), closed_paths = names.Select((n, v) => (n, v)).ToDictionary(x => x.n, x => closedPaths[x.v]),
                exits_only_straight_15_not_along_15 = closedExits[0].Except(closedExits[1]).Count(), exits_only_along_15_not_straight_15 = closedExits[1].Except(closedExits[0]).Count(),
                exits_only_straight_15_not_along_30 = closedExits[0].Except(closedExits[2]).Count(), only_straight_examples = onlyOldExamples},
        };
        Console.WriteLine(JsonSerializer.Serialize(result, new JsonSerializerOptions {WriteIndented = true}));
        if (options.TryGetValue("--out", out var file))
            File.WriteAllLines(file, records.Where(r => !r.Other).Select(r => JsonSerializer.Serialize(new {wall = walls.items[r.Index].Uid.ToString("x"), scheme = walls.items[r.Index].Scheme, guard = walls.items[r.Index].Guard, collision = walls.items[r.Index].Collision,
                side = r.Sign > 0 ? "left" : "right", lane = r.Lane, one_way = r.OneWay, hidden = r.Hidden, item = r.Item.ToString("x"), curve = r.Curve})));
        return 0;
    }
}
