using System.Globalization;
using System.Numerics;
using System.Reflection;
using System.Text.Json;
using TruckLib.Models.Ppd;
using TruckLib.ScsMap;

// --dump-semaphores <uid>[,<uid>...] and/or --dump-semaphores-near x,y,radius (ROS world):
// prints, per prefab, its descriptor semaphores (list index, SemaphoreId, type, profile,
// locator in game and ROS world) and its navigation curves that carry a SemaphoreId.
// For joining the semaphores the game holds in memory to the map (research/semaphore_map_check.py).
// --dump-semaphores-find <type>[,<type>...] lists prefabs in the whole map with a navigation curve
// whose semaphore resolves to one of these types (descriptor type, or the profile slot of a
// UseProfile semaphore), up to 3 per prefab model and 40 in all.
static class SemaphoreDump
{
    public static bool Handles(Dictionary<string, string> options) => options.ContainsKey("--dump-semaphores") || options.ContainsKey("--dump-semaphores-near") || options.ContainsKey("--dump-semaphores-find");

    public static int Run(Dictionary<string, string> options, string game)
    {
        using var world = new World(game);
        if (options.TryGetValue("--dump-semaphores-find", out var wanted)) return Find(world, wanted.Split(',').Select(Enum.Parse<SemaphoreType>).ToHashSet());
        var uids = options.TryGetValue("--dump-semaphores", out var list)
            ? list.Split(',', StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries).Select(u => ulong.Parse(u.StartsWith("0x") ? u[2..] : u, NumberStyles.HexNumber)).ToList() : [];
        (Vector3 at, float radius)? near = null;
        if (options.TryGetValue("--dump-semaphores-near", out var area))
        {
            var v = area.Split(',').Select(x => float.Parse(x, CultureInfo.InvariantCulture)).ToArray();
            if (v.Length != 3) throw new ArgumentException("--dump-semaphores-near takes x,y,radius (ROS world, m)");
            near = (new Vector3(v[0], 0, -v[1]), v[2]);
        }
        // Sectors: around the area; uids alone are looked up in the whole map.
        if (near is {} n) world.Require([n.at], Math.Max(n.radius, 1));
        var missing = uids.Where(u => !world.Map.MapItems.ContainsKey(u)).ToList();
        if (missing.Count > 0) world.RequireAll();
        var prefabs = new List<Prefab>();
        foreach (var u in uids)
            if (world.Map.MapItems.TryGetValue(u, out var item) && item is Prefab p) prefabs.Add(p);
            else Console.Error.WriteLine($"prefab {u:x16} not in the map");
        if (near is {} m)
            foreach (var p in world.Map.MapItems.Values.OfType<Prefab>().Where(p => p.Nodes.Any(x => Vector2.Distance(Lane.Flat(x.Position), Lane.Flat(m.at)) <= m.radius)).OrderBy(p => p.Uid))
                if (!prefabs.Any(q => q.Uid == p.Uid)) prefabs.Add(p);
        var result = new List<object>();var others = new List<object>();var profiles = new HashSet<string>();
        object Pos(Vector3 g) => new {game = R(g.X, g.Y, g.Z), ros = R(g.X, -g.Z, g.Y)};
        foreach (var p in prefabs)
        {
            var d = world.Descriptor(p);
            var view = PrefabView.Of(world, p, curves: false);
            // Only prefabs with semaphores or curves bound to one in the area mode; every asked uid.
            bool asked = uids.Contains(p.Uid);
            if (d is not null) foreach (var s in d.Semaphores) profiles.Add(s.Profile.ToString());
            if (!asked && (d is null || d.Semaphores.Count == 0 && d.NavCurves.All(c => c.SemaphoreId < 0)))
            {
                // Listed briefly: a barrier the game holds outside prefab semaphores (yard, garage) is placed by its nodes.
                others.Add(new {uid = p.Uid.ToString("x16"), model = p.Model.ToString(), descriptor = world.DescriptorPath(p), nodes = p.Nodes.Select(x => Pos(x.Position)).ToList()});
                continue;
            }
            result.Add(new
            {
                uid = p.Uid.ToString("x16"),
                uid_short = p.Uid.ToString("x"),
                model = p.Model.ToString(),
                variant = p.Variant.ToString(),
                descriptor = world.DescriptorPath(p),
                origin = p.Origin,
                nodes = p.Nodes.Select(x => Pos(x.Position)).ToList(),
                error = d is null ? "no descriptor" : view is null ? $"descriptor nodes {d.Nodes.Count} != prefab nodes {p.Nodes.Count}" : null,
                semaphores = view is null ? null : d!.Semaphores.Select((s, i) =>
                {
                    var g = view.ToWorld(s.Position);
                    var f = view.Rotate(Vector3.Transform(-Vector3.UnitZ, s.Rotation));
                    var q = Quaternion.Normalize(view.Rotation * s.Rotation);
                    return new
                    {
                        index = i, semaphore_id = s.SemaphoreId, type = s.Type.ToString(), type_value = (int)s.Type, profile_slot_type = s.Type is SemaphoreType.UseProfile ? world.ProfileSlotType(s.Profile.ToString(), s.SemaphoreId)?.ToString() : null,
                        profile_slot_name = s.Type is SemaphoreType.UseProfile ? world.ProfileSlotName(s.Profile.ToString(), s.SemaphoreId) : null, profile = s.Profile.ToString(),
                        position = Pos(g), local = R(s.Position.X, s.Position.Y, s.Position.Z),
                        heading_ros = Math.Abs(f.X) + Math.Abs(f.Z) > 1e-3 ? Math.Round(Math.Atan2(-f.Z, f.X), 4) : (double?)null,
                        quaternion_wxyz_game = R(q.W, q.X, q.Y, q.Z),
                        other = Others(s),
                    };
                }).ToList(),
                curves = view is null ? null : d!.NavCurves.Select((c, i) => (c, i)).Where(x => x.c.SemaphoreId >= 0).Select(x =>
                {
                    int listIndex = d.Semaphores.FindIndex(s => s.SemaphoreId == (uint)x.c.SemaphoreId);
                    return new
                    {
                        curve = x.i, semaphore_id = x.c.SemaphoreId, semaphore_index = listIndex >= 0 ? listIndex : (int?)null,
                        small_vehicles_only = x.c.AllowedVehicles == AllowedVehicles.SmallVehicles,
                        start = Pos(view.Point(x.i, 0)), end = Pos(view.Point(x.i, 1)), length_m = Math.Round(x.c.Length, 2),
                    };
                }).ToList(),
            });
        }
        // Gate map items (barriers placed on their own, not in a prefab: yard and level-crossing gates).
        var gates = near is not {} r ? [] : world.Map.MapItems.Values.OfType<Gate>().Where(g => Vector2.Distance(Lane.Flat(g.Node.Position), Lane.Flat(r.at)) <= r.radius).OrderBy(g => g.Uid).Select(g =>
        {
            var q = g.Node.Rotation;
            var f = Vector3.Transform(-Vector3.UnitZ, q);
            return (object)new
            {
                uid = g.Uid.ToString("x16"), model = g.Model.ToString(), type = g.Type.ToString(),
                position = new {game = R(g.Node.Position.X, g.Node.Position.Y, g.Node.Position.Z), ros = R(g.Node.Position.X, -g.Node.Position.Z, g.Node.Position.Y)},
                heading_ros = Math.Round(Math.Atan2(-f.Z, f.X), 4), quaternion_wxyz_game = R(q.W, q.X, q.Y, q.Z),
                activation_points = g.ActivationPoints.Select(x => new {trigger = x.Trigger, ros = R(x.Node.Position.X, -x.Node.Position.Z, x.Node.Position.Y)}).ToList(),
            };
        }).ToList();
        Console.WriteLine(JsonSerializer.Serialize(new {area = near is {} a ? new {x = a.at.X, y = -a.at.Z, radius_m = a.radius} : null, prefabs = result, other_prefabs = others, gate_items = gates,
            semaphore_type_values = Enum.GetValues<SemaphoreType>().ToDictionary(v => v.ToString(), v => (int)v),
            profile_slot_names = world.ProfileSlotNames().ToDictionary(x => x, x => (object?)(World.ProfileSlotTypeOf(x)?.ToString())),
            profiles = profiles.Order().ToDictionary(x => x, x => world.ProfileText(x))}, new JsonSerializerOptions {WriteIndented = true}));
        return 0;
    }
    static int Find(World world, HashSet<SemaphoreType> wanted)
    {
        world.RequireAll();
        var found = new List<object>();var perModel = new Dictionary<string, int>();
        // Every matching descriptor (no cap): how many prefabs use it, an example, its entry lanes
        // (input curves per descriptor node, small-vehicle-only marked) and its semaphore curves.
        var descriptors = new Dictionary<string, (int count, ulong example, object detail)>();
        foreach (var p in world.Map.MapItems.Values.OfType<Prefab>().OrderBy(p => p.Uid))
        {
            string model = p.Model.ToString();
            var d = world.Descriptor(p);
            if (d is null || d.Semaphores.Count == 0 || PrefabView.Of(world, p) is null) continue;
            var hits = d.NavCurves.Select(c => c.SemaphoreId).Where(id => id >= 0).Distinct().Select(id => d.Semaphores.FirstOrDefault(s => s.SemaphoreId == (uint)id)).OfType<TruckLib.Models.Ppd.Semaphore>()
                .Select(s => (s, resolved: s.Type is SemaphoreType.UseProfile ? world.ProfileSlotType(s.Profile.ToString(), s.SemaphoreId) : s.Type)).Where(x => x.resolved is SemaphoreType r && wanted.Contains(r)).ToList();
            if (hits.Count == 0) continue;
            string path = world.DescriptorPath(p) ?? model;
            if (descriptors.TryGetValue(path, out var seen)) descriptors[path] = (seen.count + 1, seen.example, seen.detail);
            else descriptors[path] = (1, p.Uid, new
            {
                model,
                nodes = d.Nodes.Select((n, k) => new
                {
                    node = k,
                    input_curves = n.InputLines.Distinct().Where(c => c >= 0 && c < d.NavCurves.Count).Select(c => new {curve = c, small_vehicles_only = d.NavCurves[c].AllowedVehicles == AllowedVehicles.SmallVehicles,
                        // Semaphore curves this entry curve leads to along NextLines; "small" when the way there or the curve is small-vehicle-only.
                        reaches = Reaches(d, c).Select(x => new {curve = x.curve, semaphore_id = d.NavCurves[x.curve].SemaphoreId, small = x.small}).ToList()}).ToList(),
                    output_curves = n.OutputLines.Distinct().Count(c => c >= 0 && c < d.NavCurves.Count),
                }).Where(n => n.input_curves.Count > 0).ToList(),
                semaphore_curves = d.NavCurves.Select((c, i) => (c, i)).Where(x => x.c.SemaphoreId >= 0).Select(x =>
                {
                    var s = d.Semaphores.FirstOrDefault(s => s.SemaphoreId == (uint)x.c.SemaphoreId);
                    return new {curve = x.i, semaphore_id = x.c.SemaphoreId, type = s is null ? null : world.Resolve(s).ToString(), profile = s?.Profile.ToString(),
                        small_vehicles_only = x.c.AllowedVehicles == AllowedVehicles.SmallVehicles, next = x.c.NextLines.Distinct().ToList(), length_m = Math.Round(x.c.Length, 2)};
                }).ToList(),
                semaphores = d.Semaphores.Select(s => new {semaphore_id = s.SemaphoreId, descriptor_type = s.Type.ToString(), type = world.Resolve(s).ToString(), profile = s.Profile.ToString()}).ToList(),
            });
            if (found.Count >= 40 || perModel.GetValueOrDefault(model) >= 3) continue;
            perModel[model] = perModel.GetValueOrDefault(model) + 1;
            found.Add(new {uid = p.Uid.ToString("x16"), model, descriptor = world.DescriptorPath(p), nodes_ros = p.Nodes.Select(x => R(x.Position.X, -x.Position.Z, x.Position.Y)).ToList(),
                semaphores = hits.Select(x => new {semaphore_id = x.s.SemaphoreId, descriptor_type = x.s.Type.ToString(), type = x.resolved.ToString(), profile = x.s.Profile.ToString()}).ToList()});
        }
        Console.WriteLine(JsonSerializer.Serialize(new {types = wanted.Select(x => x.ToString()), prefabs = found,
            descriptors = descriptors.OrderBy(x => x.Key, StringComparer.Ordinal).Select(x => new {descriptor = x.Key, prefabs = x.Value.count, example = x.Value.example.ToString("x16"), detail = x.Value.detail}).ToList()},
            new JsonSerializerOptions {WriteIndented = true}));
        return 0;
    }
    // Semaphore curves reachable from curve start (itself included); small: only through a small-vehicle-only curve.
    static List<(int curve, bool small)> Reaches(PrefabDescriptor d, int start)
    {
        var best = new Dictionary<int, bool>();
        var stack = new Stack<(int curve, bool small)>();stack.Push((start, false));
        while (stack.Count > 0)
        {
            var (c, small) = stack.Pop();
            if (c < 0 || c >= d.NavCurves.Count) continue;
            small |= d.NavCurves[c].AllowedVehicles == AllowedVehicles.SmallVehicles;
            if (best.TryGetValue(c, out var seen) && (!seen || small)) continue;
            best[c] = small;
            foreach (var next in d.NavCurves[c].NextLines.Distinct()) stack.Push((next, small));
        }
        return best.Where(x => d.NavCurves[x.Key].SemaphoreId >= 0).OrderBy(x => x.Key).Select(x => (x.Key, x.Value)).ToList();
    }
    static double[] R(params double[] v) => v.Select(x => Math.Round(x, 3)).ToArray();
    // The descriptor fields not printed above (FSM, intervals, cycle ...), as text.
    static Dictionary<string, string?> Others(object s) => s.GetType().GetProperties(BindingFlags.Public | BindingFlags.Instance)
        .Where(p => p.GetIndexParameters().Length == 0 && p.Name is not ("SemaphoreId" or "Type" or "Profile" or "Position" or "Rotation"))
        .ToDictionary(p => p.Name, p => {var v = p.GetValue(s);return v is System.Collections.IEnumerable e and not string ? "[" + string.Join(", ", e.Cast<object>()) + "]" : v?.ToString();});
}
