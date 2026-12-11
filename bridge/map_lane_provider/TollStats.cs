using System.Numerics;
using System.Reflection;
using System.Text.Json;
using TruckLib.Models.Ppd;
using TruckLib.ScsMap;

// --toll-stats: every toll plaza of the map (a prefab with a navigation curve whose semaphore's
// profile lists barrier_manual or barrier_automatic, or whose descriptor type is one of them), one
// JSON line per plaza and entry node to --out (stdout without it): the booths its entry curves reach
// (the first curve carrying a barrier semaphore on each path to any exit), with the semaphore id,
// profile, the type the profile slot rule gives (World.Resolve) and the profile's type list, whether a
// path without small-vehicle-only curves and truck-barring rules reaches it (trucks), the curve rules,
// the entry lanes reaching it (rank from the left), and whether the walker takes it as usable (LaneWalker.Usable).
// free_truck_paths counts truck paths to another node that pass no barrier. The descriptor's trigger
// points follow once per descriptor (action, position) for comparison.
static class TollStats
{
    public static bool Handles(Dictionary<string, string> options) => options.ContainsKey("--toll-stats");

    public static int Run(Dictionary<string, string> options, string game)
    {
        using var world = new World(game);
        world.RequireAll();
        using var output = options.TryGetValue("--out", out var path) ? new StreamWriter(path) : new StreamWriter(Console.OpenStandardOutput());
        var seen = new HashSet<string>();
        int plazas = 0, approaches = 0;
        foreach (var p in world.Map.MapItems.Values.OfType<Prefab>().OrderBy(p => p.Uid))
        {
            var view = PrefabView.Of(world, p);
            if (view is null) continue;
            var d = view.D;
            bool Toll(int c) => d.NavCurves[c].SemaphoreId >= 0 && d.Semaphores.Where(s => s.SemaphoreId == (uint)d.NavCurves[c].SemaphoreId).Any(s => TollProfile(world, s));
            if (!Enumerable.Range(0, d.NavCurves.Count).Any(Toll)) continue;
            ++plazas;
            string descriptor = world.DescriptorPath(p) ?? p.Model.ToString();
            for (int k = 0; k < view.N; ++k)
            {
                var booths = LaneWalker.PlazaBooths(world, view, k, -1);
                if (booths.Count == 0) continue;
                ++approaches;
                var node = p.Nodes[view.MapIndex(k)];
                // Truck paths (no small-vehicle-only curve, no truck-barring rule) to another node that pass no barrier.
                var exitOf = new Dictionary<int, int>();
                for (int x = 0; x < view.N; ++x) foreach (var c in d.Nodes[x].OutputLines.Where(view.Valid)) exitOf.TryAdd(c, x);
                var free = LaneGraph.Paths(view, d.Nodes[k].InputLines.Where(view.Valid).Distinct(), k, exitOf)
                    .Count(q => q.exit != k && q.curves.All(c => !LaneWalker.TruckBarred(d.NavCurves[c].TrafficRule.ToString()) && !(world.CurveSemaphore(d, d.NavCurves[c].SemaphoreId) is {} s && World.IsBarrier(world.Resolve(s)))));
                output.WriteLine(JsonSerializer.Serialize(new
                {
                    uid = p.Uid.ToString("x"), model = p.Model.ToString(), descriptor, node = k,
                    at = new[] {Math.Round(node.Position.X, 1), Math.Round(-node.Position.Z, 1)},
                    booths = booths.Select(b => new
                    {
                        semaphore = b.Semaphore.SemaphoreId, profile = b.Semaphore.Profile.ToString(), descriptor_type = b.Semaphore.Type.ToString(),
                        type = world.Resolve(b.Semaphore).ToString(), slot = world.ProfileSlotName(b.Semaphore.Profile.ToString(), b.Semaphore.SemaphoreId),
                        profile_types = world.ProfileSlots(b.Semaphore.Profile.ToString()), trucks = b.Trucks, usable = LaneWalker.Usable(world, b), rules = b.Rules.Order().ToArray(), lanes = b.Lanes.Order().ToArray(), curve = b.Curve,
                        at = new[] {Math.Round(b.At.X, 1), Math.Round(b.At.Y, 1)},
                    }),
                    free_truck_paths = free,
                    // The truck entry curves: start (ROS world) and heading (deg from +x, counter-clockwise).
                    entries = d.Nodes[k].InputLines.Where(view.Valid).Distinct().Select(c => {var at = Lane.Flat(view.Point(c, 0));var h = view.Direction(c, 0);
                        return new {curve = c, x = Math.Round(at.X, 2), y = Math.Round(at.Y, 2), heading_deg = Math.Round(Math.Atan2(h.Y, h.X) * 180 / Math.PI, 2)};}),
                    triggers = seen.Add(descriptor) ? Triggers(view) : null,
                }));
            }
        }
        output.Flush();
        Console.Error.WriteLine($"toll plazas: {plazas} prefabs, {approaches} approaches");
        return 0;
    }
    static bool TollProfile(World world, TruckLib.Models.Ppd.Semaphore s) =>
        s.Type is SemaphoreType.BarrierManualTimed or SemaphoreType.BarrierAutomatic
        || s.Type is SemaphoreType.UseProfile && world.ProfileSlots(s.Profile.ToString()).Any(t => t is "barrier_manual" or "barrier_automatic");
    // Trigger points of the descriptor: every public property but the position, which is given in ROS world.
    static List<Dictionary<string, string?>> Triggers(PrefabView view) => TriggerList(view.D).Select(t =>
    {
        var props = t.GetType().GetProperties(BindingFlags.Public | BindingFlags.Instance).Where(x => x.GetIndexParameters().Length == 0).ToList();
        var row = props.Where(x => x.Name != "Position").ToDictionary(x => x.Name, x => {var v = x.GetValue(t);return v is System.Collections.IEnumerable e and not string ? "[" + string.Join(", ", e.Cast<object>()) + "]" : v?.ToString();});
        if (props.FirstOrDefault(x => x.Name == "Position")?.GetValue(t) is Vector3 local) {var g = view.ToWorld(local);row["ros"] = $"{g.X:F1},{-g.Z:F1}";}
        return row;
    }).ToList();
    static IEnumerable<object> TriggerList(PrefabDescriptor d) =>
        d.GetType().GetProperty("TriggerPoints")?.GetValue(d) is System.Collections.IEnumerable e ? e.Cast<object>() : [];
}
