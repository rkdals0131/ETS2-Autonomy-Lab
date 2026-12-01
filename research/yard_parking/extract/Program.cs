// P2-11a yard geometry from the installed game (read only; the game process is never opened).
//
//   yard_extract --game <dir> [--catalog companies.csv] [--yards uid,uid,...] [--out yards/]
//
// Opens the archives like bridge/map_lane_provider (DLC archives with map sectors, definitions or
// prefab models first, then def/base_map/base_share/base), reads the whole map once, and
//  --catalog  writes one row per company item (company, city, prefab uid and model, position, spot
//             counts by depot/difficulty, spot lengths, curve and map point counts of its descriptor);
//  --yards    writes <out>/<company>_<city>_<uid>.json for each listed prefab uid: the company's spots
//             (map item: node position and rotation, depot, difficulty, trailer length and type), the
//             descriptor's spawn points, map points (UI map lines and polygons), trigger points, nav
//             curves and control nodes placed in the world, and the road joined at each control node.
// Coordinates are the ROS world plane [SCS X, -SCS Z] (as the provider's lane files); yaw is the
// heading in that plane (atan2), from the SCS forward axis -Z of the rotation.
using System.Globalization;
using System.Numerics;
using System.Text;
using System.Text.Json;
using TruckLib;
using TruckLib.HashFs;
using TruckLib.Models.Ppd;
using TruckLib.ScsMap;
using TruckLib.Sii;

var options = new Dictionary<string, string>();
for (int i = 0; i + 1 < args.Length; i += 2) options[args[i]] = args[i + 1];
if (!options.TryGetValue("--game", out var game))
{
    Console.Error.WriteLine("yard_extract --game <dir> [--catalog companies.csv] [--yards uid,uid,...] [--out yards/]");
    return 2;
}
CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;

var watch = System.Diagnostics.Stopwatch.StartNew();
var archives = new List<IHashFsReader>();
var maps = new List<IHashFsReader>();
foreach (var file in Directory.GetFiles(game, "dlc_*.scs").Order(StringComparer.Ordinal))
{
    IHashFsReader reader;
    try {reader = HashFsReader.Open(file);} catch (Exception ex) {Console.Error.WriteLine($"{Path.GetFileName(file)}: {ex.Message}");continue;}
    bool hasMap = reader.DirectoryExists("/map/europe"), def = reader.DirectoryExists("/def/world");
    if (!hasMap && !def && !reader.DirectoryExists("/prefab2") && !reader.DirectoryExists("/prefab")) {reader.Dispose();continue;}
    archives.Add(reader);
    if (hasMap) maps.Add(reader);
}
foreach (var name in new[] {"def.scs", "base_map.scs", "base_share.scs", "base.scs"})
{
    var reader = HashFsReader.Open(Path.Combine(game, name));
    archives.Add(reader);
    if (name == "base_map.scs") maps.Add(reader);
}
var fs = new AssetLoader(archives.ToArray());
var mapFs = new AssetLoader(maps.ToArray());

// Prefab unit -> descriptor path (the provider caches the same table beside its build).
var prefabPaths = new Dictionary<string, string>();
foreach (var file in fs.GetFiles("/def/world/").Where(f => Path.GetFileName(f).StartsWith("prefab") && f.EndsWith(".sii")).Order(StringComparer.Ordinal))
foreach (var unit in SiiFile.Open(file, fs).Units)
    if (unit.Attributes.TryGetValue("prefab_desc", out var desc)) prefabPaths[unit.Name] = ((string)desc.ToString()).Trim('"');
Console.Error.WriteLine($"archives {archives.Count} ({maps.Count} with map sectors), {prefabPaths.Count} prefab definitions, {watch.ElapsedMilliseconds} ms");

var descriptors = new Dictionary<string, PrefabDescriptor?>();
PrefabDescriptor? Descriptor(Prefab prefab, out string? path)
{
    path = prefabPaths.GetValueOrDefault("prefab." + prefab.Model);
    if (path is null) return null;
    if (descriptors.TryGetValue(path, out var d)) return d;
    try {d = PrefabDescriptor.Open(path, fs);} catch (Exception ex) {Console.Error.WriteLine($"{path}: {ex.Message}");d = null;}
    return descriptors[path] = d;
}

var map = Map.Open("/map/europe.mbd", mapFs);
var companies = map.MapItems.Values.OfType<Company>().Where(c => c.Prefab is Prefab && c.Node is not null).ToList();
Console.Error.WriteLine($"map: {map.MapItems.Count} items, {companies.Count} company items, {watch.ElapsedMilliseconds} ms");

static float[] Flat(Vector3 v) => [MathF.Round(v.X, 3), MathF.Round(-v.Z, 3)];
static double Yaw(Quaternion q) {var f = Vector3.Transform(-Vector3.UnitZ, q);return Math.Round(Math.Atan2(-f.Z, f.X), 5);}
static double YawOf(Vector3 f) => Math.Round(Math.Atan2(-f.Z, f.X), 5);
static string Hex(ulong uid) => uid.ToString("x16");

if (options.TryGetValue("--catalog", out var catalogFile))
{
    var sb = new StringBuilder("prefab_uid,company,city,model,descriptor,x,y,nodes,road_nodes,curves,curves_player_only,map_points,polygon_points,triggers,load,unload_easy,unload_medium,unload_hard,unload_none,length_min,length_max,length_unlimited,ppd_trailer,ppd_long_trailer,ppd_unload_easy,ppd_unload_medium,ppd_unload_hard,ppd_custom\n");
    foreach (var c in companies.OrderBy(c => c.CompanyName.ToString()).ThenBy(c => c.CityName.ToString()))
    {
        var prefab = (Prefab)c.Prefab;
        var d = Descriptor(prefab, out var path);
        int roadNodes = prefab.Nodes.Count(n => (n.ForwardItem is not null && n.ForwardItem != prefab) || (n.BackwardItem is not null && n.BackwardItem != prefab));
        var spots = c.SpawnPoints.ToList();
        var lengths = spots.Where(s => s.DepotType == CompanyDepotType.Unload && s.TrailerLength > 0).Select(s => (int)s.TrailerLength).ToList();
        int Ppd(SpawnPointType t) => d?.SpawnPoints.Count(s => s.Type == t) ?? -1;
        int Spots(CompanyDepotType depot, CompanyUnloadDifficulty? difficulty) => spots.Count(s => s.DepotType == depot && (difficulty is null || s.Difficulty == difficulty));
        sb.Append(string.Join(',', Hex(prefab.Uid), c.CompanyName, c.CityName, prefab.Model, path ?? "",
            Math.Round(c.Node.Position.X, 1), Math.Round(-c.Node.Position.Z, 1), prefab.Nodes.Count, roadNodes,
            d?.NavCurves.Count ?? -1, d?.NavCurves.Count(n => n.AllowedVehicles == AllowedVehicles.PlayerOnly) ?? -1,
            d?.MapPoints.Count ?? -1, d?.MapPoints.Count(m => m.RoadSize == RoadSize.Polygon) ?? -1, d?.TriggerPoints.Count ?? -1,
            Spots(CompanyDepotType.Load, null), Spots(CompanyDepotType.Unload, CompanyUnloadDifficulty.Easy), Spots(CompanyDepotType.Unload, CompanyUnloadDifficulty.Medium),
            Spots(CompanyDepotType.Unload, CompanyUnloadDifficulty.Hard), Spots(CompanyDepotType.Unload, CompanyUnloadDifficulty.None),
            lengths.Count > 0 ? lengths.Min() : 0, lengths.Count > 0 ? lengths.Max() : 0,
            spots.Count(s => s.DepotType == CompanyDepotType.Unload && s.TrailerLength == 0),
            Ppd(SpawnPointType.Trailer), Ppd(SpawnPointType.LongTrailer), Ppd(SpawnPointType.UnloadEasy), Ppd(SpawnPointType.UnloadMedium), Ppd(SpawnPointType.UnloadHard), Ppd(SpawnPointType.Custom))).Append('\n');
    }
    File.WriteAllText(catalogFile, sb.ToString());
    Console.Error.WriteLine($"catalog: {companies.Count} rows -> {catalogFile}");
}

if (options.TryGetValue("--yards", out var yardList))
{
    var outDir = options.GetValueOrDefault("--out", "yards");
    Directory.CreateDirectory(outDir);
    var wanted = yardList.Split(',', StringSplitOptions.RemoveEmptyEntries).Select(s => ulong.Parse(s, NumberStyles.HexNumber)).ToHashSet();
    foreach (var c in companies.Where(c => wanted.Contains(c.Prefab.Uid)))
    {
        var prefab = (Prefab)c.Prefab;
        var d = Descriptor(prefab, out var path);
        if (d is null || d.Nodes.Count != prefab.Nodes.Count) {Console.Error.WriteLine($"{Hex(prefab.Uid)}: no usable descriptor ({path})");continue;}
        // Descriptor space -> world, as the provider's PrefabView: the origin node maps onto prefab.Nodes[0].
        var origin = d.Nodes[prefab.Origin];
        var rotation = Quaternion.Normalize(prefab.Nodes[0].Rotation * Quaternion.Conjugate(MathEx.GetNodeRotation(origin.Direction)));
        Vector3 ToWorld(Vector3 local) => Vector3.Transform(local - origin.Position, rotation) + prefab.Nodes[0].Position;
        int N = prefab.Nodes.Count;

        var nodes = new List<object>();
        for (int i = 0; i < N; ++i)
        {
            var node = prefab.Nodes[i];
            var other = node.ForwardItem is not null && node.ForwardItem != prefab ? node.ForwardItem : node.BackwardItem is not null && node.BackwardItem != prefab ? node.BackwardItem : null;
            var ppdNode = d.Nodes[(i + prefab.Origin) % N];
            List<float[]>? road = null;
            string? roadType = null;
            if (other is Road r)
            {
                // The road's centreline from this node outward, every 2 m up to 60 m (whole road if shorter).
                bool fromStart = r.Node.Uid == node.Uid;
                road = new();
                float length = r.Length > 0 ? r.Length : Vector3.Distance(r.Node.Position, r.ForwardNode.Position);
                int steps = Math.Max(2, (int)Math.Ceiling(Math.Min(60, length) / 2));
                for (int k = 0; k <= steps; ++k)
                {
                    float t = Math.Min(60, length) / length * k / steps;
                    road.Add(Flat(r.InterpolateCurve(fromStart ? t : 1 - t).Position));
                }
                roadType = r.RoadType.ToString();
            }
            nodes.Add(new
            {
                index = i, ppd_index = (i + prefab.Origin) % N, uid = Hex(node.Uid), position = Flat(node.Position), height = node.Position.Y,
                yaw = Yaw(node.Rotation), ppd_direction_yaw = YawOf(Vector3.Transform(ppdNode.Direction, rotation)),
                joins = other is null ? null : other.GetType().Name, joins_uid = other is null ? null : Hex(((IMapObject)other).Uid),
                road_type = roadType, road
            });
        }
        var spots = c.SpawnPoints.Select((s, i) => new
        {
            index = i, depot = s.DepotType.ToString(), difficulty = s.Difficulty.ToString(), trailer_length_m = (int)s.TrailerLength, trailer_type = s.TrailerType.ToString(),
            position = Flat(s.Node.Position), height = s.Node.Position.Y, yaw = Yaw(s.Node.Rotation), uid = Hex(s.Node.Uid)
        }).ToList();
        var ppdSpawns = d.SpawnPoints.Select((s, i) => new
        {
            index = i, type = s.Type.ToString(), position = Flat(ToWorld(s.Position)),
            yaw = YawOf(Vector3.Transform(Vector3.Transform(-Vector3.UnitZ, s.Rotation), rotation)), flags = s.Flags.Bits
        }).ToList();
        var mapPoints = d.MapPoints.Select((m, i) => new
        {
            index = i, position = Flat(ToWorld(m.Position)), neighbors = m.Neighbors.ToArray(), road_size = m.RoadSize.ToString(), road_offset = m.RoadOffset.ToString(),
            color = m.Color.ToString(), ext = m.ExtValue, prefab_exit = m.PrefabExit, road_over = m.RoadOver, outline = m.Outline, arrow = m.Arrow, road_offset_lane = m.RoadOffsetLane
        }).ToList();
        var triggers = d.TriggerPoints.Select((t, i) => new
        {
            index = i, id = t.TriggerId, action = t.Action.ToString(), position = Flat(ToWorld(t.Position)), range = t.Range, neighbors = t.Neighbors,
            manual = t.ManualActivation, sphere = t.SphereTrigger
        }).ToList();
        var curves = d.NavCurves.Select((n, i) =>
        {
            float length = Vector3.Distance(n.StartPosition, n.EndPosition);
            var m0 = Vector3.Transform(new Vector3(0, 0, -length), n.StartRotation);
            var m1 = Vector3.Transform(new Vector3(0, 0, -length), n.EndRotation);
            int steps = Math.Max(2, (int)Math.Ceiling(n.Length));
            var pts = Enumerable.Range(0, steps + 1).Select(k => Flat(ToWorld(HermiteSpline.Interpolate(n.StartPosition, n.EndPosition, m0, m1, (float)k / steps)))).ToList();
            return new {index = i, allowed = n.AllowedVehicles.ToString(), next = n.NextLines.ToArray(), prev = n.PreviousLines.ToArray(), points = pts};
        }).ToList();
        var yard = new
        {
            company = c.CompanyName.ToString(), city = c.CityName.ToString(), prefab_uid = Hex(prefab.Uid), model = prefab.Model.ToString(), descriptor = path,
            company_point = Flat(c.Node.Position), height = c.Node.Position.Y, nodes, spots, ppd_spawn_points = ppdSpawns, map_points = mapPoints, triggers, curves,
            context = Context(prefab, c.Node.Position, float.Parse(options.GetValueOrDefault("--context", "160")))
        };
        var file = Path.Combine(outDir, $"{c.CompanyName}_{c.CityName}_{Hex(prefab.Uid)}.json");
        File.WriteAllText(file, JsonSerializer.Serialize(yard, new JsonSerializerOptions {WriteIndented = false}));
        Console.Error.WriteLine($"{file}: {spots.Count} spots, {mapPoints.Count} map points, {curves.Count} curves, {N} nodes");
    }
}
foreach (var a in archives) a.Dispose();
Console.Error.WriteLine($"done in {watch.ElapsedMilliseconds} ms");
return 0;

// Roads and other prefabs' nav curves within radius of the company point: where the yard is entered
// (many company prefabs join no road at their control nodes; the street runs beside the yard outline).
object Context(Prefab self, Vector3 centre, float radius)
{
    var roads = new List<object>();
    var curves = new List<object>();
    bool Near(Vector3 p) => Vector2.Distance(new(p.X, p.Z), new(centre.X, centre.Z)) <= radius;
    foreach (var item in map.MapItems.Values)
    {
        if (item is Road r && r.Node is not null && r.ForwardNode is not null)
        {
            if (Vector2.Distance(new(r.Node.Position.X, r.Node.Position.Z), new(centre.X, centre.Z)) > radius + 1000) continue;
            float length = r.Length > 0 ? r.Length : Vector3.Distance(r.Node.Position, r.ForwardNode.Position);
            int steps = Math.Max(2, (int)Math.Ceiling(length / 2));
            var pts = Enumerable.Range(0, steps + 1).Select(k => r.InterpolateCurve((float)k / steps).Position).ToList();
            if (!pts.Any(Near)) continue;
            roads.Add(new {uid = Hex(r.Uid), road_type = r.RoadType.ToString(), city = r.IsCityRoad, ai = r.AiVehicles, points = pts.Select(Flat).ToList(),
                           start_joins = r.Node.BackwardItem?.GetType().Name, end_joins = r.ForwardNode.ForwardItem?.GetType().Name});
        }
        else if (item is Prefab p && p != self && p.Nodes.Count > 0)
        {
            if (Vector2.Distance(new(p.Nodes[0].Position.X, p.Nodes[0].Position.Z), new(centre.X, centre.Z)) > radius + 400) continue;
            var d = Descriptor(p, out var path);
            if (d is null || d.Nodes.Count != p.Nodes.Count) continue;
            var origin = d.Nodes[p.Origin];
            var rotation = Quaternion.Normalize(p.Nodes[0].Rotation * Quaternion.Conjugate(MathEx.GetNodeRotation(origin.Direction)));
            Vector3 ToWorld(Vector3 local) => Vector3.Transform(local - origin.Position, rotation) + p.Nodes[0].Position;
            for (int i = 0; i < d.NavCurves.Count; ++i)
            {
                var n = d.NavCurves[i];
                float length = Vector3.Distance(n.StartPosition, n.EndPosition);
                var m0 = Vector3.Transform(new Vector3(0, 0, -length), n.StartRotation);
                var m1 = Vector3.Transform(new Vector3(0, 0, -length), n.EndRotation);
                int steps = Math.Max(2, (int)Math.Ceiling(n.Length / 2));
                var pts = Enumerable.Range(0, steps + 1).Select(k => ToWorld(HermiteSpline.Interpolate(n.StartPosition, n.EndPosition, m0, m1, (float)k / steps))).ToList();
                if (!pts.Any(Near)) continue;
                curves.Add(new {prefab = Hex(p.Uid), descriptor = path, curve = i, allowed = n.AllowedVehicles.ToString(), points = pts.Select(Flat).ToList()});
            }
        }
    }
    return new {radius_m = radius, roads, curves};
}
