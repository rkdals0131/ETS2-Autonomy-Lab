// Company parking and trailer spots from the installed map (read only), and which spot a given
// placement is: company_spots <places.json> [--game <ETS2 dir>] [--out <file>] [--margin <m>]
//
// places.json: a list of {"company": "company.volatile.<company>.<city>" (optional),
// "kind": text, "pos": [x, y, z], "quat_wxyz": [w, x, y, z]} in game world coordinates, as
// research/job_target/save_places.py writes from a decrypted save or job_probe.py from memory.
// For each place the map sectors around it are opened (TruckLib, as bridge/map_lane_provider
// does) and every Company item's spawn points are listed with their flags (CompanySpawnPoint:
// Load/Unload, difficulty 1 easy, 2 medium, 3 hard, trailer length, trailer type). The nearest
// spot is reported with its distance and the angle between the two rotations.
//
// The game copies a spot's node into the job (player_job target_placement* from Unload nodes,
// job_offer trailer_place from Load nodes; research/job_target/README.md), so a match is a
// distance of about 0 (the node stores 1/256 m) and an angle of about 0.
using System.Numerics;
using System.Text.Json;
using TruckLib.HashFs;
using TruckLib.ScsMap;

var options = new Dictionary<string, string>();
var files = new List<string>();
for (int i = 0; i < args.Length; ++i)
{
    if (args[i].StartsWith("--") && i + 1 < args.Length) options[args[i]] = args[++i];
    else files.Add(args[i]);
}
if (files.Count != 1)
{
    Console.Error.WriteLine("usage: company_spots <places.json> [--game <ETS2 dir>] [--out <file>] [--margin <m>]");
    return 2;
}
string game = options.GetValueOrDefault("--game") ?? Environment.GetEnvironmentVariable("ETS2_DIR") ?? @"D:\SteamLibrary\steamapps\common\Euro Truck Simulator 2";
float margin = float.Parse(options.GetValueOrDefault("--margin") ?? "300", System.Globalization.CultureInfo.InvariantCulture);
using var doc = JsonDocument.Parse(File.ReadAllText(files[0]));
var places = doc.RootElement.EnumerateArray().Select(e => (
    Company: e.TryGetProperty("company", out var c) ? c.GetString() : null,
    Kind: e.TryGetProperty("kind", out var k) ? k.GetString() : "",
    Pos: new Vector3(e.GetProperty("pos")[0].GetSingle(), e.GetProperty("pos")[1].GetSingle(), e.GetProperty("pos")[2].GetSingle()),
    Quat: e.TryGetProperty("quat_wxyz", out var q) ? new Quaternion(q[1].GetSingle(), q[2].GetSingle(), q[3].GetSingle(), q[0].GetSingle()) : Quaternion.Identity
)).ToList();

// Map sectors of the base map and installed map DLCs; DLC archives first (first match wins).
var readers = new List<IHashFsReader>();
foreach (var file in Directory.GetFiles(game, "dlc_*.scs").Order(StringComparer.Ordinal))
{
    try
    {
        var reader = HashFsReader.Open(file);
        if (reader.DirectoryExists("/map/europe")) readers.Add(reader); else reader.Dispose();
    }
    catch (Exception ex) {Console.Error.WriteLine($"{Path.GetFileName(file)}: {ex.Message}");}
}
readers.Add(HashFsReader.Open(Path.Combine(game, "base_map.scs")));
var fs = new AssetLoader(readers.ToArray());
var sectors = new HashSet<SectorCoordinate>();
foreach (var p in places)
    foreach (var dx in new[] {-margin, 0, margin}) foreach (var dz in new[] {-margin, 0, margin})
        sectors.Add(new((int)Math.Floor((p.Pos.X + dx) / Map.SectorSize), (int)Math.Floor((p.Pos.Z + dz) / Map.SectorSize)));
var watch = System.Diagnostics.Stopwatch.StartNew();
var map = Map.Open("/map/europe.mbd", fs, sectors.ToList());
Console.Error.WriteLine($"map: {sectors.Count} sectors in {watch.ElapsedMilliseconds} ms");

static float Angle(Quaternion a, Quaternion b)
{
    float dot = Math.Abs(Quaternion.Dot(Quaternion.Normalize(a), Quaternion.Normalize(b)));
    return 2 * MathF.Acos(Math.Min(1f, dot)) * 180 / MathF.PI;
}
static string Difficulty(CompanySpawnPoint s) => s.DepotType == CompanyDepotType.Load ? "load" : ((int)s.Difficulty) switch
{
    1 => "unload_easy", 2 => "unload_medium", 3 => "unload_hard", _ => $"unload_{(int)s.Difficulty}"
};

var companies = map.MapItems.Values.OfType<Company>().Where(c => c.Node is not null).ToList();
var results = new List<object>();
foreach (var p in places)
{
    // Companies whose item or spots lie within the margin of the place.
    var near = companies.Where(c => Vector3.Distance(c.Node.Position, p.Pos) < margin
        || c.SpawnPoints.Any(s => s.Node is not null && Vector3.Distance(s.Node.Position, p.Pos) < margin)).ToList();
    var spots = new List<Dictionary<string, object?>>();
    foreach (var c in near)
    {
        string name = $"company.volatile.{c.CompanyName}.{c.CityName}";
        for (int i = 0; i < c.SpawnPoints.Count; ++i)
        {
            var s = c.SpawnPoints[i];
            if (s.Node is null) continue;
            spots.Add(new()
            {
                ["company"] = name, ["company_uid"] = $"{c.Uid:x16}", ["index"] = i, ["node_uid"] = $"{s.Node.Uid:x16}",
                ["type"] = Difficulty(s), ["trailer_length_m"] = s.TrailerLength, ["trailer_type"] = s.TrailerType.ToString(),
                ["pos"] = new[] {s.Node.Position.X, s.Node.Position.Y, s.Node.Position.Z},
                ["quat_wxyz"] = new[] {s.Node.Rotation.W, s.Node.Rotation.X, s.Node.Rotation.Y, s.Node.Rotation.Z},
                ["distance_m"] = Vector3.Distance(s.Node.Position, p.Pos),
                ["angle_deg"] = Angle(s.Node.Rotation, p.Quat),
                ["same_company"] = p.Company is null ? null : p.Company == name,
            });
        }
    }
    var best = spots.OrderBy(s => (float)s["distance_m"]!).FirstOrDefault();
    results.Add(new {company = p.Company, kind = p.Kind, pos = new[] {p.Pos.X, p.Pos.Y, p.Pos.Z},
        companies_near = near.Select(c => $"company.volatile.{c.CompanyName}.{c.CityName}").Distinct().ToList(), nearest = best,
        spots = spots.OrderBy(s => (string)s["company"]!).ThenBy(s => (int)s["index"]!).ToList()});
    Console.WriteLine(best is null
        ? $"{p.Company} {p.Kind} ({p.Pos.X:F2}, {p.Pos.Y:F2}, {p.Pos.Z:F2}): no company spot within {margin} m"
        : $"{p.Company} {p.Kind} ({p.Pos.X:F2}, {p.Pos.Y:F2}, {p.Pos.Z:F2}): nearest {best["company"]} #{best["index"]} {best["type"]} " +
          $"length {best["trailer_length_m"]} distance {(float)best["distance_m"]!:F4} m angle {(float)best["angle_deg"]!:F2} deg");
}
if (options.TryGetValue("--out", out var output))
    File.WriteAllText(output, JsonSerializer.Serialize(results, new JsonSerializerOptions {WriteIndented = true}));
foreach (var r in readers) r.Dispose();
return 0;
