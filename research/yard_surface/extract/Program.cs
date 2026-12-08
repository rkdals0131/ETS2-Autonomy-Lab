// Ground surfaces of a yard, toll plaza or port from the installed game (read only; the game process is never opened).
//
//   surface_extract --game <dir> --out <dir> (--yard <C6 file>[,...] | --prefab-uid <hex> [--near x,y]) [--margin-m 25]
//
// For each area: the target prefab (a C6 yard's prefab_uid, or --prefab-uid) and every other prefab, road and
// terrain item within the target model's bounding box plus the margin. Written to <out>/<name>.surface_raw.json:
//  prefabs[]  the model (.pmd/.pmg) of the prefab's look and variant: every piece with its material (.mat path and
//             the textures it names) and its near-horizontal triangles placed in the world; the descriptor's nav
//             curves, map point polygons and spawn points placed the same way; the edge terrain of each node.
//  roads[]    road items: centreline, look, and the terrain material and size of each side.
//  terrains[] standalone terrain items: centreline and each side's material and size.
// Coordinates are the ROS world [SCS X, -SCS Z, SCS Y], metres.
using System.Globalization;
using System.Numerics;
using System.Text.Json;
using System.Text.RegularExpressions;
using TruckLib;
using TruckLib.HashFs;
using TruckLib.Models;
using TruckLib.Models.Ppd;
using TruckLib.ScsMap;
using TruckLib.Sii;
using Model = TruckLib.Models.Model;

var options = new Dictionary<string, string>();
for (int i = 0; i + 1 < args.Length; i += 2) options[args[i]] = args[i + 1];
if (!options.TryGetValue("--game", out var game) || !options.TryGetValue("--out", out var outDir) ||
    !(options.ContainsKey("--yard") || options.ContainsKey("--prefab-uid")))
{
    Console.Error.WriteLine("surface_extract --game <dir> --out <dir> (--yard <C6 file>[,...] | --prefab-uid <hex> [--near x,y]) [--margin-m 25]");
    return 2;
}
CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
float margin = float.Parse(options.GetValueOrDefault("--margin-m", "25"));
Directory.CreateDirectory(outDir);

var watch = System.Diagnostics.Stopwatch.StartNew();
var archives = new List<IHashFsReader>();
var maps = new List<IHashFsReader>();
foreach (var file in Directory.GetFiles(game, "dlc_*.scs").Order(StringComparer.Ordinal))
{
    IHashFsReader reader;
    try {reader = HashFsReader.Open(file);} catch (Exception ex) {Console.Error.WriteLine($"{Path.GetFileName(file)}: {ex.Message}");continue;}
    bool hasMap = reader.DirectoryExists("/map/europe"), def = reader.DirectoryExists("/def/world");
    if (!hasMap && !def && !reader.DirectoryExists("/prefab2") && !reader.DirectoryExists("/prefab") &&
        !reader.DirectoryExists("/material") && !reader.DirectoryExists("/model2") && !reader.DirectoryExists("/model")) {reader.Dispose();continue;}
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

var prefabDesc = new Dictionary<string, string>();
var prefabModel = new Dictionary<string, string>();
foreach (var file in fs.GetFiles("/def/world/").Where(f => Path.GetFileName(f).StartsWith("prefab") && f.EndsWith(".sii")).Order(StringComparer.Ordinal))
foreach (var unit in SiiFile.Open(file, fs).Units)
{
    if (unit.Attributes.TryGetValue("prefab_desc", out var d)) prefabDesc[unit.Name] = ((string)d.ToString()).Trim('"');
    if (unit.Attributes.TryGetValue("model_desc", out var m)) prefabModel[unit.Name] = ((string)m.ToString()).Trim('"');
}
var looks = new Dictionary<string, Dictionary<string, string>>();
foreach (var file in fs.GetFiles("/def/world/").Where(f => Path.GetFileName(f).StartsWith("road_look") && f.EndsWith(".sii")).Order(StringComparer.Ordinal))
foreach (var unit in SiiFile.Open(file, fs).Units)
    looks[unit.Name] = unit.Attributes.ToDictionary(a => a.Key, a => (object)a.Value is System.Collections.IEnumerable e && (object)a.Value is not string
        ? string.Join(";", e.Cast<object>()) : ((object)a.Value)?.ToString() ?? "");
// SCS .mat files are SII-like text; textures are named by "source" (effect format) or "texture" (legacy format),
// either absolute or relative to the .mat folder.
var matCache = new Dictionary<string, string[]>();
string[] Textures(string mat)
{
    if (matCache.TryGetValue(mat, out var cached)) return cached;
    string[] found = [];
    try
    {
        var text = fs.ReadAllText(mat);
        var dir = mat[..(mat.LastIndexOf('/') + 1)];
        found = Regex.Matches(text, "\"([^\"]+\\.(?:tobj|dds))\"").Select(m => m.Groups[1].Value)
            .Select(t => t.StartsWith('/') ? t : dir + t).Distinct().ToArray();
        // The shader ("effect" or legacy "material" unit name) tells decals, shadow-only and invisible faces apart.
        var effect = Regex.Match(text, "(?:effect|material)\\s*:\\s*\"([^\"]+)\"");
        if (effect.Success) found = [.. found, "effect:" + effect.Groups[1].Value];
    }
    catch (Exception ex) {found = [$"<unreadable: {ex.Message}>"];}
    return matCache[mat] = found;
}
// Terrain quad materials are tokens naming material_def units terrain_mat.<token> (path of the .mat, editor name).
var terrainMats = new Dictionary<string, object>();
foreach (var file in fs.GetFiles("/def/world/").Where(f => Path.GetFileName(f).StartsWith("terrain_material") && f.EndsWith(".sii")).Order(StringComparer.Ordinal))
foreach (var unit in SiiFile.Open(file, fs).Units)
{
    string path = unit.Attributes.TryGetValue("path", out var p) ? ((string)p.ToString()).Trim('"') : "";
    terrainMats[unit.Name.Replace("terrain_mat.", "")] = new
    {
        path, name = unit.Attributes.TryGetValue("name", out var n) ? ((string)n.ToString()).Trim('"') : "",
        textures = path.Length > 0 ? Textures(path) : [],
    };
}
Console.Error.WriteLine($"archives {archives.Count}, {prefabDesc.Count} prefab descriptors, {prefabModel.Count} prefab models, {looks.Count} road looks ({looks.Keys.FirstOrDefault()}), {terrainMats.Count} terrain materials, {watch.ElapsedMilliseconds} ms");

static float[] Ros(Vector3 v) => [MathF.Round(v.X, 3), MathF.Round(-v.Z, 3), MathF.Round(v.Y, 3)];
static string Hex(ulong uid) => uid.ToString("x16");

var areas = new List<(string Name, ulong Prefab, Vector3 Near)>();
if (options.TryGetValue("--yard", out var yardFiles))
    foreach (var f in yardFiles.Split(',', StringSplitOptions.RemoveEmptyEntries))
    {
        using var doc = JsonDocument.Parse(File.ReadAllText(f));
        var r = doc.RootElement;
        var cp = r.GetProperty("company_point");
        areas.Add((Path.GetFileNameWithoutExtension(f), ulong.Parse(r.GetProperty("prefab_uid").GetString()!, NumberStyles.HexNumber),
            new Vector3(cp[0].GetSingle(), 0, -cp[1].GetSingle())));
    }
if (options.TryGetValue("--prefab-uid", out var uidText))
{
    // Without --near the whole map is read to find the prefab (one to three minutes).
    var near = options.TryGetValue("--near", out var nearText) ? nearText.Split(',').Select(float.Parse).ToArray() : [float.NaN, float.NaN];
    areas.Add(($"prefab_{uidText}", ulong.Parse(uidText, NumberStyles.HexNumber), new Vector3(near[0], 0, -near[1])));
}

foreach (var area in areas)
{
    var sectors = new HashSet<SectorCoordinate>();
    foreach (var dx in new[] {-1, 0, 1}) foreach (var dz in new[] {-1, 0, 1})
        sectors.Add(new((int)Math.Floor(area.Near.X / Map.SectorSize) + dx, (int)Math.Floor(area.Near.Z / Map.SectorSize) + dz));
    var map = float.IsNaN(area.Near.X) ? Map.Open("/map/europe.mbd", mapFs) : Map.Open("/map/europe.mbd", mapFs, sectors.ToList());
    if (!map.MapItems.TryGetValue(area.Prefab, out var targetItem) || targetItem is not Prefab target)
    {
        Console.Error.WriteLine($"{area.Name}: prefab {Hex(area.Prefab)} not in sectors around the point");
        continue;
    }
    Console.Error.WriteLine($"{area.Name}: prefab {target.Model} at {target.Nodes[0].Position.X:F1},{-target.Nodes[0].Position.Z:F1}");
    var placed = new Dictionary<ulong, Placed?>();
    Placed? Place(Prefab p)
    {
        if (placed.TryGetValue(p.Uid, out var have)) return have;
        Placed? result = null;
        try {result = Placed.Make(p, prefabDesc, prefabModel, fs);}
        catch (Exception ex) {Console.Error.WriteLine($"prefab {Hex(p.Uid)} {p.Model}: {ex.Message}");}
        return placed[p.Uid] = result;
    }
    var main = Place(target);
    if (main is null) {Console.Error.WriteLine($"{area.Name}: target prefab has no model");continue;}
    var (lo, hi) = main.WorldBox();
    lo -= new Vector3(margin, 0, margin);hi += new Vector3(margin, 0, margin);
    bool InWindow(Vector3 v) => v.X >= lo.X && v.X <= hi.X && v.Z >= lo.Z && v.Z <= hi.Z;
    bool Near(Vector3 v, float extra) => v.X >= lo.X - extra && v.X <= hi.X + extra && v.Z >= lo.Z - extra && v.Z <= hi.Z + extra;

    var prefabs = new List<object>();
    foreach (var p in map.MapItems.Values.OfType<Prefab>().Where(p => p.Nodes.Any(n => Near(n.Position, 300))).OrderBy(p => p.Uid != target.Uid).ThenBy(p => p.Uid))
    {
        var pl = Place(p);
        if (pl is null) continue;
        var (plo, phi) = pl.WorldBox();
        if (phi.X < lo.X || plo.X > hi.X || phi.Z < lo.Z || plo.Z > hi.Z) continue;
        prefabs.Add(pl.Dump(p.Uid == target.Uid, InWindow, Textures));
    }
    var roads = new List<object>();
    foreach (var r in map.MapItems.Values.OfType<Road>())
    {
        var pts = Enumerable.Range(0, 41).Select(k => r.InterpolateCurve(k / 40f).Position).ToList();
        if (!pts.Any(InWindow)) continue;
        string look = r.RoadType.ToString();
        roads.Add(new
        {
            uid = Hex(r.Uid), look_token = look, look = looks.GetValueOrDefault("road." + look),
            points = pts.Select(Ros).ToList(),
            left = Sides.Of(r.Left.Terrain, r.Left.Variant.ToString(), r.Left.Look.ToString()),
            right = Sides.Of(r.Right.Terrain, r.Right.Variant.ToString(), r.Right.Look.ToString()),
        });
    }
    var terrains = new List<object>();
    foreach (var t in map.MapItems.Values.OfType<Terrain>())
    {
        var pts = Enumerable.Range(0, 41).Select(k => t.InterpolateCurve(k / 40f).Position).ToList();
        if (!pts.Any(v => Near(v, 60))) continue;
        terrains.Add(new {uid = Hex(t.Uid), points = pts.Select(Ros).ToList(), left = Sides.Of(t.Left.Terrain, "", ""), right = Sides.Of(t.Right.Terrain, "", "")});
    }
    var outFile = Path.Combine(outDir, area.Name + ".surface_raw.json");
    File.WriteAllText(outFile, JsonSerializer.Serialize(new
    {
        format = "ets2-yard-surface-raw", name = area.Name, target_prefab = Hex(target.Uid),
        window = new[] {lo.X, -hi.Z, hi.X, -lo.Z}, prefabs, roads, terrains, terrain_materials = terrainMats,
    }));
    Console.Error.WriteLine($"{area.Name}: {prefabs.Count} prefabs, {roads.Count} roads, {terrains.Count} terrains -> {outFile} ({watch.ElapsedMilliseconds} ms)");
}
return 0;

// Quads: rows x cols grid, index = row * cols + col; each quad names a main and a blend brush material (index into
// materials) and the blend opacity (0-15).
static class Sides
{
    public static object Of(EdgeTerrain? t, string variant, string look) => new
    {
        size = t?.Size ?? 0, profile = t?.Profile.ToString(), variant, look,
        materials = t?.QuadData?.BrushMaterials.Select(m => m.Name.ToString()).ToArray() ?? [],
        rows = t?.QuadData?.Rows ?? 0, cols = t?.QuadData?.Cols ?? 0,
        quads = t?.QuadData?.Quads.Select(q => new[] {(int)q.MainMaterial, (int)q.BlendMaterial, (int)q.Opacity}).ToArray() ?? [],
    };
}

sealed class Placed
{
    public required Prefab Item;
    public required PrefabDescriptor Desc;
    public required Model Model;
    public required string ModelPath;
    public required Quaternion Rotation;
    public required Vector3 Origin;
    public required int LookIndex;
    public required bool[] Visible;
    public required string VisibleRule;
    public Vector3 ToWorld(Vector3 local) => Vector3.Transform(local - Origin, Rotation) + Item.Nodes[0].Position;

    public static Placed? Make(Prefab p, Dictionary<string, string> descs, Dictionary<string, string> models, IFileSystem fs)
    {
        string unit = "prefab." + p.Model;
        if (!descs.TryGetValue(unit, out var descPath) || !models.TryGetValue(unit, out var modelPath)) return null;
        var d = PrefabDescriptor.Open(descPath, fs);
        if (d.Nodes.Count != p.Nodes.Count) return null;
        var model = Model.Open(modelPath, fs);
        // Descriptor space is model space; its origin node maps onto the item's first node.
        var origin = d.Nodes[p.Origin];
        var rotation = Quaternion.Normalize(p.Nodes[0].Rotation * Quaternion.Conjugate(MathEx.GetNodeRotation(origin.Direction)));
        int look = Math.Max(0, model.Looks.FindIndex(l => l.Name.ToString() == p.Look.ToString()));
        // Each variant holds a list of part attributes; with one "visible" attribute per part it says which parts
        // the variant draws. Any other layout: every part is drawn.
        var visible = Enumerable.Repeat(true, model.Parts.Count).ToArray();
        string rule = "all_parts";
        var variant = model.Variants.FirstOrDefault(v => v.Name.ToString() == p.Variant.ToString()) ?? model.Variants.FirstOrDefault();
        if (variant is not null && model.Parts.Count > 0 && variant.Attributes.Count % model.Parts.Count == 0 && variant.Attributes.Count > 0)
        {
            int per = variant.Attributes.Count / model.Parts.Count;
            int slot = Enumerable.Range(0, per).FirstOrDefault(k => variant.Attributes[k].Tag.ToString() == "visible", -1);
            if (slot >= 0)
            {
                for (int i = 0; i < model.Parts.Count; ++i) visible[i] = variant.Attributes[i * per + slot].Value != 0;
                rule = $"variant {variant.Name} visible";
            }
        }
        return new Placed {Item = p, Desc = d, Model = model, ModelPath = modelPath, Rotation = rotation, Origin = origin.Position, LookIndex = look, Visible = visible, VisibleRule = rule};
    }

    public (Vector3, Vector3) WorldBox()
    {
        var b = Model.BoundingBox;
        var corners = new[] {b.Start.X, b.End.X}.SelectMany(x => new[] {b.Start.Z, b.End.Z}.Select(z => ToWorld(new Vector3(x, 0, z)))).ToList();
        return (new Vector3(corners.Min(c => c.X), 0, corners.Min(c => c.Z)), new Vector3(corners.Max(c => c.X), 0, corners.Max(c => c.Z)));
    }

    static float[] Ros(Vector3 v) => [MathF.Round(v.X, 3), MathF.Round(-v.Z, 3), MathF.Round(v.Y, 3)];

    public object Dump(bool target, Func<Vector3, bool> inWindow, Func<string, string[]> textures)
    {
        var materials = Model.Looks[LookIndex].Materials;
        var pieces = new List<object>();
        for (int pi = 0; pi < Model.Parts.Count; ++pi)
        {
            var part = Model.Parts[pi];
            for (int k = 0; k < part.Pieces.Count; ++k)
            {
                var piece = part.Pieces[k];
                string mat = piece.Material < materials.Count ? materials[(int)piece.Material] : $"<material {piece.Material}>";
                var world = piece.Vertices.Select(v => ToWorld(v.Position)).ToArray();
                var tris = new List<float>();
                var colors = new List<int>();
                int vertical = 0, outside = 0;
                foreach (var t in piece.Triangles)
                {
                    Vector3 a = world[t.A], b = world[t.B], c = world[t.C];
                    var n = Vector3.Cross(b - a, c - a);
                    float len = n.Length();
                    if (len < 1e-6f) continue;
                    // Winding is not used: a ground face may be stored either way round.
                    if (MathF.Abs(n.Y) / len < 0.6f) {vertical++;continue;}
                    if (!inWindow((a + b + c) / 3)) {outside++;continue;}
                    foreach (var v in new[] {a, b, c}) tris.AddRange(Ros(v));
                    // Vertex colours carry the blend weights of two-texture ("weight") shaders.
                    foreach (var i in new[] {t.A, t.B, t.C})
                    {
                        var col = piece.Vertices[i].Color;
                        colors.AddRange([col.R, col.G, col.B, col.A]);
                    }
                }
                pieces.Add(new
                {
                    part = part.Name.ToString(), part_index = pi, piece = k, visible = Visible[pi], material = mat, textures = textures(mat),
                    triangles_total = piece.Triangles.Count, triangles_vertical = vertical, triangles_outside = outside, tris,
                    colors,
                });
            }
        }
        var curves = Desc.NavCurves.Select((n, i) =>
        {
            float length = Vector3.Distance(n.StartPosition, n.EndPosition);
            var m0 = Vector3.Transform(new Vector3(0, 0, -length), n.StartRotation);
            var m1 = Vector3.Transform(new Vector3(0, 0, -length), n.EndRotation);
            int steps = Math.Max(2, (int)Math.Ceiling(n.Length));
            return new {index = i, allowed = n.AllowedVehicles.ToString(), points = Enumerable.Range(0, steps + 1)
                .Select(s => Ros(ToWorld(HermiteSpline.Interpolate(n.StartPosition, n.EndPosition, m0, m1, (float)s / steps)))).ToList()};
        }).ToList();
        var mapPoints = Desc.MapPoints.Select((m, i) => new
        {
            index = i, position = Ros(ToWorld(m.Position)), neighbors = m.Neighbors.ToArray(), road_size = m.RoadSize.ToString(),
            color = (int)m.Color, road_over = m.RoadOver,
        }).ToList();
        int N = Item.Nodes.Count;
        var nodes = Enumerable.Range(0, N).Select(i =>
        {
            var ppd = Desc.Nodes[(i + Item.Origin) % N];
            var t = Item.PrefabNodes[i].Terrain;
            var points = ppd.TerrainPoints.Count == 0 ? [] : ppd.TerrainPoints.OrderBy(kv => kv.Key).First().Value.Select(tp => Ros(ToWorld(tp.Position))).ToList();
            return new
            {
                index = i, position = Ros(Item.Nodes[i].Position), direction = Ros(Vector3.Transform(ppd.Direction, Rotation)),
                terrain = Sides.Of(t, "", ""), terrain_points = points,
            };
        }).ToList();
        return new
        {
            uid = Item.Uid.ToString("x16"), target, unit = Item.Model.ToString(), variant = Item.Variant.ToString(), look = Item.Look.ToString(),
            model = ModelPath, look_used = Model.Looks[LookIndex].Name.ToString(), visible_rule = VisibleRule,
            pieces, nav_curves = curves, map_points = mapPoints, nodes,
            spawn_points = Desc.SpawnPoints.Select(s => new {type = s.Type.ToString(), position = Ros(ToWorld(s.Position))}).ToList(),
        };
    }
}
