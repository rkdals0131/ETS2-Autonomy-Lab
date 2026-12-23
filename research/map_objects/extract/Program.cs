// Static map objects near a driven path, from the installed game (read only; the game process is never opened).
//
//   map_objects_extract --game <dir> --path <path.json> --out <raw.json> [--margin-m 25]
//   map_objects_extract --game <dir> --path <path.json> --mesh <x.objects.bin> [--margin-m 60]
//
// --mesh writes the placed triangles instead (StaticMesh.cs): what a LiDAR on the path sees and a truck hits.
//
// path.json: {"points": [[x, y, z], ...]} in the ROS world (x = SCS X, y = -SCS Z, z = SCS Y). Every item with a
// part within the margin of a point is written to raw.json, coordinates in the same frame, metres:
//  prefabs[]   the prefab model (.pmd/.pmg) of the item's look and variant: each piece's part, material, textures and
//              triangles (all of them, vertical ones too) whose centre is within the margin.
//  models[]    model items (/def/world/model*.sii model_def) and sign items (sign*.sii sign_model): the placed
//              triangles of their model, the collision flag, the .pmc collision file the definition names.
//  lines[]     curve items (curve_model) and building items (building_scheme): the item's spline, the name and the
//              bounding box of the model they repeat.
//  roads[]     road items: centreline, look sizes, and each side's railings, sidewalk, edges and side models.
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
using MapModel = TruckLib.ScsMap.Model;
using Sign = TruckLib.ScsMap.Sign;

var options = new Dictionary<string, string>();
for (int i = 0; i + 1 < args.Length; i += 2) options[args[i]] = args[i + 1];
options.TryGetValue("--mesh", out var meshFile);
if (!options.TryGetValue("--game", out var game) || !options.TryGetValue("--path", out var pathFile) || (!options.TryGetValue("--out", out var outFile) && meshFile is null))
{
    Console.Error.WriteLine("map_objects_extract --game <dir> --path <path.json> --out <raw.json> [--margin-m 25]");
    return 2;
}
CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
float margin = float.Parse(options.GetValueOrDefault("--margin-m", meshFile is null ? "25" : "60"));
var watch = System.Diagnostics.Stopwatch.StartNew();

var archives = new List<IHashFsReader>();
var maps = new List<IHashFsReader>();
foreach (var file in Directory.GetFiles(game, "dlc_*.scs").Order(StringComparer.Ordinal))
{
    IHashFsReader reader;
    try {reader = HashFsReader.Open(file);} catch (Exception ex) {Console.Error.WriteLine($"{Path.GetFileName(file)}: {ex.Message}");continue;}
    bool hasMap = reader.DirectoryExists("/map/europe");
    if (!hasMap && !new[] {"/def/world", "/prefab2", "/prefab", "/material", "/model2", "/model", "/asset"}.Any(reader.DirectoryExists)) {reader.Dispose();continue;}
    archives.Add(reader);
    if (hasMap) maps.Add(reader);
}
foreach (var name in new[] {"def.scs", "base_map.scs", "base_share.scs", "base.scs", "base_vehicle.scs"})
{
    var reader = HashFsReader.Open(Path.Combine(game, name));
    archives.Add(reader);
    if (name == "base_map.scs") maps.Add(reader);
}
var fs = new AssetLoader(archives.ToArray());
var mapFs = new AssetLoader(maps.ToArray());

// Definition units: unit name -> attribute text (lists joined by ';').
var defs = new Dictionary<string, Dictionary<string, string>>();
static string Text(object? v) => v is string s ? s : v is System.Collections.IEnumerable e ? string.Join(";", e.Cast<object>().Select(o => Text(o))) : v?.ToString() ?? "";
foreach (var file in fs.GetFiles("/def/world/").Where(f => Regex.IsMatch(Path.GetFileName(f), @"^(prefab|model|sign|curve_model|building_scheme|building_model|vegetation_model|railing|hinge|road_\w+)\b") && f.EndsWith(".sii")).Order(StringComparer.Ordinal))
{
    try
    {
        foreach (var unit in SiiFile.Open(file, fs).Units)
            defs[unit.Name] = unit.Attributes.ToDictionary(a => a.Key, a => Text((object)a.Value).Trim('"'));
    }
    catch (Exception ex) {Console.Error.WriteLine($"{file}: {ex.Message}");}
}
string Def(string unit, string key) => defs.TryGetValue(unit, out var d) && d.TryGetValue(key, out var v) ? v : "";
var bySuffix = defs.Keys.GroupBy(k => k[(k.IndexOf('.') + 1)..]).ToDictionary(g => g.Key, g => g.First());
Dictionary<string, string>? DefOf(string token) => token.Length > 0 && bySuffix.TryGetValue(token, out var unit) ? defs[unit].Append(new("unit", unit)).ToDictionary() : null;
string Linked(string text) => Regex.Match(text, @"Value = ([\w.]+)") is {Success: true} m ? m.Groups[1].Value : text;
Console.Error.WriteLine($"archives {archives.Count}, {defs.Count} definition units, {watch.ElapsedMilliseconds} ms");

// SCS .mat files are SII-like text naming their textures and shader ("effect", or "material" in the legacy format).
var matCache = new Dictionary<string, string[]>();
string[] Textures(string mat)
{
    if (matCache.TryGetValue(mat, out var cached)) return cached;
    string[] found = [];
    try
    {
        var text = fs.ReadAllText(mat);
        var dir = mat[..(mat.LastIndexOf('/') + 1)];
        found = Regex.Matches(text, "\"([^\"]+\\.(?:tobj|dds))\"").Select(m => m.Groups[1].Value).Select(t => t.StartsWith('/') ? t : dir + t).Distinct().ToArray();
        var effect = Regex.Match(text, "(?:effect|material)\\s*:\\s*\"([^\"]+)\"");
        if (effect.Success) found = [.. found, "effect:" + effect.Groups[1].Value];
    }
    catch (Exception ex) {found = [$"<unreadable: {ex.Message}>"];}
    return matCache[mat] = found;
}
var modelCache = new Dictionary<string, Model?>();
Model? Load(string pmd)
{
    if (pmd.Length == 0) return null;
    if (modelCache.TryGetValue(pmd, out var m)) return m;
    try {m = Model.Open(pmd, fs);}
    catch (Exception ex) {Console.Error.WriteLine($"{pmd}: {ex.Message}");m = null;}
    return modelCache[pmd] = m;
}

static float[] Ros(Vector3 v) => [MathF.Round(v.X, 3), MathF.Round(-v.Z, 3), MathF.Round(v.Y, 3)];
static string Hex(ulong uid) => uid.ToString("x16");

using var pathDoc = JsonDocument.Parse(File.ReadAllText(pathFile));
var path = pathDoc.RootElement.GetProperty("points").EnumerateArray().Select(p => new Vector3(p[0].GetSingle(), p.GetArrayLength() > 2 ? p[2].GetSingle() : 0, -p[1].GetSingle())).ToList();
const float Cell = 32;
var cells = new HashSet<(int, int)>();
foreach (var p in path) cells.Add(((int)MathF.Floor(p.X / Cell), (int)MathF.Floor(p.Z / Cell)));
// Whether an SCS point is within margin + extra of the path (by 32 m cells, then exactly).
bool Near(Vector3 v, float extra = 0)
{
    float r = margin + extra;
    int reach = (int)MathF.Ceiling(r / Cell);
    int cx = (int)MathF.Floor(v.X / Cell), cz = (int)MathF.Floor(v.Z / Cell);
    bool any = false;
    for (int dx = -reach; dx <= reach && !any; ++dx) for (int dz = -reach; dz <= reach && !any; ++dz) any = cells.Contains((cx + dx, cz + dz));
    if (!any) return false;
    float r2 = r * r;
    foreach (var p in path)
        if ((p.X - v.X) * (p.X - v.X) + (p.Z - v.Z) * (p.Z - v.Z) <= r2) return true;
    return false;
}
var sectors = new HashSet<SectorCoordinate>();
foreach (var p in path)
    foreach (var dx in new[] {-1, 0, 1}) foreach (var dz in new[] {-1, 0, 1})
        sectors.Add(new((int)Math.Floor((p.X + dx * 300) / Map.SectorSize), (int)Math.Floor((p.Z + dz * 300) / Map.SectorSize)));
var map = Map.Open("/map/europe.mbd", mapFs, sectors.ToList());
Console.Error.WriteLine($"{path.Count} path points, {sectors.Count} sectors, {map.MapItems.Count} items, {watch.ElapsedMilliseconds} ms");

// Parts a variant draws: with one "visible" attribute per part it says which; any other layout draws every part.
static bool[] VisibleParts(Model model, string variantName)
{
    var visible = Enumerable.Repeat(true, model.Parts.Count).ToArray();
    var variant = model.Variants.FirstOrDefault(v => v.Name.ToString() == variantName) ?? model.Variants.FirstOrDefault();
    if (variant is null || model.Parts.Count == 0 || variant.Attributes.Count == 0 || variant.Attributes.Count % model.Parts.Count != 0) return visible;
    int per = variant.Attributes.Count / model.Parts.Count;
    int slot = Enumerable.Range(0, per).FirstOrDefault(k => variant.Attributes[k].Tag.ToString() == "visible", -1);
    if (slot >= 0) for (int i = 0; i < model.Parts.Count; ++i) visible[i] = variant.Attributes[i * per + slot].Value != 0;
    return visible;
}
List<object> Pieces(Model model, string look, string variant, Func<Vector3, Vector3> toWorld, bool clip)
{
    int li = Math.Max(0, model.Looks.FindIndex(l => l.Name.ToString() == look));
    var materials = model.Looks.Count > 0 ? model.Looks[li].Materials : [];
    var visible = VisibleParts(model, variant);
    var pieces = new List<object>();
    for (int pi = 0; pi < model.Parts.Count; ++pi)
    {
        var part = model.Parts[pi];
        for (int k = 0; k < part.Pieces.Count; ++k)
        {
            var piece = part.Pieces[k];
            string mat = piece.Material < materials.Count ? materials[(int)piece.Material] : $"<material {piece.Material}>";
            var world = piece.Vertices.Select(v => toWorld(v.Position)).ToArray();
            var tris = new List<float>();
            foreach (var t in piece.Triangles)
            {
                Vector3 a = world[t.A], b = world[t.B], c = world[t.C];
                if (clip && !Near((a + b + c) / 3)) continue;
                foreach (var v in new[] {a, b, c}) tris.AddRange(Ros(v));
            }
            if (tris.Count == 0) continue;
            pieces.Add(new {part = part.Name.ToString(), visible = visible[pi], material = mat, textures = Textures(mat), tris});
        }
    }
    return pieces;
}

if (meshFile is not null)
{
    StaticMesh.Write(meshFile, map, path, margin, fs, Load, Def, Linked, Textures, VisibleParts);
    Console.Error.WriteLine($"{meshFile} ({watch.ElapsedMilliseconds} ms)");
    return 0;
}

var prefabs = new List<object>();
var models = new List<object>();
var lines = new List<object>();
var roads = new List<object>();
var counts = new Dictionary<string, int>();
void Count(string what) => counts[what] = counts.GetValueOrDefault(what) + 1;
foreach (var item in map.MapItems.Values.OrderBy(i => i.Uid))
{
    try
    {
        switch (item)
        {
            case Prefab p when p.Nodes.Any(n => Near(n.Position, 300)):
            {
                string unit = "prefab." + p.Model;
                var d = PrefabDescriptor.Open(Def(unit, "prefab_desc"), fs);
                var model = Load(Def(unit, "model_desc"));
                if (model is null || d.Nodes.Count != p.Nodes.Count) {Count("prefab_unplaced");break;}
                // Descriptor space is model space; its origin node maps onto the item's first node.
                var origin = d.Nodes[p.Origin];
                var rotation = Quaternion.Normalize(p.Nodes[0].Rotation * Quaternion.Conjugate(MathEx.GetNodeRotation(origin.Direction)));
                Vector3 ToWorld(Vector3 local) => Vector3.Transform(local - origin.Position, rotation) + p.Nodes[0].Position;
                var pieces = Pieces(model, p.Look.ToString(), p.Variant.ToString(), ToWorld, clip: true);
                if (pieces.Count == 0) break;
                Count("prefab");
                prefabs.Add(new {uid = Hex(p.Uid), unit = p.Model.ToString(), model = Def(unit, "model_desc"), variant = p.Variant.ToString(), look = p.Look.ToString(), pieces});
                break;
            }
            case MapModel m when m.Node is not null && Near(m.Node.Position, 30):
            {
                string unit = "model." + m.Name;
                string pmd = Def(unit, "model_desc");
                if (pmd.Length == 0) {Count(Def(unit, "vegetation_model").Length > 0 ? "model_vegetation" : "model_no_desc");break;}
                var model = Load(pmd);
                if (model is null) {Count("model_unreadable");break;}
                var (pos, rot, scale) = (m.Node.Position, m.Node.Rotation, m.Scale);
                var pieces = Pieces(model, m.Look.ToString(), m.Variant.ToString(), v => Vector3.Transform(v * scale, rot) + pos, clip: false);
                Count("model");
                models.Add(new {uid = Hex(m.Uid), source = "model_item", name = Def(unit, "name"), unit = m.Name.ToString(), model = pmd,
                                collision = m.Collision, pmc = Def(unit, "model_coll"), base_z = pos.Y, pieces});
                break;
            }
            case Sign s when s.Node is not null && Near(s.Node.Position, 10):
            {
                string unit = "sign." + s.Model;
                string pmd = Def(unit, "model_desc");
                var model = Load(pmd);
                if (model is null) {Count("sign_no_model");break;}
                var (pos, rot) = (s.Node.Position, s.Node.Rotation);
                var pieces = Pieces(model, s.Look.ToString(), s.Variant.ToString(), v => Vector3.Transform(v, rot) + pos, clip: false);
                Count("sign");
                models.Add(new {uid = Hex(s.Uid), source = "sign_item", name = Def(unit, "sign_name"), unit = s.Model.ToString(), model = pmd,
                                collision = s.Collision, pmc = Def(unit, "model_coll"), dynamic = Def(unit, "dynamic") == "True", base_z = pos.Y, pieces});
                break;
            }
            case Curve c when c.Node is not null && c.ForwardNode is not null && (Near(c.Node.Position, c.Length) || Near(c.ForwardNode.Position, c.Length)):
            {
                var sub = c.Subcurves.FirstOrDefault();
                string unit = "curve." + sub?.Model;
                var pts = Spline(t => c.InterpolateCurve(t).Position, c.Length);
                if (!pts.Any(v => Near(v))) break;
                Count("curve");
                lines.Add(new {uid = Hex(c.Uid), source = "curve_item", name = Def(unit, "name"), unit = sub?.Model.ToString() ?? "", model = Def(unit, "model_desc"),
                               collision = c.Collision, box = Box(Load(Def(unit, "model_desc"))), points = pts.Select(Ros).ToList()});
                break;
            }
            case Buildings b when b.Node is not null && b.ForwardNode is not null && (Near(b.Node.Position, b.Length) || Near(b.ForwardNode.Position, b.Length)):
            {
                string unit = "bld_scheme." + b.Name;
                var pts = Spline(t => b.InterpolateCurve(t).Position, b.Length);
                if (!pts.Any(v => Near(v))) break;
                var first = Linked(Def(unit, "models").Split(';')[0]);
                string pmd = Def(first, "model_desc");
                Count("buildings");
                lines.Add(new {uid = Hex(b.Uid), source = "building_item", name = Def(unit, "name"), unit = b.Name.ToString(), model = pmd,
                               collision = b.Collision, box = Box(Load(pmd)), points = pts.Select(Ros).ToList()});
                break;
            }
            case Road r when r.Node is not null && r.ForwardNode is not null && (Near(r.Node.Position, r.Length) || Near(r.ForwardNode.Position, r.Length)):
            {
                var pts = Spline(t => r.InterpolateCurve(t).Position, r.Length);
                if (!pts.Any(v => Near(v))) break;
                Count("road");
                string look = "road." + r.RoadType;
                object Side(RoadSide s, string side) => new
                {
                    template = Def(look, "template_" + side), template_box = Box(Load(Def(look, "template_" + side))),
                    left_edge_def = DefOf(s.LeftEdge.ToString()), right_edge_def = DefOf(s.RightEdge.ToString()),
                    variant = s.Variant.ToString(), look = s.Look.ToString(), left_edge = s.LeftEdge.ToString(), right_edge = s.RightEdge.ToString(),
                    sidewalk_size = s.Sidewalk.Size.ToString(), sidewalk_material = s.Sidewalk.Material.ToString(), shoulder_blocked = s.ShoulderBlocked,
                    railings = s.Railings.Models.Where(x => x.Model.ToString().Length > 0).Select(x => new
                    {
                        model = x.Model.ToString(), offset = x.Offset, pmd = Def("railing." + x.Model, "model_desc"), box = Box(Load(Def("railing." + x.Model, "model_desc"))),
                    }).ToList(),
                    models = (s.Models ?? []).Where(x => x is not null && x.Name.ToString().Length > 0).Select(x => new
                    {
                        name = x.Name.ToString(), title = Def("model." + x.Name, "name"), distance = x.Distance, offset = x.Offset,
                        pmd = Def("model." + x.Name, "model_desc"), box = Box(Load(Def("model." + x.Name, "model_desc"))),
                    }).ToList(),
                };
                roads.Add(new
                {
                    uid = Hex(r.Uid), look_token = r.RoadType.ToString(), look = defs.GetValueOrDefault(look), city = r.IsCityRoad, collision = r.Collision,
                    points = pts.Select(Ros).ToList(), left = Side(r.Left, "left"), right = Side(r.Right, "right"),
                });
                break;
            }
        }
    }
    catch (Exception ex) {Count("error");Console.Error.WriteLine($"{item.GetType().Name} {Hex(item.Uid)}: {ex.Message}");}
}

// Spline points about 1 m apart.
static List<Vector3> Spline(Func<float, Vector3> at, float length)
{
    int n = Math.Max(2, (int)Math.Ceiling(length));
    return Enumerable.Range(0, n + 1).Select(k => at((float)k / n)).ToList();
}
// Model bounding box in model space (x right, y up, z back), or null.
static object? Box(Model? m) => m is null ? null : new
{
    min = new[] {m.BoundingBox.Start.X, m.BoundingBox.Start.Y, m.BoundingBox.Start.Z},
    max = new[] {m.BoundingBox.End.X, m.BoundingBox.End.Y, m.BoundingBox.End.Z},
};

Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(outFile!))!);
File.WriteAllText(outFile!, JsonSerializer.Serialize(new
{
    format = "ets2-map-objects-raw", margin_m = margin, path_points = path.Count, counts, prefabs, models, lines, roads,
}));
Console.Error.WriteLine($"{string.Join(", ", counts.OrderBy(c => c.Key).Select(c => $"{c.Key} {c.Value}"))} -> {outFile} ({watch.ElapsedMilliseconds} ms)");
return 0;
