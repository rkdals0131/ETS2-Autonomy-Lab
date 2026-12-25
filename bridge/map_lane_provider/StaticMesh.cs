// The placed triangles of the static map items near a path: the simulator's virtual LiDAR and its contacts
// (research/map_objects/extract --mesh, which compiles this file) and the obstacles of a yard (YardSolid.cs).
//
// File: "ETS2OBJ1", int32 JSON length, the JSON header, then float32 triangles (9 a triangle: x, y, z of each corner,
// relative to the header's origin). ROS world: x = SCS X, y = -SCS Z, z = SCS Y, metres. Header: origin, margin_m and
// objects[] {source, uid, name, layer, solid, dynamic, first, count}, first and count in triangles. An item is one
// object per layer: opaque and porous faces are drawn (porous: alpha tested, a fence's mesh or leaves), proxy
// faces only collide (a curve model's _c parts, a railing's or building's col parts, a tree's collision box). solid: a truck
// hits it (collision on; the drawn faces of a model without proxies when its definition names a collision file; curve, building
// and railing items collide only by such parts: far streets and tree walls have none); dynamic: a hit moves it.
//
// Curve, building and railing items repeat a model along their spline: the start part, center parts in turn and the end part, bent
// along it, the centers stretched to fill it (curve_model start_part / variation / end_part; Stretch), or one at each end of even
// steps no longer than the fixed step. Items the game grows from a random seed (vegetation along a curve) are counted, not placed.
using System.Numerics;
using System.Text;
using System.Text.Json;
using System.Text.RegularExpressions;
using TruckLib;
using TruckLib.HashFs;
using TruckLib.Models;
using TruckLib.Models.Ppd;
using TruckLib.ScsMap;
using TruckLib.Sii;
using MapModel = TruckLib.ScsMap.Model;
using Model = TruckLib.Models.Model;
using Sign = TruckLib.ScsMap.Sign;

// The definitions, materials and models of the installed game, read on first use. Not thread safe.
sealed class GameModels(AssetLoader files, int keep = int.MaxValue)
{
    public AssetLoader Files => files;
    readonly Dictionary<string, string[]> materials = new();
    readonly Dictionary<string, Model?> models = new();
    readonly Dictionary<string, PrefabDescriptor> descriptors = new();
    readonly System.Runtime.CompilerServices.ConditionalWeakTable<Piece, Vector3[]> boxes = new();
    public PrefabDescriptor Descriptor(string path) => descriptors.TryGetValue(path, out var d) ? d : descriptors[path] = PrefabDescriptor.Open(path, files);
    // The corners of a piece's box in the model.
    public Vector3[] Corners(Piece piece) => boxes.GetValue(piece, static p =>
    {
        Vector3 lo = new(float.MaxValue), hi = new(float.MinValue);
        foreach (var v in p.Vertices) {lo = Vector3.Min(lo, v.Position);hi = Vector3.Max(hi, v.Position);}
        return Enumerable.Range(0, 8).Select(k => new Vector3((k & 1) == 0 ? lo.X : hi.X, (k & 2) == 0 ? lo.Y : hi.Y, (k & 4) == 0 ? lo.Z : hi.Z)).ToArray();
    });
    Dictionary<string, Dictionary<string, string>>? units;
    // Definition units: unit name -> attribute text (lists joined by ';').
    public Dictionary<string, Dictionary<string, string>> Units
    {
        get
        {
            if (units is not null) return units;
            units = new();
            foreach (var file in files.GetFiles("/def/world/").Where(f => Regex.IsMatch(Path.GetFileName(f), @"^(prefab|model|sign|curve_model|building_scheme|building_model|vegetation_model|railing|hinge|road_\w+)\b") && f.EndsWith(".sii")).Order(StringComparer.Ordinal))
            {
                try
                {
                    foreach (var unit in SiiFile.Open(file, files).Units)
                        units[unit.Name] = unit.Attributes.ToDictionary(a => a.Key, a => Text((object)a.Value).Trim('"'));
                }
                catch (Exception ex) {Console.Error.WriteLine($"{file}: {ex.Message}");}
            }
            return units;
        }
    }
    static string Text(object? v) => v is string s ? s : v is System.Collections.IEnumerable e ? string.Join(";", e.Cast<object>().Select(o => Text(o))) : v?.ToString() ?? "";
    public string Def(string unit, string key) => Units.TryGetValue(unit, out var d) && d.TryGetValue(key, out var v) ? v : "";
    public static string Linked(string text) => Regex.Match(text, @"Value = ([\w.]+)") is {Success: true} m ? m.Groups[1].Value : text;
    // SCS .mat files are SII-like text naming textures by "source" (effect format) or "texture" (legacy format), absolute
    // or relative to the .mat folder; the shader is the "effect" or legacy "material" unit name.
    public string[] Textures(string mat)
    {
        if (materials.TryGetValue(mat, out var cached)) return cached;
        string[] found;
        try
        {
            var text = files.ReadAllText(mat);
            var dir = mat[..(mat.LastIndexOf('/') + 1)];
            found = Regex.Matches(text, "\"([^\"]+\\.(?:tobj|dds))\"").Select(m => m.Groups[1].Value).Select(t => t.StartsWith('/') ? t : dir + t).Distinct().ToArray();
            var effect = Regex.Match(text, "(?:effect|material)\\s*:\\s*\"([^\"]+)\"");
            if (effect.Success) found = [.. found, "effect:" + effect.Groups[1].Value];
        }
        catch (Exception ex) {found = [$"<unreadable: {ex.Message}>"];}
        return materials[mat] = found;
    }
    public Model? Load(string path)
    {
        if (path.Length == 0) return null;
        if (models.TryGetValue(path, out var cached)) return cached;
        if (models.Count >= keep) models.Clear();
        Model? model = null;
        try {model = Model.Open(path, files);}
        catch (Exception ex) {Console.Error.WriteLine($"model {path}: {ex.Message}");}
        return models[path] = model;
    }
    // Parts a variant draws: with one "visible" attribute per part it says which; any other layout draws every part.
    public static bool[] VisibleParts(Model model, string variantName)
    {
        var visible = Enumerable.Repeat(true, model.Parts.Count).ToArray();
        var variant = model.Variants.FirstOrDefault(v => v.Name.ToString() == variantName) ?? model.Variants.FirstOrDefault();
        if (variant is null || model.Parts.Count == 0 || variant.Attributes.Count == 0 || variant.Attributes.Count % model.Parts.Count != 0) return visible;
        int per = variant.Attributes.Count / model.Parts.Count;
        int slot = Enumerable.Range(0, per).FirstOrDefault(k => variant.Attributes[k].Tag.ToString() == "visible", -1);
        if (slot >= 0) for (int i = 0; i < model.Parts.Count; ++i) visible[i] = variant.Attributes[i * per + slot].Value != 0;
        return visible;
    }
}

// The items StaticMesh places, by the cells their nodes lie in; a compound's items are not among the map's own.
sealed class StaticItems
{
    const float Cell = 256, FarM = 300;
    readonly Dictionary<(int, int), List<MapItem>> cells = new();
    readonly List<MapItem> longItems = [];
    static (int, int) Key(Vector3 v) => ((int)MathF.Floor(v.X / Cell), (int)MathF.Floor(v.Z / Cell));
    public static IEnumerable<MapItem> Of(Map map) => map.MapItems.Values.Concat(map.MapItems.Values.OfType<Compound>().SelectMany(c => c.MapItems.Values));
    public StaticItems(Map map)
    {
        foreach (var item in Of(map))
        {
            IEnumerable<INode?> nodes = item switch
            {
                Prefab p => p.Nodes, MapModel m => [m.Node], Hinge h => [h.Node], Sign s => [s.Node],
                Curve or Buildings or Road => [((PolylineItem)item).Node, ((PolylineItem)item).ForwardNode], _ => [],
            };
            if (item is PolylineItem {Length: > FarM} && nodes.Any()) {longItems.Add(item);continue;}
            foreach (var k in nodes.OfType<INode>().Select(n => Key(n.Position)).Distinct())
            {
                if (!cells.TryGetValue(k, out var list)) cells[k] = list = [];
                list.Add(item);
            }
        }
    }
    public IEnumerable<MapItem> Near(Vector3 lo, Vector3 hi)
    {
        var (x0, z0) = Key(lo - new Vector3(FarM));var (x1, z1) = Key(hi + new Vector3(FarM));
        var found = new HashSet<MapItem>(longItems);
        for (int x = x0; x <= x1; ++x) for (int z = z0; z <= z1; ++z) if (cells.TryGetValue((x, z), out var list)) found.UnionWith(list);
        return found;
    }
}

static class StaticMesh
{
    // The ground beside a road: its plane carried on, in strips, except where a strip would cover another road or prefab.
    const float GroundStripM = 3;
    const int GroundStrips = 4;
    // Above the path: over what the grid counts as an obstacle (4.2 m). Below: a road under a bridge.
    const float AboveM = 6, BelowM = 6;
    static readonly Regex NotDrawn = new(@"decal|shadowonly|\.none\.|invis|lightmap", RegexOptions.CultureInvariant);
    static readonly Regex AlphaTested = new(@"\.a\.rfx|\.a8|leaves|grass|\.tree", RegexOptions.CultureInvariant);
    public enum Layer {Opaque, Porous, Proxy}
    // One item's triangles of a layer: first and count in triangles.
    public sealed record Placed(string Source, ulong Uid, string Name, Layer Layer, bool Solid, bool Dynamic, int First, int Count);
    // Triangles: x, y, z of each corner in the ROS world less the origin's (Origin: SCS coordinates).
    public sealed record Mesh(Vector3 Origin, List<float> Triangles, List<Placed> Objects, SortedDictionary<string, int> Counts);

    public static Mesh Collect(IEnumerable<MapItem> items, IReadOnlyList<Vector3> path, float margin, GameModels game)
    {
        Func<string, Model?> load = game.Load;
        Func<string, string, string> def = game.Def;
        Func<string, string> linked = GameModels.Linked;
        Func<string, string[]> textures = game.Textures;
        Func<Model, string, bool[]> visibleParts = GameModels.VisibleParts;
        const float Cell = 8;
        // The least and greatest path height around each cell within the margin.
        var cells = new Dictionary<(int, int), (float Lo, float Hi)>();
        int reach = (int)MathF.Ceiling(margin / Cell);
        foreach (var p in path)
        {
            int cx = (int)MathF.Floor(p.X / Cell), cz = (int)MathF.Floor(p.Z / Cell);
            for (int dx = -reach; dx <= reach; ++dx) for (int dz = -reach; dz <= reach; ++dz)
            {
                if (dx * dx + dz * dz > (reach + 1) * (reach + 1)) continue;
                var k = (cx + dx, cz + dz);
                cells[k] = cells.TryGetValue(k, out var h) ? (MathF.Min(h.Lo, p.Y), MathF.Max(h.Hi, p.Y)) : (p.Y, p.Y);
            }
        }
        bool Kept(Vector3 a, Vector3 b, Vector3 c)
        {
            var m = (a + b + c) / 3;
            return cells.TryGetValue(((int)MathF.Floor(m.X / Cell), (int)MathF.Floor(m.Z / Cell)), out var h)
                && MathF.Min(a.Y, MathF.Min(b.Y, c.Y)) < h.Hi + AboveM && MathF.Max(a.Y, MathF.Max(b.Y, c.Y)) > h.Lo - BelowM;
        }
        int minX = cells.Keys.Min(k => k.Item1), maxX = cells.Keys.Max(k => k.Item1), minZ = cells.Keys.Min(k => k.Item2), maxZ = cells.Keys.Max(k => k.Item2);
        bool AnyCell(int x0, int x1, int z0, int z1)
        {
            for (int x = Math.Max(x0, minX); x <= Math.Min(x1, maxX); ++x) for (int z = Math.Max(z0, minZ); z <= Math.Min(z1, maxZ); ++z) if (cells.ContainsKey((x, z))) return true;
            return false;
        }
        bool NearPath(Vector3 v, float extra)
        {
            int n = (int)MathF.Ceiling(extra / Cell), cx = (int)MathF.Floor(v.X / Cell), cz = (int)MathF.Floor(v.Z / Cell);
            return AnyCell(cx - n, cx + n, cz - n, cz + n);
        }
        // Whether a placed piece comes within so many cells of the path: from its box, whose placing is rigid but for a scale.
        bool Reaches(Piece piece, Func<Vector3, Vector3> toWorld, int more)
        {
            if (piece.Vertices.Count == 0) return false;
            Vector3 lo = new(float.MaxValue), hi = new(float.MinValue);
            foreach (var c in game.Corners(piece)) {var w = toWorld(c);lo = Vector3.Min(lo, w);hi = Vector3.Max(hi, w);}
            return AnyCell((int)MathF.Floor(lo.X / Cell) - more, (int)MathF.Floor(hi.X / Cell) + more, (int)MathF.Floor(lo.Z / Cell) - more, (int)MathF.Floor(hi.Z / Cell) + more);
        }

        var origin = new Vector3(MathF.Round(path[0].X), MathF.Round(path[0].Y), MathF.Round(path[0].Z));
        var tris = new List<float>();
        var objects = new List<Placed>();
        var counts = new SortedDictionary<string, int>();
        const float SurfaceCell = 16;
        var surface = new Dictionary<(int, int), List<(Vector3 A, Vector3 B, Vector3 C)>>();
        var grounds = new List<(Road Road, (Vector3 At, Vector3 Out)[][] Sides)>();
        static int CellOf(float v) => (int)MathF.Floor(v / SurfaceCell);
        void Surface(Vector3 a, Vector3 b, Vector3 c)
        {
            var lo = Vector3.Min(a, Vector3.Min(b, c));var hi = Vector3.Max(a, Vector3.Max(b, c));
            for (int x = CellOf(lo.X); x <= CellOf(hi.X); ++x) for (int z = CellOf(lo.Z); z <= CellOf(hi.Z); ++z)
            {
                if (!surface.TryGetValue((x, z), out var list)) surface[(x, z)] = list = [];
                list.Add((a, b, c));
            }
        }
        // A surface at most BelowM under the point: what the point's strip would cover.
        bool Covers(Vector3 p)
        {
            foreach (var (a, b, c) in surface.GetValueOrDefault((CellOf(p.X), CellOf(p.Z))) ?? [])
            {
                float d = (b.Z - c.Z) * (a.X - c.X) + (c.X - b.X) * (a.Z - c.Z);
                if (MathF.Abs(d) < 1e-6f) continue;
                float u = ((b.Z - c.Z) * (p.X - c.X) + (c.X - b.X) * (p.Z - c.Z)) / d, v = ((c.Z - a.Z) * (p.X - c.X) + (a.X - c.X) * (p.Z - c.Z)) / d;
                if (u < 0 || v < 0 || u + v > 1) continue;
                float above = p.Y - (u * a.Y + v * b.Y + (1 - u - v) * c.Y);
                if (above > .1f && above < BelowM) return true;
            }
            return false;
        }
        void Count(string what) => counts[what] = counts.GetValueOrDefault(what) + 1;
        void Add(Vector3 a, Vector3 b, Vector3 c)
        {
            if (!Kept(a, b, c)) return;
            foreach (var v in new[] {a, b, c}) {tris.Add(v.X - origin.X);tris.Add(-(v.Z - origin.Z));tris.Add(v.Y - origin.Y);}
        }
        void Object(string source, ulong uid, string name, bool solid, bool dynamic, Layer layer, Action emit)
        {
            int first = tris.Count / 9;
            emit();
            int count = tris.Count / 9 - first;
            if (count == 0) return;
            Count(source + "." + layer.ToString().ToLowerInvariant());
            objects.Add(new(source, uid, name, layer, solid, dynamic, first, count));
        }
        // The drawn faces of an item, solid unless its collision proxies are.
        void Item(string source, ulong uid, string name, bool collides, bool dynamic, bool proxies, Action<Layer> emit)
        {
            foreach (var layer in proxies ? new[] {Layer.Opaque, Layer.Porous, Layer.Proxy} : [Layer.Opaque, Layer.Porous])
                Object(source, uid, name, collides && (layer == Layer.Proxy || !proxies), dynamic, layer, () => emit(layer));
        }
        string Effect(Model model, int look, Piece piece)
        {
            var materials = model.Looks.Count > 0 ? model.Looks[look].Materials : [];
            return piece.Material >= materials.Count ? "" : textures(materials[(int)piece.Material]).FirstOrDefault(t => t.StartsWith("effect:")) ?? "";
        }
        bool In(Layer layer, Model model, int look, Piece piece)
        {
            var effect = Effect(model, look, piece);
            return layer == Layer.Proxy || !NotDrawn.IsMatch(effect) && AlphaTested.IsMatch(effect) == (layer == Layer.Porous);
        }
        int LookOf(Model model, string look) => Math.Max(0, model.Looks.FindIndex(l => l.Name.ToString() == look));
        static bool Proxy(string part) => part.StartsWith("coll", StringComparison.OrdinalIgnoreCase);
        void Place(Layer layer, Model model, string look, string variant, Func<Vector3, Vector3> toWorld, bool paved = false)
        {
            int li = LookOf(model, look);
            var visible = visibleParts(model, variant);
            for (int k = 0; k < model.Parts.Count; ++k)
            {
                if (!visible[k] || Proxy(model.Parts[k].Name.ToString())) continue;
                foreach (var piece in model.Parts[k].Pieces.Where(p => In(layer, model, li, p) && Reaches(p, toWorld, paved ? 2 : 0)))
                {
                    var world = piece.Vertices.Select(v => toWorld(v.Position)).ToArray();
                    foreach (var t in piece.Triangles)
                    {
                        Add(world[t.A], world[t.B], world[t.C]);
                        if (paved) Surface(world[t.A], world[t.B], world[t.C]);
                    }
                }
            }
        }

        static Vector3 Size(string text)
        {
            var v = Regex.Matches(text, @"-?\d+(?:\.\d+)?").Select(m => float.Parse(m.Value)).ToArray();
            return v.Length == 3 ? new(v[0], v[1], v[2]) : Vector3.Zero;
        }
        // The upright faces of a box standing on the item's origin.
        void Box(Vector3 size, Func<Vector3, Vector3> toWorld)
        {
            var corner = new[] {(-1, -1), (1, -1), (1, 1), (-1, 1)}.Select(c => new Vector3(c.Item1 * size.X / 2, 0, c.Item2 * size.Z / 2)).ToArray();
            for (int k = 0; k < 4; ++k)
            {
                Vector3 a = corner[k], b = corner[(k + 1) % 4], up = Vector3.UnitY * size.Y;
                Add(toWorld(a), toWorld(b), toWorld(a + up));Add(toWorld(a + up), toWorld(b), toWorld(b + up));
            }
        }

        // Items of one model on one node run on: the first and last parts stand only at the ends of the whole chain.
        // A repeated model, bent along the spline. shift: sideways (to the right) and up at a distance along it.
        void Along(Layer layer, Model model, string look, IReadOnlyList<(string[] Parts, string[] Proxies, bool Center)> elements, Func<float, (Vector3 Position, Vector3 Forward, Vector3 Right, Vector3 Up)> at, float length, Func<float, Vector2> shift, float scale, float step, float stretch, bool flip)
        {
            int li = LookOf(model, look);
            var extents = elements.Select(e =>
            {
                float lo = float.MaxValue, hi = float.MinValue;
                foreach (var part in model.Parts.Where(p => e.Parts.Contains(p.Name.ToString())))
                    foreach (var piece in part.Pieces) foreach (var v in piece.Vertices) {lo = MathF.Min(lo, v.Position.Z);hi = MathF.Max(hi, v.Position.Z);}
                return (Lo: lo, Hi: hi);
            }).ToList();
            float Size(int e) => extents[e].Hi > extents[e].Lo ? (extents[e].Hi - extents[e].Lo) * scale : 0;
            var all = Enumerable.Range(0, elements.Count).Where(e => Size(e) > 0).ToList();
            var centers = all.Where(e => elements[e].Center && Size(e) > .05f).ToList();
            int first = all.Contains(0) && !elements[0].Center ? 0 : -1, last = elements.Count > 1 && all.Contains(elements.Count - 1) && !elements[^1].Center ? elements.Count - 1 : -1;
            var layout = new List<(int Element, float S, float Length)>();
            if (step > 0)
            {
                int n = (int)MathF.Ceiling(length / step);
                for (int k = 0; k <= n; ++k)
                {
                    int e = k == 0 && first >= 0 ? first : k == n && last >= 0 ? last : centers.Count > 0 ? centers[k % centers.Count] : -1;
                    if (e >= 0) layout.Add((e, k * length / n - Size(e) / 2, Size(e)));
                }
            }
            else
            {
                float ends = (first < 0 ? 0 : Size(first)) + (last < 0 ? 0 : Size(last)), room = length - ends;
                int n = centers.Count == 0 ? 0 : Math.Max(ends > 0 ? 0 : 1, (int)MathF.Round(room / (centers.Average(Size) * MathF.Max(stretch, .01f))));
                float fit = n == 0 && ends > 0 ? length / ends : 1, s = 0, run = Enumerable.Range(0, n).Sum(k => Size(centers[k % centers.Count]));
                void Next(int e, float size) {layout.Add((e, s, size));s += size;}
                if (first >= 0) Next(first, Size(first) * fit);
                for (int k = 0; k < n; ++k) Next(centers[k % centers.Count], Size(centers[k % centers.Count]) * room / run);
                if (last >= 0) Next(last, Size(last) * fit);
            }
            foreach (var (e, s0, len) in layout)
            {
                var (lo, hi) = extents[e];
                foreach (var part in model.Parts.Where(p => (layer == Layer.Proxy ? elements[e].Proxies : elements[e].Parts).Contains(p.Name.ToString())))
                {
                    // Some models draw startcol where the end part is, and endcol where the start part is.
                    var own = part.Pieces.SelectMany(p => p.Vertices).Select(v => v.Position.Z).DefaultIfEmpty(lo).ToArray();
                    var (from, to) = own.Min() >= hi - .01f || own.Max() <= lo + .01f ? (own.Min(), own.Max()) : (lo, hi);
                    foreach (var piece in part.Pieces.Where(p => In(layer, model, li, p)))
                    {
                        var world = piece.Vertices.Select(v =>
                        {
                            // Models run along +z, x to the left of the travel.
                            float s = s0 + (v.Position.Z - from) / MathF.Max(to - from, 1e-3f) * len, side = -v.Position.X * scale;
                            if (flip) side = -side;
                            float on = Math.Clamp(s, 0, length);
                            var o = at(on / length);
                            var off = shift(on);
                            return o.Position + o.Forward * (s - on) + o.Right * (side + off.X) + o.Up * (v.Position.Y * scale + off.Y);
                        }).ToArray();
                        foreach (var t in piece.Triangles) Add(world[t.A], world[t.B], world[t.C]);
                    }
                }
            }
        }
        // A spline item's frame at a share of its length: upright, then rolled about the travel as its nodes are.
        static (Vector3 Position, Vector3 Forward, Vector3 Right, Vector3 Up) Frame(PolylineItem item, float t, bool line = false)
        {
            static float Roll(Quaternion q)
            {
                Vector3 f = Vector3.Transform(-Vector3.UnitZ, q), u = Vector3.Transform(Vector3.UnitY, q), r = Vector3.Normalize(new Vector3(-f.Z, 0, f.X));
                return MathF.Atan2(Vector3.Dot(u, r), Vector3.Dot(u, Vector3.Cross(r, f)));
            }
            Vector3 a = item.Node.Position, b = item.ForwardNode.Position;
            var o = line ? new OrientedPoint(Vector3.Lerp(a, b, t), MathEx.GetNodeRotation(b - a)) : item.InterpolateCurve(t);
            float from = Roll(item.Node.Rotation), roll = from + MathF.IEEERemainder(Roll(item.ForwardNode.Rotation) - from, MathF.Tau) * t;
            var forward = Vector3.Transform(-Vector3.UnitZ, o.Rotation);
            var right = Vector3.Normalize(new Vector3(-forward.Z, 0, forward.X));
            var (sin, cos) = MathF.SinCos(roll);
            return (o.Position, forward, right * cos - Vector3.UnitY * sin, Vector3.UnitY * cos + right * sin);
        }
        // Heights at even steps of the length, linear between them.
        static float Rise(List<float> heights, float along)
        {
            if (heights.Count < 2) return 0;
            float k = Math.Clamp(along, 0, 1) * (heights.Count - 1);
            int i = Math.Min((int)k, heights.Count - 2);
            return float.Lerp(heights[i], heights[i + 1], k - i);
        }
        static (string[], string[], bool) Element(string part, bool center) => ([part], [part + "_c"], center);
        // A railing model's start, center and end parts, each with a col part to collide with. Where they come 5 m and 15 m long,
        // the start and end col parts spread sideways past the railing, over the lanes beside it.
        static (string[], string[], bool)[] Sections(Model model, float length)
        {
            string size = model.Parts.Any(p => p.Name.ToString() == "center5m") ? length < 30 ? "5m" : "15m" : "";
            return [.. new[] {"start", "center", "end"}.Select(at => (new[] {at + size}, new[] {(size.Length > 0 ? "center" : at) + "col" + size}, at == "center"))];
        }
        static bool Proxies(Model model, IEnumerable<(string[] Parts, string[] Proxies, bool Center)> elements) => elements.Any(e => model.Parts.Any(p => e.Proxies.Contains(p.Name.ToString())));
        // "name | part, part, ... : weight | ...": the heaviest center parts of a variation.
        static string Heaviest(string variation) => variation.Split('|').Skip(1).Select(t => t.Split(':')).Where(t => t[0].Trim().Length > 0)
            .OrderByDescending(t => t.Length > 1 && float.TryParse(t[1], out var w) ? w : 0).Select(t => t[0].Trim()).FirstOrDefault() ?? "";

        foreach (var item in items.OrderBy(i => i.Uid))
        {
            try
            {
                switch (item)
                {
                    case Prefab p when p.Nodes.Any(n => NearPath(n.Position, 300)):
                    {
                        string unit = "prefab." + p.Model;
                        var d = game.Descriptor(def(unit, "prefab_desc"));
                        var model = load(def(unit, "model_desc"));
                        if (model is null || d.Nodes.Count != p.Nodes.Count) {Count("prefab_unplaced");break;}
                        var o = d.Nodes[p.Origin];
                        var rotation = Quaternion.Normalize(p.Nodes[0].Rotation * Quaternion.Conjugate(MathEx.GetNodeRotation(o.Direction)));
                        Item("prefab", p.Uid, p.Model.ToString(), true, false, false,
                            layer => Place(layer, model, p.Look.ToString(), p.Variant.ToString(), v => Vector3.Transform(v - o.Position, rotation) + p.Nodes[0].Position, layer == Layer.Opaque));
                        break;
                    }
                    case MapModel m when m.Node is not null && NearPath(m.Node.Position, 60):
                    {
                        string unit = "model." + m.Name, pmd = def(unit, "model_desc");
                        if (linked(def(unit, "vegetation_model")) is {Length: > 0} plant)
                        {
                            if (load(def(plant, "hi_poly_model")) is not {} tree) {Count("tree_unreadable");break;}
                            // Vegetation stands upright whatever its node's tilt: a recorded truck drove where tilted trees would lie.
                            var ahead = Vector3.Transform(-Vector3.UnitZ, m.Node.Rotation);
                            var upright = Quaternion.CreateFromAxisAngle(Vector3.UnitY, MathF.Atan2(-ahead.X, -ahead.Z));
                            Vector3 Put(Vector3 v) => Vector3.Transform(v * m.Scale, upright) + m.Node.Position;
                            Item("tree", m.Uid, def(unit, "name"), false, false, false, layer => Place(layer, tree, m.Look.ToString(), m.Variant.ToString(), Put));
                            if (m.Collision && def(plant, "use_collision") == "True") Object("tree", m.Uid, def(unit, "name"), true, false, Layer.Proxy, () => Box(Size(def(plant, "colbox_size")), Put));
                            break;
                        }
                        if (pmd.Length == 0) {Count("model_no_desc");break;}
                        if (load(pmd) is not {} model) {Count("model_unreadable");break;}
                        Item("model", m.Uid, def(unit, "name"), m.Collision && def(unit, "model_coll").Length > 0, def(unit, "dynamic") == "True", false,
                            layer => Place(layer, model, m.Look.ToString(), m.Variant.ToString(), v => Vector3.Transform(v * m.Scale, m.Node.Rotation) + m.Node.Position));
                        break;
                    }
                    case Hinge h when h.Node is not null && NearPath(h.Node.Position, 10):
                    {
                        string unit = "hinge." + h.Model;
                        if (load(def(unit, "model_desc")) is not {} model) {Count("hinge_no_model");break;}
                        Item("hinge", h.Uid, h.Model.ToString(), true, true, false,
                            layer => Place(layer, model, h.Look.ToString(), "", v => Vector3.Transform(v, h.Node.Rotation) + h.Node.Position));
                        break;
                    }
                    case Sign s when s.Node is not null && NearPath(s.Node.Position, 10):
                    {
                        string unit = "sign." + s.Model;
                        if (load(def(unit, "model_desc")) is not {} model) {Count("sign_no_model");break;}
                        Item("sign", s.Uid, def(unit, "sign_name"), s.Collision && def(unit, "model_coll").Length > 0, def(unit, "dynamic") == "True", false,
                            layer => Place(layer, model, s.Look.ToString(), s.Variant.ToString(), v => Vector3.Transform(v, s.Node.Rotation) + s.Node.Position));
                        break;
                    }
                    case Curve c when c.Node is not null && c.ForwardNode is not null && (NearPath(c.Node.Position, c.Length) || NearPath(c.ForwardNode.Position, c.Length)):
                    {
                        foreach (var sub in c.Subcurves.Where(q => q is not null && q.Model.ToString().Length > 0))
                        {
                            string unit = "curve." + sub.Model, pmd = def(unit, "model_desc");
                            if (pmd.Length == 0) {Count(def(unit, "vegetation").Length > 0 ? "curve_vegetation" : "curve_no_desc");continue;}
                            if (load(pmd) is not {} model) {Count("curve_unreadable");continue;}
                            var variations = def(unit, "variation").Split(';');
                            int chosen = Math.Max(0, Array.FindIndex(variations, v => v.Split('|')[0].Trim() == sub.CenterPartVariation.ToString()));
                            string centre = Heaviest(variations.ElementAtOrDefault(chosen) ?? "");
                            if (centre.Length == 0) centre = model.Parts.FirstOrDefault(p => !Proxy(p.Name.ToString()))?.Name.ToString() ?? "";
                            var elements = centre.Split(',').Select(p => Element(p.Trim(), true))
                                .Prepend(Element(Joined(c.Node.BackwardItem) ? "" : sub.FirstPart.ToString(), false)).Append(Element(Joined(c.ForwardNode.ForwardItem) ? "" : sub.LastPart.ToString(), false)).ToArray();
                            bool Joined(IMapObject next) => next is Curve q && q != c && q.Subcurves.Any(x => x is not null && x.Model.ToString() == sub.Model.ToString());
                            float length = c.UseLinearPath ? Vector3.Distance(c.Node.Position, c.ForwardNode.Position) : c.Length;
                            float fixedStep = sub.FixedStep > 0 ? sub.FixedStep : float.TryParse(def(unit, "fixed_step"), out var f) ? f : 0;
                            Vector2 Shift(float d) => Vector2.Lerp(new(sub.OffsetFromBaseCurveStartX, sub.OffsetFromBaseCurveStartY), new(sub.OffsetFromBaseCurveEndX, sub.OffsetFromBaseCurveEndY), d / length)
                                + Vector2.UnitY * (sub.InitialHeightOffset + (sub.IgnoreHeightOffsets ? 0 : Rise(sub.HeightOffsets, d / length)));
                            Item("curve", c.Uid, def(unit, "name"), c.Collision && Proxies(model, elements), false, true,
                                layer => Along(layer, model, sub.Look.ToString(), elements, t => Frame(c, t, c.UseLinearPath), length, Shift, sub.Scale > 0 ? sub.Scale : 1, fixedStep, sub.Stretch, sub.InvertGeometry));
                        }
                        break;
                    }
                    case Buildings b when b.Node is not null && b.ForwardNode is not null && (NearPath(b.Node.Position, b.Length) || NearPath(b.ForwardNode.Position, b.Length)):
                    {
                        string first = linked(def("bld_scheme." + b.Name, "models").Split(';')[0]), pmd = def(first, "model_desc");
                        if (pmd.Length == 0) {Count("building_no_desc");break;}
                        if (load(pmd) is not {} model) {Count("building_unreadable");break;}
                        bool Joined(IMapObject next) => next is Buildings q && q != b && q.Name.ToString() == b.Name.ToString();
                        var elements = def(first, "railing_model") == "True"
                            ? Sections(model, b.Length).Where((_, k) => !(k == 0 && Joined(b.Node.BackwardItem) || k == 2 && Joined(b.ForwardNode.ForwardItem))).ToArray()
                            : model.Parts.Select(p => p.Name.ToString()).Where(p => !Proxy(p) && !p.EndsWith("_c")).Select(p => Element(p, true)).ToArray();
                        Item("building", b.Uid, def("bld_scheme." + b.Name, "name"), b.Collision && Proxies(model, elements), false, true,
                            layer => Along(layer, model, b.Look.ToString().Length > 0 ? b.Look.ToString() : def(first, "look_name"), elements, t => Frame(b, t), b.Length, d => new(0, Rise(b.HeightOffsets, d / b.Length)), 1, 0, b.Stretch, false));
                        break;
                    }
                    case Road r when r.Node is not null && r.ForwardNode is not null && (NearPath(r.Node.Position, r.Length) || NearPath(r.ForwardNode.Position, r.Length)):
                    {
                        string look = "road." + r.RoadType;
                        int Lanes(string side) => def(look, "lanes_" + side).Split(';').Count(l => l.Trim().Length > 0);
                        float.TryParse(def(look, "road_offset"), out float offset);
                        // Lanes are 4.5 m apart: on each side of the offset, or a one-way road's around the reference line.
                        bool oneWay = def(look, "template_left").Length == 0 && (Lanes("left") == 0 || Lanes("right") == 0);
                        float around = (Lanes("left") + Lanes("right") + 1) / 2 * 4.5f;
                        float left = offset + (oneWay ? around : Lanes("left") * 4.5f), right = offset + (oneWay ? around : Lanes("right") * 4.5f);
                        int n = Math.Max(1, (int)MathF.Ceiling(r.Length / 4));
                        var rows = Enumerable.Range(0, n + 1).Select(k =>
                        {
                            var o = Frame(r, (float)k / n);
                            return (L: o.Position - o.Right * left, R: o.Position + o.Right * right, o.Right);
                        }).ToList();
                        Object("road", r.Uid, r.RoadType.ToString(), false, false, Layer.Opaque, () =>
                        {
                            for (int k = 0; k < n; ++k)
                                foreach (var (a, b, c) in new[] {(rows[k].L, rows[k].R, rows[k + 1].L), (rows[k + 1].L, rows[k].R, rows[k + 1].R)}) {Add(a, b, c);Surface(a, b, c);}
                        });
                        grounds.Add((r, [rows.Select(q => (q.L, -q.Right)).ToArray(), rows.Select(q => (q.R, q.Right)).ToArray()]));
                        // A railing's offset is from road_offset beside the reference line, its model's +x away from the road on the right.
                        foreach (var (side, sign) in new[] {(r.Left, -1), (r.Right, 1)})
                        foreach (var (rail, k) in side.Railings.Models.Select((x, k) => (x, k)).Where(x => x.x.Model.ToString().Length > 0))
                        foreach (int to in k == 0 && side.Railings.DoubleSided ? new[] {sign, -sign} : [sign])
                        {
                            if (load(def("railing." + rail.Model, "model_desc")) is not {} model) {Count("railing_unreadable");continue;}
                            bool Joined(IMapObject next) => next is Road q && q != r && (sign < 0 ? q.Left : q.Right).Railings.Models.Any(x => x.Model.ToString() == rail.Model.ToString());
                            var sections = Sections(model, r.Length).Where((_, at) => !(at == 0 && Joined(r.Node.BackwardItem) || at == 2 && Joined(r.ForwardNode.ForwardItem))).ToArray();
                            if (k == 1 && side.Railings.CenterPartOnly) sections = [.. sections.Where(q => q.Item3)];
                            Item("railing", r.Uid, rail.Model.ToString(), r.Collision && Proxies(model, sections), false, true,
                                layer => Along(layer, model, "", sections, t => Frame(r, t), r.Length, _ => new(to * (offset + rail.Offset), 0), 1, 0, 1, to > 0 != (k == 0 && side.Railings.InvertRailing)));
                        }
                        break;
                    }
                }
            }
            catch (Exception ex) {Count("error");Console.Error.WriteLine($"{item.GetType().Name} {item.Uid:x16}: {ex.Message}");}
        }

        foreach (var (r, sides) in grounds) Object("ground", r.Uid, r.RoadType.ToString(), false, false, Layer.Opaque, () =>
        {
            foreach (var side in sides) for (int k = 0; k + 1 < side.Length; ++k) for (int j = 0; j < GroundStrips; ++j)
            {
                Vector3 At(int row, float strip) => side[row].At + side[row].Out * (strip * GroundStripM);
                var (a, b, c, d) = (At(k, j), At(k, j + 1), At(k + 1, j), At(k + 1, j + 1));
                if (new[] {a, b, c, d, (a + b + c + d) / 4}.Any(Covers)) continue;
                Add(a, b, c);Add(c, b, d);
            }
        });

        return new(origin, tris, objects, counts);
    }

    public static void Write(string file, Map map, List<Vector3> path, float margin, GameModels game)
    {
        var (origin, tris, objects, counts) = Collect(StaticItems.Of(map), path, margin, game);
        var header = Encoding.UTF8.GetBytes(JsonSerializer.Serialize(new
        {
            format = "ets2-static-mesh", version = 1, frame_id = "world", origin = new[] {origin.X, -origin.Z, origin.Y},
            margin_m = margin, triangles = tris.Count / 9, counts,
            objects = objects.Select(o => new {source = o.Source, uid = o.Uid.ToString("x16"), name = o.Name, layer = o.Layer.ToString().ToLowerInvariant(), solid = o.Solid, dynamic = o.Dynamic, first = o.First, count = o.Count}),
        }));
        Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(file))!);
        using var stream = new BufferedStream(File.Create(file));
        stream.Write("ETS2OBJ1"u8);
        stream.Write(BitConverter.GetBytes(header.Length));
        stream.Write(header);
        stream.Write(System.Runtime.InteropServices.MemoryMarshal.AsBytes(System.Runtime.InteropServices.CollectionsMarshal.AsSpan(tris)));
        Console.Error.WriteLine($"{tris.Count / 9} triangles, {objects.Count} objects: {string.Join(", ", counts.Select(c => $"{c.Key} {c.Value}"))}");
    }
}
