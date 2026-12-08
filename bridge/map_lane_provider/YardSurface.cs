using System.Globalization;
using System.Numerics;
using System.Text;
using System.Text.Json;
using System.Text.RegularExpressions;
using TruckLib;
using TruckLib.HashFs;
using TruckLib.ScsMap;
using TruckLib.Sii;
using Model = TruckLib.Models.Model;

// Ground surface kinds of a yard (C6 surfaces, surface_overhead, surface_source): the prefab models (.pmd/.pmg) within
// the yard prefab's model box plus a margin, each piece's material (.mat) and the textures it names, and the terrain
// quads beside roads, terrain items and prefab nodes. World frame of C6: x = SCS X, y = -SCS Z, metres.
static class YardSurface
{
    public const double CellM = .25;
    public const float MarginM = 25;
    const double RaisedM = .4, OverheadM = 3.5, CurbM = .08, CurbWindowM = 3, MinRingM2 = 1;
    const int FillIterations = 400;
    public const string Rules = "texture names; ground = lowest ground face + 0.4 m; structure 0.4-3.5 m; overhead > 3.5 m; curb: paved 0.08-0.4 m above the lowest face within 3 m";
    public const string Blend = "alpha-second";

    public const int Transparent = -1;
    public const byte None = 0, Asphalt = 1, Concrete = 2, Pavers = 3, Curb = 4, Grass = 5, Gravel = 6, Dirt = 7, Vegetation = 8, Water = 9, Other = 10, Structure = 11;
    public static readonly string[] Kinds = ["none", "asphalt", "concrete", "pavers", "curb", "grass", "gravel", "dirt", "vegetation", "water", "other", "structure"];
    // C6 names no water kind: water faces are written as other.
    static string Written(int kind) => kind == Water ? "other" : Kinds[kind];
    static bool IsPaved(int k) => k is Asphalt or Concrete or Pavers;
    static bool IsGround(int k) => k is Asphalt or Concrete or Pavers or Grass or Gravel or Dirt;

    // Shader names (.mat "effect", legacy "material") of faces that draw no ground: decals, shadow casters, lightmaps.
    static readonly Regex EffectTransparent = new(@"decal|shadowonly|\.none\.|invis|lightmap", RegexOptions.CultureInvariant);
    static readonly (int Kind, Regex Pattern)[] TextureRules =
    [
        (Transparent, new(@"decal|/lines|lines_|marking|typo|stripes|shadow|none_umat|/invis|ter_trans")),
        (Water, new("water")),
        (Vegetation, new("vegetation|tree|bush|hedge|leaf|leaves|flower|ivy")),
        (Grass, new("grass|lawn|meadow|countryside|field|moss")),
        (Gravel, new("gravel|pebble|ballast|crushed|stone|rock")),
        (Dirt, new("dirt|soil|sand|mud|ground|earth|clay")),
        (Curb, new("kerb|curb")),
        (Asphalt, new("asphalt|tarmac|^asp_|_asp_")),
        (Concrete, new("concrete|conc_|_conc")),
        (Pavers, new("tile|cobble|paving|pavement|sidewalk|brick|hexagon|pavers|setts")),
    ];
    static readonly Regex NotDiffuse = new(@"_nrm|_height|nrm\.tobj|/flat_|/blank_");

    // Kind of a material from the file names of its textures (the first that names one), then the words of extra; a
    // texture under /material/road/ naming nothing else is road asphalt. Entries "effect:<shader>" are shaders.
    public static int Classify(IReadOnlyList<string> textures, string extra = "")
    {
        if (textures.Any(t => t.StartsWith("effect:", StringComparison.Ordinal) && EffectTransparent.IsMatch(t[7..].ToLowerInvariant()))) return Transparent;
        var texts = textures.Where(t => !t.StartsWith("effect:", StringComparison.Ordinal)).Select(t => t.ToLowerInvariant())
            .Concat(extra.ToLowerInvariant().Split(' ').Where(t => t.Length > 0)).ToList();
        foreach (var text in texts)
        {
            var name = text[(text.LastIndexOf('/') + 1)..];
            foreach (var (kind, pattern) in TextureRules) if (pattern.IsMatch(name)) return kind;
        }
        return texts.Any(t => t.Contains("/material/road/", StringComparison.Ordinal)) ? Asphalt : Other;
    }
    // Two-texture "weight.weight" shaders blend their first two diffuse textures by the vertex colour alpha: the kinds of
    // (first, second), or null for other shaders, equal kinds or a transparent texture.
    public static (int First, int Second)? BlendKinds(IReadOnlyList<string> textures)
    {
        var effect = textures.FirstOrDefault(t => t.StartsWith("effect:", StringComparison.Ordinal))?[7..] ?? "";
        var diffuse = textures.Where(t => !t.StartsWith("effect:", StringComparison.Ordinal) && !NotDiffuse.IsMatch(t)).ToList();
        if (!effect.Contains("weight.weight", StringComparison.Ordinal) || diffuse.Count < 2) return null;
        int a = Classify([diffuse[0]]), b = Classify([diffuse[1]]);
        return a == b || a == Transparent || b == Transparent ? null : (a, b);
    }

    // ---- input gathered from the game files ----

    // A model piece placed in the world: its kind, the blend pair, near-horizontal triangles (x, y, z per corner, 9 per
    // triangle) and the vertex alpha of each corner (blend pieces only).
    public sealed record Piece(int Kind, (int First, int Second)? Pair, double[] Tris, byte[] Alpha);
    // One side of a road or terrain item, or a prefab node: quads rows x cols, index row * cols + col, each naming a main
    // and a blend brush material and the blend opacity (0-15).
    public sealed record Side(float Size, int Rows, int Cols, int[] Materials, int[] Quads);
    // Fills of the cells no prefab face covers, in order: a road band (polygon, always asphalt) or one side's quads.
    public abstract record Fill;
    public sealed record Band(double[] Xs, double[] Ys) : Fill;
    public sealed record Quads(double[] Xs, double[] Ys, Side Side, double Inner, int Sign) : Fill;
    public sealed record Input(string Model, double X0, double Y0, double X1, double Y1, List<Piece> Pieces, List<Fill> Fills);

    public sealed record Result(string Model, List<Polygon> Surfaces, List<Polygon> Overhead, byte[] Label, int Nx, int Ny, double X0, double Y0);
    public sealed record Polygon(int Kind, List<(double X, double Y)> Outer, List<List<(double X, double Y)>> Holes, double Area);

    // Values the extraction writes as float32 rounded to 3 decimals and the classification reads back as decimals.
    static double D(float f) => double.Parse(f.ToString("R", CultureInfo.InvariantCulture), CultureInfo.InvariantCulture);
    static double D3(float f) => D(MathF.Round(f, 3));

    // The archives (game files) and tables the extraction reads; one per World, on its own readers.
    public sealed class Source : IDisposable
    {
        readonly World world;
        readonly List<IHashFsReader> readers = new();
        readonly AssetLoader fs;
        readonly Dictionary<string, string[]> textures = new();
        readonly Dictionary<string, int> terrainKinds = new();
        readonly Dictionary<string, Model?> models = new();
        Map? indexed;
        Dictionary<(int, int), List<TruckLib.ScsMap.Terrain>> terrains = new();
        const float Cell = 64;
        const int ModelCache = 400;

        public Source(World world, string game)
        {
            this.world = world;
            var dlcFiles = Directory.GetFiles(game, "dlc_*.scs").Order(StringComparer.Ordinal).ToArray();
            var opens = dlcFiles.Select(file => Task.Run(() =>
            {
                try {return (IHashFsReader?)HashFsReader.Open(file);}
                catch (Exception ex) {Console.Error.WriteLine($"{Path.GetFileName(file)}: {ex.Message}");return null;}
            })).ToArray();
            string[] baseNames = ["def.scs", "base_map.scs", "base_share.scs", "base.scs"];
            var baseOpens = baseNames.Select(name => Task.Run(() => (IHashFsReader)HashFsReader.Open(Path.Combine(game, name)))).ToArray();
            foreach (var open in opens)
            {
                if (open.GetAwaiter().GetResult() is not {} reader) continue;
                if (new[] {"/map/europe", "/def/world", "/prefab2", "/prefab", "/material", "/model2", "/model"}.Any(reader.DirectoryExists)) readers.Add(reader);
                else reader.Dispose();
            }
            foreach (var open in baseOpens) readers.Add(open.GetAwaiter().GetResult());
            fs = new AssetLoader(readers.ToArray());
            // Terrain quad materials are tokens naming terrain_mat.<token> units (the .mat path and the editor name).
            foreach (var file in fs.GetFiles("/def/world/").Where(f => Path.GetFileName(f).StartsWith("terrain_material") && f.EndsWith(".sii")).Order(StringComparer.Ordinal))
            foreach (var unit in SiiFile.Open(file, fs).Units)
            {
                string path = unit.Attributes.TryGetValue("path", out var p) ? ((string)p.ToString()).Trim('"') : "";
                string name = unit.Attributes.TryGetValue("name", out var n) ? ((string)n.ToString()).Trim('"') : "";
                terrainKinds[unit.Name.Replace("terrain_mat.", "")] = Classify(path.Length > 0 ? Textures(path) : [], name + " " + path);
            }
        }
        public void Dispose() {foreach (var r in readers) r.Dispose();}

        // .mat files are SII-like text naming textures by "source" (effect format) or "texture" (legacy format), absolute
        // or relative to the .mat folder; the shader is the "effect" or legacy "material" unit name.
        public string[] Textures(string mat)
        {
            if (textures.TryGetValue(mat, out var cached)) return cached;
            string[] found;
            try
            {
                var text = fs.ReadAllText(mat);
                var dir = mat[..(mat.LastIndexOf('/') + 1)];
                found = Regex.Matches(text, "\"([^\"]+\\.(?:tobj|dds))\"").Select(m => m.Groups[1].Value)
                    .Select(t => t.StartsWith('/') ? t : dir + t).Distinct().ToArray();
                var effect = Regex.Match(text, "(?:effect|material)\\s*:\\s*\"([^\"]+)\"");
                if (effect.Success) found = [.. found, "effect:" + effect.Groups[1].Value];
            }
            catch (Exception ex) {found = [$"<unreadable: {ex.Message}>"];}
            return textures[mat] = found;
        }
        public int TerrainKind(string token) => terrainKinds.GetValueOrDefault(token, Other);

        Model? LoadModel(string path)
        {
            if (models.TryGetValue(path, out var cached)) return cached;
            if (models.Count >= ModelCache) models.Clear();
            Model? model = null;
            try {model = Model.Open(path, fs);}
            catch (Exception ex) {Console.Error.WriteLine($"model {path}: {ex.Message}");}
            return models[path] = model;
        }

        sealed record Placed(Prefab Item, PrefabView View, Model Model, string ModelPath, int Look, bool[] Visible)
        {
            public (Vector3 Lo, Vector3 Hi) WorldBox()
            {
                var b = Model.BoundingBox;
                var corners = new[] {b.Start.X, b.End.X}.SelectMany(x => new[] {b.Start.Z, b.End.Z}.Select(z => View.ToWorld(new Vector3(x, 0, z)))).ToList();
                return (new(corners.Min(c => c.X), 0, corners.Min(c => c.Z)), new(corners.Max(c => c.X), 0, corners.Max(c => c.Z)));
            }
        }
        Placed? Place(Prefab p)
        {
            try
            {
                if (PrefabView.Of(world, p, curves: false) is not {} view || world.ModelPath(p) is not {} path || LoadModel(path) is not {} model) return null;
                int look = Math.Max(0, model.Looks.FindIndex(l => l.Name.ToString() == p.Look.ToString()));
                // A variant holds a list of attributes per part; with one "visible" attribute per part it says which parts
                // the variant draws. Any other layout draws every part.
                var visible = Enumerable.Repeat(true, model.Parts.Count).ToArray();
                var variant = model.Variants.FirstOrDefault(v => v.Name.ToString() == p.Variant.ToString()) ?? model.Variants.FirstOrDefault();
                if (variant is not null && model.Parts.Count > 0 && variant.Attributes.Count > 0 && variant.Attributes.Count % model.Parts.Count == 0)
                {
                    int per = variant.Attributes.Count / model.Parts.Count;
                    int slot = Enumerable.Range(0, per).FirstOrDefault(k => variant.Attributes[k].Tag.ToString() == "visible", -1);
                    if (slot >= 0) for (int i = 0; i < model.Parts.Count; ++i) visible[i] = variant.Attributes[i * per + slot].Value != 0;
                }
                return new(p, view, model, path, look, visible);
            }
            catch (Exception ex) {Console.Error.WriteLine($"prefab {p.Uid:x16} {p.Model}: {ex.Message}");return null;}
        }

        IEnumerable<TruckLib.ScsMap.Terrain> TerrainsNear(float xLo, float zLo, float xHi, float zHi)
        {
            if (!ReferenceEquals(indexed, world.Map))
            {
                terrains = new();
                foreach (var t in world.Map.MapItems.Values.OfType<TruckLib.ScsMap.Terrain>())
                    foreach (var k in Enumerable.Range(0, 41).Select(k => t.InterpolateCurve(k / 40f).Position).Select(v => ((int)MathF.Floor(v.X / Cell), (int)MathF.Floor(v.Z / Cell))).Distinct())
                    {if (!terrains.TryGetValue(k, out var list)) terrains[k] = list = new();list.Add(t);}
                indexed = world.Map;
            }
            var seen = new HashSet<ulong>();
            for (int cx = (int)MathF.Floor(xLo / Cell); cx <= (int)MathF.Floor(xHi / Cell); ++cx)
            for (int cz = (int)MathF.Floor(zLo / Cell); cz <= (int)MathF.Floor(zHi / Cell); ++cz)
                if (terrains.TryGetValue((cx, cz), out var list)) foreach (var t in list) if (seen.Add(t.Uid)) yield return t;
        }

        static Side? SideOf(EdgeTerrain? t, Func<string, int> material)
        {
            if (t?.QuadData is not {} q) return null;
            return new(t.Size, q.Rows, q.Cols, q.BrushMaterials.Select(m => material(m.Name.ToString())).ToArray(),
                q.Quads.SelectMany(x => new[] {(int)x.MainMaterial, (int)x.BlendMaterial, (int)x.Opacity}).ToArray());
        }
        static (double[] Xs, double[] Ys) Flat(IEnumerable<Vector3> points)
        {
            var list = points.ToList();
            return (list.Select(v => D3(v.X)).ToArray(), list.Select(v => D3(-v.Z)).ToArray());
        }
        // Road paved half widths (left, right): AI lanes are 4.5 m apart on both sides of road_offset.
        (double Left, double Right) RoadHalfWidths(Road r)
        {
            if (!world.Looks.TryGetValue("road." + r.RoadType, out var look)) return (4.5, 4.5);
            double off = (double)D(look.Offset);
            int nl = look.Left.Count(s => s.Trim().Length > 0), nr = look.Right.Count(s => s.Trim().Length > 0);
            if (nl > 0 && nr > 0) return (off + 4.5 * nl, off + 4.5 * nr);
            int n = nl > 0 ? nl : nr;
            return (4.5 * n / 2 + Math.Max(off, 0), 4.5 * n / 2 - Math.Min(off, 0));
        }

        // The input for the area of target (its model box plus the margin); null when the target has no usable model.
        public Input? Gather(Prefab target, float margin = MarginM)
        {
            var main = Place(target);
            if (main is null) return null;
            var (lo, hi) = main.WorldBox();
            lo -= new Vector3(margin, 0, margin);hi += new Vector3(margin, 0, margin);
            bool InWindow(Vector3 v) => v.X >= lo.X && v.X <= hi.X && v.Z >= lo.Z && v.Z <= hi.Z;
            bool Near(Vector3 v, float extra) => v.X >= lo.X - extra && v.X <= hi.X + extra && v.Z >= lo.Z - extra && v.Z <= hi.Z + extra;
            var pieces = new List<Piece>();
            var fills = new List<Fill>();
            var centre = (lo + hi) / 2;
            float reach = Vector2.Distance(new(lo.X, lo.Z), new(hi.X, hi.Z)) / 2 + 300 + Cell;
            var placed = new List<Placed>();
            foreach (var p in world.Index.Prefabs(centre, reach).Where(p => p.Nodes.Any(n => Near(n.Position, 300))).OrderBy(p => p.Uid != target.Uid).ThenBy(p => p.Uid))
            {
                var pl = p.Uid == target.Uid ? main : Place(p);
                if (pl is null) continue;
                var (plo, phi) = pl.WorldBox();
                if (phi.X < lo.X || plo.X > hi.X || phi.Z < lo.Z || plo.Z > hi.Z) continue;
                placed.Add(pl);
                var materials = pl.Model.Looks[pl.Look].Materials;
                for (int pi = 0; pi < pl.Model.Parts.Count; ++pi)
                {
                    var part = pl.Model.Parts[pi];
                    // Parts named coll* are collision meshes drawn with a placeholder material; the game does not render them.
                    if (!pl.Visible[pi] || part.Name.ToString().StartsWith("coll", StringComparison.OrdinalIgnoreCase)) continue;
                    foreach (var piece in part.Pieces)
                    {
                        string mat = piece.Material < materials.Count ? materials[(int)piece.Material] : $"<material {piece.Material}>";
                        var world3 = piece.Vertices.Select(v => pl.View.ToWorld(v.Position)).ToArray();
                        var tris = new List<double>();var alpha = new List<byte>();
                        foreach (var t in piece.Triangles)
                        {
                            Vector3 a = world3[t.A], b = world3[t.B], c = world3[t.C];
                            var n = Vector3.Cross(b - a, c - a);
                            float len = n.Length();
                            // Winding is not used: a ground face may be stored either way round.
                            if (len < 1e-6f || MathF.Abs(n.Y) / len < .6f || !InWindow((a + b + c) / 3)) continue;
                            foreach (var v in new[] {a, b, c}) {tris.Add(D3(v.X));tris.Add(D3(-v.Z));tris.Add(D3(v.Y));}
                            foreach (var i in new[] {t.A, t.B, t.C}) alpha.Add(piece.Vertices[i].Color.A);
                        }
                        if (tris.Count == 0) continue;
                        var tex = Textures(mat);
                        var pair = BlendKinds(tex);
                        pieces.Add(new(Classify(tex, mat), pair, tris.ToArray(), pair is null ? [] : alpha.ToArray()));
                    }
                }
            }
            // Roads by uid, then terrain items, then the edge terrain of the placed prefabs' nodes.
            var roads = new SortedDictionary<ulong, Road>();
            for (float x = lo.X; ; x = Math.Min(x + Cell, hi.X))
            {
                for (float z = lo.Z; ; z = Math.Min(z + Cell, hi.Z)) {foreach (var r in world.Index.Roads(new(x, 0, z))) roads.TryAdd(r.Uid, r);if (z >= hi.Z) break;}
                if (x >= hi.X) break;
            }
            foreach (var r in roads.Values)
            {
                var pts = Enumerable.Range(0, 41).Select(k => r.InterpolateCurve(k / 40f).Position).ToList();
                if (!pts.Any(InWindow)) continue;
                var (xs, ys) = Flat(pts);
                var (hl, hr) = RoadHalfWidths(r);
                if (OffsetBand(xs, ys, hl, hr) is {} band) fills.Add(band);
                if (SideOf(r.Left.Terrain, TerrainKind) is {} left) fills.Add(new Quads(xs, ys, left, hl, +1));
                if (SideOf(r.Right.Terrain, TerrainKind) is {} right) fills.Add(new Quads(xs, ys, right, hr, -1));
            }
            foreach (var t in TerrainsNear(lo.X - 60, lo.Z - 60, hi.X + 60, hi.Z + 60).OrderBy(t => t.Uid))
            {
                var pts = Enumerable.Range(0, 41).Select(k => t.InterpolateCurve(k / 40f).Position).ToList();
                if (!pts.Any(v => Near(v, 60))) continue;
                var (xs, ys) = Flat(pts);
                if (SideOf(t.Left.Terrain, TerrainKind) is {} left) fills.Add(new Quads(xs, ys, left, 0, +1));
                if (SideOf(t.Right.Terrain, TerrainKind) is {} right) fills.Add(new Quads(xs, ys, right, 0, -1));
            }
            foreach (var pl in placed)
            {
                var item = pl.Item;int count = item.Nodes.Count;
                double cx = item.Nodes.Average(n => D3(n.Position.X)), cy = item.Nodes.Average(n => D3(-n.Position.Z));
                for (int i = 0; i < count; ++i)
                {
                    var ppd = pl.View.D.Nodes[(i + item.Origin) % count];
                    if (ppd.TerrainPoints.Count == 0) continue;
                    var (xs, ys) = Flat(ppd.TerrainPoints.OrderBy(kv => kv.Key).First().Value.Select(tp => pl.View.ToWorld(tp.Position)));
                    if (xs.Length < 2 || SideOf(item.PrefabNodes[i].Terrain, TerrainKind) is not {} side) continue;
                    // The side of the node's edge away from the prefab's node centre.
                    double dx = xs[^1] - xs[0], dy = ys[^1] - ys[0];
                    double mx = (xs[0] + xs[^1]) / 2, my = (ys[0] + ys[^1]) / 2;
                    fills.Add(new Quads(xs, ys, side, 0, -dy * (mx - cx) + dx * (my - cy) > 0 ? +1 : -1));
                }
            }
            return new(main.ModelPath, D(lo.X), D(-hi.Z), D(hi.X), D(-lo.Z), pieces, fills);
        }
    }

    // ---- classification on the cell grid ----

    sealed class Grid(double x0, double y0, double x1, double y1, double cell)
    {
        public readonly double X0 = x0, Y0 = y0, Cell = cell;
        public readonly int Nx = (int)Math.Ceiling((x1 - x0) / cell), Ny = (int)Math.Ceiling((y1 - y0) / cell);
        public double Cx(int i) => X0 + (i + .5) * Cell;
        public double Cy(int j) => Y0 + (j + .5) * Cell;
        (int, int, int, int)? Box(double minX, double maxX, double minY, double maxY)
        {
            int i0 = Math.Max(0, (int)Math.Floor((minX - X0) / Cell)), i1 = Math.Min(Nx, (int)Math.Floor((maxX - X0) / Cell) + 1);
            int j0 = Math.Max(0, (int)Math.Floor((minY - Y0) / Cell)), j1 = Math.Min(Ny, (int)Math.Floor((maxY - Y0) / Cell) + 1);
            return i0 >= i1 || j0 >= j1 ? null : (i0, i1, j0, j1);
        }
        // Cells whose centre lies in the triangle: cell index, z there and the barycentric weights.
        public void Triangle(ReadOnlySpan<double> t, Action<int, double, double, double, double> cell)
        {
            double ax = t[0], ay = t[1], az = t[2], bx = t[3], by = t[4], bz = t[5], cx = t[6], cy = t[7], cz = t[8];
            if (Box(Math.Min(ax, Math.Min(bx, cx)), Math.Max(ax, Math.Max(bx, cx)), Math.Min(ay, Math.Min(by, cy)), Math.Max(ay, Math.Max(by, cy))) is not var (i0, i1, j0, j1)) return;
            double det = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy);
            if (Math.Abs(det) < 1e-9) return;
            for (int j = j0; j < j1; ++j)
            {
                double y = Cy(j);
                for (int i = i0; i < i1; ++i)
                {
                    double x = Cx(i);
                    double l1 = ((by - cy) * (x - cx) + (cx - bx) * (y - cy)) / det;
                    double l2 = ((cy - ay) * (x - cx) + (ax - cx) * (y - cy)) / det;
                    double l3 = 1 - l1 - l2;
                    if (l1 >= -1e-6 && l2 >= -1e-6 && l3 >= -1e-6) cell(j * Nx + i, l1 * az + l2 * bz + l3 * cz, l1, l2, l3);
                }
            }
        }
        // Cells whose centre lies in the polygon (even-odd).
        public void Polygon(IReadOnlyList<double> xs, IReadOnlyList<double> ys, Action<int> cell)
        {
            int n = xs.Count;
            if (n < 3 || Box(xs.Min(), xs.Max(), ys.Min(), ys.Max()) is not var (i0, i1, j0, j1)) return;
            var crossings = new List<double>();
            for (int j = j0; j < j1; ++j)
            {
                double y = Cy(j);
                crossings.Clear();
                for (int a = 0, b = n - 1; a < n; b = a++)
                    if ((ys[a] > y) != (ys[b] > y)) crossings.Add(xs[a] + (y - ys[a]) * (xs[b] - xs[a]) / (ys[b] - ys[a]));
                if (crossings.Count < 2) continue;
                crossings.Sort();
                for (int k = 0; k + 1 < crossings.Count; k += 2)
                {
                    // Centres with x strictly between the two crossings.
                    int from = Math.Max(i0, (int)Math.Ceiling((crossings[k] - X0) / Cell - .5)), to = Math.Min(i1 - 1, (int)Math.Floor((crossings[k + 1] - X0) / Cell - .5));
                    for (int i = from; i <= to; ++i) {double x = Cx(i);if (x > crossings[k] && x < crossings[k + 1]) cell(j * Nx + i);}
                }
            }
        }
    }

    // Polygon of a centreline widened left m to its left and right m to its right.
    static Band? OffsetBand(double[] xs, double[] ys, double left, double right)
    {
        int n = xs.Length;
        if (n < 2) return null;
        var (nx, ny) = Normals(xs, ys, 0);
        var bx = new double[2 * n];var by = new double[2 * n];
        for (int i = 0; i < n; ++i)
        {
            bx[i] = xs[i] + nx[i] * left;by[i] = ys[i] + ny[i] * left;
            bx[2 * n - 1 - i] = xs[i] - nx[i] * right;by[2 * n - 1 - i] = ys[i] - ny[i] * right;
        }
        return new(bx, by);
    }
    // Left unit normals of a polyline from central differences (one-sided at the ends); a zero step keeps length 1
    // (floor 0) or floor (minimum length).
    static (double[] X, double[] Y) Normals(double[] xs, double[] ys, double floor)
    {
        int n = xs.Length;
        var nx = new double[n];var ny = new double[n];
        for (int i = 0; i < n; ++i)
        {
            double dx, dy;
            if (i == 0) {dx = xs[1] - xs[0];dy = ys[1] - ys[0];}
            else if (i == n - 1) {dx = xs[n - 1] - xs[n - 2];dy = ys[n - 1] - ys[n - 2];}
            else {dx = (xs[i + 1] - xs[i - 1]) / 2;dy = (ys[i + 1] - ys[i - 1]) / 2;}
            double len = Math.Sqrt(dx * dx + dy * dy);
            len = floor > 0 ? Math.Max(len, floor) : len == 0 ? 1 : len;
            dx /= len;dy /= len;
            nx[i] = -dy;ny[i] = dx;
        }
        return (nx, ny);
    }
    // Points every step m along a polyline, from its start.
    static (double[] X, double[] Y) Resample(double[] xs, double[] ys, double step)
    {
        int n = xs.Length;
        if (n < 2) return (xs, ys);
        var s = new double[n];
        for (int i = 1; i < n; ++i) s[i] = s[i - 1] + Math.Sqrt((xs[i] - xs[i - 1]) * (xs[i] - xs[i - 1]) + (ys[i] - ys[i - 1]) * (ys[i] - ys[i - 1]));
        int m = (int)Math.Ceiling((s[^1] + 1e-9) / step);
        var rx = new double[m];var ry = new double[m];
        for (int q = 0, a = 0; q < m; ++q)
        {
            double t = q * step;
            while (a + 1 < n && s[a + 1] <= t) ++a;
            if (a >= n - 1) {rx[q] = xs[^1];ry[q] = ys[^1];continue;}
            double u = (t - s[a]) / (s[a + 1] - s[a]);
            rx[q] = xs[a] + u * (xs[a + 1] - xs[a]);ry[q] = ys[a] + u * (ys[a + 1] - ys[a]);
        }
        return (rx, ry);
    }
    // Outer distances of terrain quad rows: the map editor's row width sequence when it gives rows rows for size,
    // otherwise equal rows (both layouts occur in the map data).
    static double[] RowEdges(double size, int rows)
    {
        int[] seq = [1, 1, 1, 2, 6, 6, 10, 10, 10, 20, 40, 50, 50, 50, 100];
        var edges = new List<double> {0};double total = 0;
        for (int k = 0; total < size; ++k) {total += seq[Math.Min(k, seq.Length - 1)];edges.Add(Math.Min(total, size));}
        return edges.Count - 1 == rows ? edges.ToArray() : Enumerable.Range(0, rows + 1).Select(i => size * i / rows).ToArray();
    }
    // Paints one side's quads into fill where it is still empty. Row 0 touches the item edge inner m from the centreline;
    // columns split the centreline evenly; sign +1 is the item's left.
    static void PaintQuads(Grid g, byte[] fill, Quads q)
    {
        var side = q.Side;
        if (side.Rows == 0 || side.Cols == 0 || side.Size <= 0 || side.Quads.Length != 3 * side.Rows * side.Cols) return;
        var (px, py) = Resample(q.Xs, q.Ys, .5);
        int n = px.Length;
        if (n < 2) return;
        var edges = RowEdges(D(side.Size), side.Rows);
        var s = new double[n];
        for (int i = 1; i < n; ++i) s[i] = s[i - 1] + Math.Sqrt((px[i] - px[i - 1]) * (px[i] - px[i - 1]) + (py[i] - py[i - 1]) * (py[i] - py[i - 1]));
        var (nx, ny) = Normals(px, py, 1e-9);
        for (int r = 0; r < side.Rows; ++r)
        for (int c = 0; c < side.Cols; ++c)
        {
            int k = r * side.Cols + c;
            int main = side.Quads[3 * k], blend = side.Quads[3 * k + 1], opacity = side.Quads[3 * k + 2];
            int idx = opacity >= 8 ? blend : main;
            if (idx >= side.Materials.Length) continue;
            int kind = side.Materials[idx];
            if (kind == Transparent) continue;
            double from = s[^1] * c / side.Cols - 1e-6, to = s[^1] * (c + 1) / side.Cols + 1e-6;
            var sel = Enumerable.Range(0, n).Where(i => s[i] >= from && s[i] <= to).ToList();
            if (sel.Count < 2) continue;
            double near = q.Inner + edges[r], far = q.Inner + edges[r + 1];
            var xs = new double[2 * sel.Count];var ys = new double[2 * sel.Count];
            for (int m = 0; m < sel.Count; ++m)
            {
                int i = sel[m];
                xs[m] = px[i] + nx[i] * q.Sign * near;ys[m] = py[i] + ny[i] * q.Sign * near;
                xs[2 * sel.Count - 1 - m] = px[i] + nx[i] * q.Sign * far;ys[2 * sel.Count - 1 - m] = py[i] + ny[i] * q.Sign * far;
            }
            var hits = new List<int>();
            g.Polygon(xs, ys, hits.Add);
            foreach (var cell in hits) if (fill[cell] == 0) fill[cell] = (byte)kind;
        }
    }

    public static Result Compute(Input input, double cell = CellM)
    {
        var g = new Grid(input.X0, input.Y0, input.X1, input.Y1, cell);
        int nx = g.Nx, ny = g.Ny, size = nx * ny;
        var ground = new double[size];Array.Fill(ground, double.NaN);
        foreach (var p in input.Pieces)
        {
            if (!(IsGround(p.Kind) || p.Pair is {} pr && (IsGround(pr.First) || IsGround(pr.Second)))) continue;
            for (int t = 0; t < p.Tris.Length; t += 9)
                g.Triangle(p.Tris.AsSpan(t, 9), (k, z, _, _, _) => {if (double.IsNaN(ground[k]) || z < ground[k]) ground[k] = z;});
        }
        var floor = FillNearest(ground, nx, ny);
        var known = floor.Where(v => !double.IsNaN(v)).ToArray();
        if (known.Length == 0) Array.Fill(floor, 0);
        else
        {
            Array.Sort(known);
            double median = known.Length % 2 == 1 ? known[known.Length / 2] : (known[known.Length / 2 - 1] + known[known.Length / 2]) / 2;
            for (int k = 0; k < size; ++k) if (double.IsNaN(floor[k])) floor[k] = median;
        }

        var top = new double[size];Array.Fill(top, double.NegativeInfinity);
        var label = new byte[size];var raised = new bool[size];var solid = new bool[size];
        foreach (var p in input.Pieces)
        {
            if (p.Kind == Transparent) continue;
            for (int t = 0, tri = 0; t < p.Tris.Length; t += 9, ++tri)
            {
                int at = tri;
                g.Triangle(p.Tris.AsSpan(t, 9), (k, z, l1, l2, l3) =>
                {
                    int kind = p.Kind;
                    if (p.Pair is {} pair)
                    {
                        double w = l1 * p.Alpha[3 * at] + l2 * p.Alpha[3 * at + 1] + l3 * p.Alpha[3 * at + 2];
                        kind = w < 128 ? pair.First : pair.Second;
                    }
                    double level = z - floor[k];
                    if (level > RaisedM)
                    {
                        if (level <= OverheadM) solid[k] = true;
                        else raised[k] = true;
                        return;
                    }
                    if (z > top[k]) {top[k] = z;label[k] = (byte)kind;}
                });
            }
        }
        for (int k = 0; k < size; ++k) if (solid[k] || label[k] == 0 && raised[k]) label[k] = Structure;

        // Raised paved faces next to a lower floor: curbs and kerbed islands.
        var z0 = new double[size];
        for (int k = 0; k < size; ++k) z0[k] = label[k] > 0 ? top[k] : double.PositiveInfinity;
        var local = MinFilter(z0, nx, ny, (int)Math.Round(CurbWindowM / cell));
        for (int k = 0; k < size; ++k)
        {
            double rise = double.IsFinite(top[k]) && double.IsFinite(local[k]) ? top[k] - local[k] : 0;
            if (IsPaved(label[k]) && rise > CurbM && rise <= RaisedM) label[k] = Curb;
        }
        // Overhead faces (roofs, canopies) do not change the ground kind; they are a mask of their own.
        var overhead = new byte[size];
        for (int k = 0; k < size; ++k) if (raised[k] && label[k] > 0) overhead[k] = 1;

        // Cells no prefab face covers: road bands, then the terrain quads.
        var fill = new byte[size];
        foreach (var f in input.Fills)
        {
            if (f is Band b) g.Polygon(b.Xs, b.Ys, k => fill[k] = Asphalt);
            else if (f is Quads q) PaintQuads(g, fill, q);
        }
        for (int k = 0; k < size; ++k) if (label[k] == 0) label[k] = fill[k];
        label = Despeckle(label, nx, ny);
        return new(input.Model, Polygons(label, nx, ny, g, Kinds.Length), Polygons(overhead, nx, ny, g, 2), label, nx, ny, g.X0, g.Y0);
    }

    // NaN cells take the mean of their known 4-neighbours (the grid wraps at its edges), repeated: the ground height
    // under buildings.
    static double[] FillNearest(double[] a, int nx, int ny)
    {
        a = (double[])a.Clone();
        var frontier = new List<int>();var mark = new int[a.Length];int stamp = 1;
        int Up(int k) => k >= nx ? k - nx : k + (ny - 1) * nx;
        int Down(int k) => k < (ny - 1) * nx ? k + nx : k - (ny - 1) * nx;
        int Left(int k) => k % nx > 0 ? k - 1 : k + nx - 1;
        int Right(int k) => k % nx < nx - 1 ? k + 1 : k - nx + 1;
        for (int k = 0; k < a.Length; ++k)
            if (double.IsNaN(a[k]) && (!double.IsNaN(a[Up(k)]) || !double.IsNaN(a[Down(k)]) || !double.IsNaN(a[Left(k)]) || !double.IsNaN(a[Right(k)]))) frontier.Add(k);
        var values = new List<double>();
        for (int iteration = 0; iteration < FillIterations && frontier.Count > 0; ++iteration)
        {
            values.Clear();
            foreach (var k in frontier)
            {
                double sum = 0;int count = 0;
                foreach (var nb in new[] {Up(k), Down(k), Left(k), Right(k)}) if (!double.IsNaN(a[nb])) {sum += a[nb];++count;}
                values.Add(sum / count);
            }
            for (int m = 0; m < frontier.Count; ++m) a[frontier[m]] = values[m];
            ++stamp;
            var next = new List<int>();
            foreach (var k in frontier)
                foreach (var nb in new[] {Up(k), Down(k), Left(k), Right(k)})
                    if (double.IsNaN(a[nb]) && mark[nb] != stamp) {mark[nb] = stamp;next.Add(nb);}
            frontier = next;
        }
        return a;
    }
    // Minimum over the square of radius cells around each cell (cells beyond the grid count as infinite).
    static double[] MinFilter(double[] a, int nx, int ny, int radius)
    {
        var rows = new double[a.Length];
        for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i)
        {
            double m = double.PositiveInfinity;
            for (int d = Math.Max(0, j - radius); d <= Math.Min(ny - 1, j + radius); ++d) m = Math.Min(m, a[d * nx + i]);
            rows[j * nx + i] = m;
        }
        var result = new double[a.Length];
        for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i)
        {
            double m = double.PositiveInfinity;
            for (int d = Math.Max(0, i - radius); d <= Math.Min(nx - 1, i + radius); ++d) m = Math.Min(m, rows[j * nx + d]);
            result[j * nx + i] = m;
        }
        return result;
    }
    // A cell that at most one of its 8 neighbours shares takes the kind 6 or more of them share (faces of two materials at
    // nearly the same height alternate cell by cell). Cells beyond the grid repeat the edge.
    static byte[] Despeckle(byte[] label, int nx, int ny)
    {
        var result = (byte[])label.Clone();
        Span<int> counts = stackalloc int[Kinds.Length];
        for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i)
        {
            counts.Clear();
            for (int dj = -1; dj <= 1; ++dj)
            for (int di = -1; di <= 1; ++di)
            {
                if (dj == 0 && di == 0) continue;
                int jj = Math.Clamp(j + dj, 0, ny - 1), ii = Math.Clamp(i + di, 0, nx - 1);
                counts[label[jj * nx + ii]]++;
            }
            int best = 0;
            for (int k = 1; k < counts.Length; ++k) if (counts[k] > counts[best]) best = k;
            if (counts[label[j * nx + i]] <= 1 && counts[best] >= 6) result[j * nx + i] = (byte)best;
        }
        return result;
    }

    // ---- polygons ----

    // Rings of the cells of each value 1..values-1: one outer ring (counter-clockwise) per 4-connected region and its
    // holes (clockwise), traced along the cell edges, simplified (Douglas-Peucker, 0.6 cell) and without rings under 1 m².
    static List<Polygon> Polygons(byte[] label, int nx, int ny, Grid g, int values)
    {
        var result = new List<Polygon>();
        var component = new int[label.Length];
        for (int value = 1; value < values; ++value)
        {
            int count = 0;
            for (int k = 0; k < label.Length; ++k) if (label[k] == value) ++count;
            if (count * g.Cell * g.Cell < MinRingM2) continue;
            bool In(int i, int j) => i >= 0 && j >= 0 && i < nx && j < ny && label[j * nx + i] == value;
            // 4-connected regions in scan order.
            Array.Fill(component, -1);
            int regions = 0;
            var stack = new Stack<int>();
            for (int k = 0; k < label.Length; ++k)
            {
                if (label[k] != value || component[k] >= 0) continue;
                component[k] = regions;stack.Push(k);
                while (stack.Count > 0)
                {
                    int c = stack.Pop(), ci = c % nx, cj = c / nx;
                    foreach (var (di, dj) in new[] {(1, 0), (-1, 0), (0, 1), (0, -1)})
                        if (In(ci + di, cj + dj) && component[(cj + dj) * nx + ci + di] < 0) {component[(cj + dj) * nx + ci + di] = regions;stack.Push((cj + dj) * nx + ci + di);}
                }
                ++regions;
            }
            // Directed boundary edges with the region on the left, by their start vertex (vertex id j * (nx + 1) + i).
            int W = nx + 1;
            var edges = new List<(int From, int To, int Dir, int Cell)>();
            var outgoing = new Dictionary<int, List<int>>();
            void Edge(int fi, int fj, int ti, int tj, int dir, int cell)
            {
                int from = fj * W + fi;
                if (!outgoing.TryGetValue(from, out var list)) outgoing[from] = list = new(2);
                list.Add(edges.Count);
                edges.Add((from, tj * W + ti, dir, cell));
            }
            for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i)
            {
                if (label[j * nx + i] != value) continue;
                int cell = j * nx + i;
                // Directions: 0 +x, 1 +y, 2 -x, 3 -y.
                if (!In(i, j - 1)) Edge(i, j, i + 1, j, 0, cell);
                if (!In(i + 1, j)) Edge(i + 1, j, i + 1, j + 1, 1, cell);
                if (!In(i, j + 1)) Edge(i + 1, j + 1, i, j + 1, 2, cell);
                if (!In(i - 1, j)) Edge(i, j + 1, i, j, 3, cell);
            }
            var rings = new List<(int Region, List<(double X, double Y)> Ring)>();
            var used = new bool[edges.Count];
            for (int e0 = 0; e0 < edges.Count; ++e0)
            {
                if (used[e0]) continue;
                int region = component[edges[e0].Cell];
                var vertices = new List<int>();var dirs = new List<int>();
                for (int e = e0; ;)
                {
                    used[e] = true;
                    vertices.Add(edges[e].From);dirs.Add(edges[e].Dir);
                    int dir = edges[e].Dir;
                    // Where two cells of the value touch only at a corner the left turn keeps to the cell of this ring.
                    int next = -1;
                    foreach (var turn in new[] {1, 0, 3})
                    {
                        foreach (var c in outgoing[edges[e].To])
                            if ((!used[c] || c == e0) && edges[c].Dir == (dir + turn) % 4) {next = c;break;}
                        if (next >= 0) break;
                    }
                    if (next < 0 || next == e0) break;
                    e = next;
                }
                // The midpoints of the boundary edges (where the level 0.5 between two cell centres lies), without those
                // inside a straight run.
                var ring = new List<(double, double)>();
                int length = vertices.Count;
                for (int m = 0; m < length; ++m)
                {
                    if (dirs[m] == dirs[(m + length - 1) % length] && dirs[m] == dirs[(m + 1) % length]) continue;
                    double x = g.X0 + vertices[m] % W * g.Cell, y = g.Y0 + vertices[m] / W * g.Cell;
                    var (dx, dy) = dirs[m] switch {0 => (1, 0), 1 => (0, 1), 2 => (-1, 0), _ => (0, -1)};
                    ring.Add((x + dx * g.Cell / 2, y + dy * g.Cell / 2));
                }
                rings.Add((region, ring));
            }
            foreach (var group in rings.GroupBy(r => r.Region).OrderBy(x => x.Key))
            {
                List<(double X, double Y)>? outer = null;var holes = new List<List<(double X, double Y)>>();
                foreach (var (_, ring) in group)
                {
                    var simple = Simplify(ring, .6 * g.Cell);
                    if (simple.Count < 3) continue;
                    if (SignedArea(ring) > 0) outer = simple;
                    else if (Math.Abs(SignedArea(simple)) >= MinRingM2) holes.Add(simple);
                }
                if (outer is null || Math.Abs(SignedArea(outer)) < MinRingM2) continue;
                result.Add(new(value, outer, holes, Math.Abs(SignedArea(outer)) - holes.Sum(h => Math.Abs(SignedArea(h)))));
            }
        }
        return result;
    }
    static double SignedArea(List<(double X, double Y)> r)
    {
        double twice = 0;
        for (int i = 0, j = r.Count - 1; i < r.Count; j = i++) twice += r[j].X * r[i].Y - r[i].X * r[j].Y;
        return twice / 2;
    }
    // A ring split in two halves, each simplified with Douglas-Peucker.
    static List<(double X, double Y)> Simplify(List<(double X, double Y)> ring, double tol)
    {
        if (ring.Count < 4) return ring;
        int k = ring.Count / 2;
        var a = DouglasPeucker(ring.GetRange(0, k + 1), tol);
        var b = DouglasPeucker([.. ring.GetRange(k, ring.Count - k), ring[0]], tol);
        return [.. a.Take(a.Count - 1), .. b.Take(b.Count - 1)];
    }
    static List<(double X, double Y)> DouglasPeucker(List<(double X, double Y)> pts, double tol)
    {
        if (pts.Count < 4) return pts;
        var (a, b) = (pts[0], pts[^1]);
        double abx = b.X - a.X, aby = b.Y - a.Y, length = Math.Sqrt(abx * abx + aby * aby);
        int worst = 0;double far = -1;
        for (int i = 0; i < pts.Count; ++i)
        {
            double d = length < 1e-9 ? Math.Sqrt((pts[i].X - a.X) * (pts[i].X - a.X) + (pts[i].Y - a.Y) * (pts[i].Y - a.Y))
                : Math.Abs(abx * (pts[i].Y - a.Y) - aby * (pts[i].X - a.X)) / length;
            if (d > far) {far = d;worst = i;}
        }
        if (far <= tol) return [a, b];
        var left = DouglasPeucker(pts.GetRange(0, worst + 1), tol);
        var right = DouglasPeucker(pts.GetRange(worst, pts.Count - worst), tol);
        return [.. left.Take(left.Count - 1), .. right];
    }

    // ---- C6 fields ----

    // ,"surfaces":[...],"surface_overhead":[...],"surface_source":{...} (to go before the closing brace of a yard file).
    public static string Fields(Result r)
    {
        using var stream = new MemoryStream();
        using (var w = new Utf8JsonWriter(stream))
        {
            void Ring(List<(double X, double Y)> ring)
            {
                w.WriteStartArray();
                foreach (var (x, y) in ring) {w.WriteStartArray();w.WriteNumberValue(Math.Round(x, 2));w.WriteNumberValue(Math.Round(y, 2));w.WriteEndArray();}
                w.WriteEndArray();
            }
            void List(List<Polygon> polygons, bool kind)
            {
                w.WriteStartArray();
                foreach (var p in polygons)
                {
                    w.WriteStartObject();
                    if (kind) w.WriteString("kind", Written(p.Kind));
                    w.WritePropertyName("outer");Ring(p.Outer);
                    w.WritePropertyName("holes");w.WriteStartArray();foreach (var h in p.Holes) Ring(h);w.WriteEndArray();
                    w.WriteNumber("area_m2", Math.Round(p.Area, 1));
                    w.WriteEndObject();
                }
                w.WriteEndArray();
            }
            w.WriteStartObject();
            w.WritePropertyName("surfaces");List(r.Surfaces, true);
            w.WritePropertyName("surface_overhead");List(r.Overhead, false);
            w.WritePropertyName("surface_source");
            w.WriteStartObject();w.WriteString("model", r.Model);w.WriteNumber("cell_m", CellM);w.WriteString("rules", Rules);w.WriteString("blend", Blend);w.WriteEndObject();
            w.WriteEndObject();
        }
        var text = Encoding.UTF8.GetString(stream.ToArray());
        return "," + text[1..^1];
    }
    // A yard file's text with the fields added before its closing brace (null: unchanged).
    public static string With(string yardText, Result? r) => r is null || r.Surfaces.Count == 0 ? yardText : yardText[..^1] + Fields(r) + "}";

    // The written kind at a point: the last polygon whose outer ring holds it outside its holes; "none" without one.
    public static string KindAt(IEnumerable<Polygon> polygons, double x, double y) => new Sampler(polygons).KindAt(x, y);
    public sealed class Sampler(IEnumerable<Polygon> polygons)
    {
        readonly List<(Polygon P, List<YardExport.XY> Outer, List<List<YardExport.XY>> Holes, double X0, double Y0, double X1, double Y1)> list = polygons.Select(p =>
        {
            var outer = p.Outer.Select(q => new YardExport.XY(q.X, q.Y)).ToList();
            return (p, outer, p.Holes.Select(h => h.Select(q => new YardExport.XY(q.X, q.Y)).ToList()).ToList(), outer.Min(q => q.X), outer.Min(q => q.Y), outer.Max(q => q.X), outer.Max(q => q.Y));
        }).ToList();
        public string KindAt(double x, double y)
        {
            string kind = "none";
            var at = new YardExport.XY(x, y);
            foreach (var e in list)
                if (x >= e.X0 && x <= e.X1 && y >= e.Y0 && y <= e.Y1 && YardExport.Inside(e.Outer, at) && !e.Holes.Any(h => YardExport.Inside(h, at))) kind = Written(e.P.Kind);
            return kind;
        }
    }
    public static double RingArea(List<(double X, double Y)> ring) => SignedArea(ring);

    // ---- self test (synthetic input; expectations solved by hand) ----
    public static void SelfTest(Action<string, bool, string> check)
    {
        check("surface kinds from game texture names", Classify(["/material/road/asphalt_01.tobj"]) == Asphalt && Classify(["/material/terrain/grass_city_fr.tobj"]) == Grass
            && Classify(["/material/road/kerb_tile.tobj"]) == Curb && Classify(["/material/road/road_x.tobj"]) == Asphalt && Classify(["/model/a/b_tile.tobj"]) == Pavers
            && Classify(["/model/a/b.tobj", "effect:eut2.dif.spec.decal"]) == Transparent && Classify(["/model/a/b.tobj"]) == Other
            && Classify([], "grass city fr /material/terrain/x.mat") == Grass, "");
        check("surface blend: weight.weight shaders pair their first two diffuse textures",
            BlendKinds(["/material/terrain/grass.tobj", "/material/terrain/grass_nrm.tobj", "/material/terrain/dirt.tobj", "effect:eut2.dif.spec.weight.weight"]) == (Grass, Dirt)
            && BlendKinds(["/material/terrain/grass.tobj", "/material/terrain/dirt.tobj", "effect:eut2.dif.spec"]) is null
            && BlendKinds(["/material/terrain/grass.tobj", "/material/terrain/grass2.tobj", "effect:eut2.dif.spec.weight.weight"]) is null, "");
        // A 20 x 20 m asphalt floor at z 0 (window 0-20); a concrete island 5-7 m at z 0.2 (a curb: 0.08-0.4 m above the
        // floor around it); a box top 12-14 m at z 2 (structure); a roof 2-4 x 14-18 m at z 5 (overhead, floor stays
        // asphalt); grass 16-20 x 0-4 m at z 0.01; a blend piece 8-10 x 0-2 m at z 0.01, grass at alpha 0 on its left
        // half, dirt at alpha 255 on its right half.
        static double[] Square(double x0, double y0, double x1, double y1, double z) => [x0, y0, z, x1, y0, z, x1, y1, z, x0, y0, z, x1, y1, z, x0, y1, z];
        var pieces = new List<Piece>
        {
            new(Asphalt, null, Square(0, 0, 20, 20, 0), []), new(Concrete, null, Square(5, 5, 7, 7, .2), []), new(Other, null, Square(12, 12, 14, 14, 2), []),
            new(Other, null, Square(2, 14, 4, 18, 5), []), new(Grass, null, Square(16, 0, 20, 4, .01), []),
            new(Grass, (Grass, Dirt), [.. Square(8, 0, 9, 2, .01), .. Square(9, 0, 10, 2, .01)], [0, 0, 0, 0, 0, 0, 255, 255, 255, 255, 255, 255]),
        };
        var r = Compute(new("synthetic", 0, 0, 20, 20, pieces, []));
        double Area(string kind) => r.Surfaces.Where(p => Written(p.Kind) == kind).Sum(p => p.Area);
        string At(double x, double y) => KindAt(r.Surfaces, x, y);
        check("surface: curb island, structure box, grass corner, blend halves, asphalt under the roof",
            At(6, 6) == "curb" && At(13, 13) == "structure" && At(18, 2) == "grass" && At(8.5, 1) == "grass" && At(9.5, 1) == "dirt" && At(3, 16) == "asphalt" && At(10, 10) == "asphalt",
            $"{At(6, 6)} {At(13, 13)} {At(18, 2)} {At(8.5, 1)} {At(9.5, 1)} {At(3, 16)} {At(10, 10)}");
        // The rings may cut corners by the simplification tolerance (0.6 cell = 0.15 m) along their edges inside the window:
        // curb 8 m, structure 8 m, grass 8 + 5 m, dirt 5 m, asphalt 6 + 8 + 16 m.
        check("surface areas: curb 4, structure 4, grass 16 + 2, dirt 2, asphalt 372 m2, within 0.15 m times the inner edge length",
            Math.Abs(Area("curb") - 4) <= 1.2 && Math.Abs(Area("structure") - 4) <= 1.2 && Math.Abs(Area("grass") - 18) <= 1.95 && Math.Abs(Area("dirt") - 2) <= .75
            && Math.Abs(Area("asphalt") - 372) <= 4.5, string.Join(", ", Kinds.Skip(1).Select(k => $"{k} {Area(k):F2}")));
        var asphalt = r.Surfaces.Where(p => p.Kind == Asphalt).ToList();
        check("surface rings: outer counter-clockwise, holes (island, box) clockwise",
            asphalt.Count == 1 && RingArea(asphalt[0].Outer) > 0 && asphalt[0].Holes.Count == 2 && asphalt[0].Holes.All(h => RingArea(h) < 0),
            string.Join(" | ", asphalt.Select(p => $"outer {RingArea(p.Outer):F2}, holes {string.Join(" ", p.Holes.Select(h => RingArea(h).ToString("F2")))}")));
        check("surface overhead: the roof only, 8 m2", r.Overhead.Count == 1 && Math.Abs(r.Overhead[0].Area - 8) < .1 && KindAt(r.Overhead, 3, 16) != "none" && KindAt(r.Overhead, 13, 13) == "none",
            string.Join(", ", r.Overhead.Select(o => $"{o.Area:F2}")));
        // Road band and terrain quads: a centreline along y = 10 from x 0 to 20, 2 m each side; its left side 4 m of one row in
        // two columns, grass then dirt (materials by kind; quads main, blend, opacity).
        var side = new Side(4, 1, 2, [Grass, Dirt], [0, 0, 0, 1, 1, 0]);
        var fills = new List<Fill> {OffsetBand([0, 10, 20], [10, 10, 10], 2, 2)!, new Quads([0, 10, 20], [10, 10, 10], side, 2, +1)};
        var q = Compute(new("synthetic", 0, 0, 20, 20, [], fills));
        string Q(double x, double y) => KindAt(q.Surfaces, x, y);
        check("surface fills: road band asphalt, left quads grass then dirt, nothing on the right",
            Q(5, 9) == "asphalt" && Q(5, 11.5) == "asphalt" && Q(5, 14) == "grass" && Q(15, 14) == "dirt" && Q(15, 16.5) == "none" && Q(5, 6) == "none",
            $"{Q(5, 9)} {Q(5, 11.5)} {Q(5, 14)} {Q(15, 14)} {Q(15, 16.5)} {Q(5, 6)}");
    }
}
