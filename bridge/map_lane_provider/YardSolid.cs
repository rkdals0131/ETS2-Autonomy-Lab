using System.Numerics;
using TruckLib.ScsMap;

// What a truck hits in a yard (the yard file's solids, solids_movable) and the height of the floor it drives on.
// Floor: from the seeds (the spots, the prefab's nodes joined to a road, the entrance lanes: points a truck stands or
//   drives at) to the neighbouring cells as long as a level face goes on within StepM; the cells this does not reach take
//   the height of the reached ones around them. The lowest face near a cell is not the floor: under some yards runs a
//   terrain or a lower road.
// Solids: the cells with a face of a solid object (StaticMesh.cs) LowM to HighM above that floor, as boxes. movable: the
//   objects a hit moves. Hinges (doors and barrier arms the game moves) are left out.
static class YardSolid
{
    public const float LowM = .4f, HighM = 4, MarginM = 14;
    const double FloorCellM = .5, StepM = .25, SeedM = .6, HeightM = .05, SolidCellM = .25, FloorSampleM = .3, SolidSampleM = .2, PathM = 8;

    public readonly record struct Point(double X, double Y, double Z);
    public sealed record Input(double X0, double Y0, double X1, double Y1, StaticMesh.Mesh Mesh, List<Point> Seeds);
    public sealed record Result(Floor Floor, List<double[]> Solids, List<double[]> Movable);

    // The mesh of the window x0-x1, y0-y1 (ROS world) around the seeds' heights.
    public static Input? Gather(StaticItems items, GameModels game, double x0, double y0, double x1, double y1, List<Point> seeds)
    {
        if (seeds.Count == 0 || !(x1 > x0) || !(y1 > y0)) return null;
        double zLo = seeds.Min(s => s.Z), zHi = seeds.Max(s => s.Z);
        var path = new List<Vector3>();
        for (double x = x0; x < x1 + PathM; x += PathM) for (double y = y0; y < y1 + PathM; y += PathM)
            foreach (double z in new[] {zLo, zHi}) path.Add(new((float)x, (float)z, -(float)y));
        var lo = new Vector3((float)x0, 0, -(float)y1);var hi = new Vector3((float)x1, 0, -(float)y0);
        return new(x0, y0, x1, y1, StaticMesh.Collect(items.Near(lo, hi), path, (float)PathM, game), seeds);
    }

    public sealed class Floor
    {
        readonly double x0, y0;readonly int nx, ny;readonly double[] z;
        public readonly List<double[]> Reached;
        // The floor over the level faces: corners in metres from x0, y0 (the seeds in the world), heights in the world.
        public Floor(double x0, double y0, double x1, double y1, IEnumerable<(Vector3 A, Vector3 B, Vector3 C)> faces, IEnumerable<Point> seeds)
        {
            this.x0 = x0;this.y0 = y0;
            nx = (int)Math.Ceiling((x1 - x0) / FloorCellM) + 1;ny = (int)Math.Ceiling((y1 - y0) / FloorCellM) + 1;
            var heights = new HashSet<int>?[nx * ny];
            foreach (var (a, b, c) in faces)
            {
                var n = Vector3.Cross(b - a, c - a);
                if (MathF.Abs(n.Z) <= .9f * n.Length()) continue;
                Sample(a, b, c, FloorSampleM, p =>
                {
                    int k = Cell(p.X + x0, p.Y + y0);
                    if (k >= 0) (heights[k] ??= []).Add((int)Math.Round(p.Z / HeightM));
                });
            }
            z = new double[nx * ny];Array.Fill(z, double.NaN);
            var open = new Queue<int>();
            double? Nearest(int k, double at, double within)
            {
                double? best = null;
                foreach (int h in heights[k] ?? []) if (Math.Abs(h * HeightM - at) <= within && !(Math.Abs(h * HeightM - at) >= Math.Abs((best ?? double.MaxValue) - at))) best = h * HeightM;
                return best;
            }
            double sum = 0;int count = 0;
            foreach (var s in seeds)
            {
                sum += s.Z;++count;
                int k = Cell(s.X, s.Y);
                if (k < 0 || !double.IsNaN(z[k])) continue;
                z[k] = Nearest(k, s.Z, SeedM) ?? s.Z;
                open.Enqueue(k);
            }
            while (open.TryDequeue(out int k))
                foreach (int to in Around(k))
                    if (double.IsNaN(z[to]) && Nearest(to, z[k], StepM) is double h) {z[to] = h;open.Enqueue(to);}
            Reached = Boxes(z.Select(v => !double.IsNaN(v)).ToArray(), nx, ny, x0, y0, FloorCellM);
            // Outwards from the reached cells, a ring at a time.
            var ring = Enumerable.Range(0, z.Length).Where(k => double.IsNaN(z[k]) && Around(k).Any(to => !double.IsNaN(z[to]))).ToList();
            while (ring.Count > 0)
            {
                var filled = ring.Select(k => Around(k).Where(to => !double.IsNaN(z[to])).Average(to => z[to])).ToList();
                for (int i = 0; i < ring.Count; ++i) z[ring[i]] = filled[i];
                ring = ring.SelectMany(Around).Where(k => double.IsNaN(z[k])).Distinct().ToList();
            }
            for (int k = 0; k < z.Length; ++k) if (double.IsNaN(z[k])) z[k] = count > 0 ? sum / count : 0;
        }
        IEnumerable<int> Around(int k)
        {
            int i = k % nx, j = k / nx;
            if (i > 0) yield return k - 1;
            if (i + 1 < nx) yield return k + 1;
            if (j > 0) yield return k - nx;
            if (j + 1 < ny) yield return k + nx;
        }
        int Cell(double x, double y)
        {
            int i = (int)Math.Floor((x - x0) / FloorCellM), j = (int)Math.Floor((y - y0) / FloorCellM);
            return i >= 0 && j >= 0 && i < nx && j < ny ? j * nx + i : -1;
        }
        public double At(double x, double y) => z[Math.Clamp((int)Math.Floor((y - y0) / FloorCellM), 0, ny - 1) * nx + Math.Clamp((int)Math.Floor((x - x0) / FloorCellM), 0, nx - 1)];
    }

    // Points over a triangle at most step apart, its corners and edges among them.
    static void Sample(Vector3 a, Vector3 b, Vector3 c, double step, Action<Vector3> at)
    {
        int n = Math.Max(1, (int)Math.Ceiling(Math.Max((b - a).Length(), Math.Max((c - b).Length(), (a - c).Length())) / step));
        for (int i = 0; i <= n; ++i) for (int j = 0; i + j <= n; ++j) at(a + (b - a) * ((float)i / n) + (c - a) * ((float)j / n));
    }

    public static Result Compute(Input input)
    {
        // Metres from the window's corner; heights in the world.
        var tris = input.Mesh.Triangles;
        var origin = input.Mesh.Origin;
        double ox = origin.X - input.X0, oy = -origin.Z - input.Y0;
        double w = input.X1 - input.X0, h = input.Y1 - input.Y0;
        IEnumerable<(Vector3 A, Vector3 B, Vector3 C)> Faces(StaticMesh.Placed o)
        {
            for (int t = o.First; t < o.First + o.Count; ++t)
            {
                Vector3 At(int k) => new((float)(tris[9 * t + 3 * k] + ox), (float)(tris[9 * t + 3 * k + 1] + oy), tris[9 * t + 3 * k + 2] + origin.Y);
                var (a, b, c) = (At(0), At(1), At(2));
                var lo = Vector3.Min(a, Vector3.Min(b, c));var hi = Vector3.Max(a, Vector3.Max(b, c));
                if (hi.X > 0 && hi.Y > 0 && lo.X < w && lo.Y < h) yield return (a, b, c);
            }
        }
        var floor = new Floor(input.X0, input.Y0, input.X1, input.Y1, input.Mesh.Objects.Where(o => o.Layer == StaticMesh.Layer.Opaque).SelectMany(Faces), input.Seeds);
        int nx = (int)Math.Ceiling(w / SolidCellM), ny = (int)Math.Ceiling(h / SolidCellM);
        var solid = new bool[nx * ny];var movable = new bool[nx * ny];
        foreach (var o in input.Mesh.Objects.Where(o => o.Solid && o.Source != "hinge"))
        {
            var cells = o.Dynamic ? movable : solid;
            foreach (var (a, b, c) in Faces(o)) Sample(a, b, c, SolidSampleM, p =>
            {
                int i = (int)Math.Floor(p.X / SolidCellM), j = (int)Math.Floor(p.Y / SolidCellM);
                if (i < 0 || j < 0 || i >= nx || j >= ny || cells[j * nx + i]) return;
                double above = p.Z - floor.At(p.X + input.X0, p.Y + input.Y0);
                if (above > LowM && above < HighM) cells[j * nx + i] = true;
            });
        }
        for (int k = 0; k < solid.Length; ++k) movable[k] &= !solid[k];
        return new(floor, Boxes(solid, nx, ny, input.X0, input.Y0), Boxes(movable, nx, ny, input.X0, input.Y0));
    }

    // Cells as boxes [x0, y0, x1, y1]: the runs of a row, equal runs of following rows together.
    static List<double[]> Boxes(bool[] cells, int nx, int ny, double x0, double y0, double cell = SolidCellM)
    {
        var boxes = new List<double[]>();
        var open = new SortedDictionary<(int From, int To), int>();
        for (int j = 0; j <= ny; ++j)
        {
            var runs = new HashSet<(int, int)>();
            for (int i = 0; j < ny && i < nx; ++i)
            {
                if (!cells[j * nx + i]) continue;
                int from = i;
                while (i < nx && cells[j * nx + i]) ++i;
                runs.Add((from, i));
            }
            foreach (var k in open.Keys.Where(k => !runs.Contains(k)).ToList())
            {
                boxes.Add(new[] {x0 + k.From * cell, y0 + open[k] * cell, x0 + k.To * cell, y0 + j * cell}.Select(v => Math.Round(v, 3)).ToArray());
                open.Remove(k);
            }
            foreach (var k in runs) open.TryAdd(k, j);
        }
        return boxes;
    }
}
