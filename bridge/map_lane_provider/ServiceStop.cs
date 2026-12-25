using System.Numerics;
using TruckLib.ScsMap;
using XY = YardExport.XY;

// A service can share a prefab with a different service. The map item's position names the
// destination; a parking icon may be well away from the actual hud_parking trigger.
sealed record ServiceStop(string Kind, Vector3 Position, int Segment, Vector3 Point)
{
    public static bool Supports(string kind) => kind is "gas_station" or "parking" or "weigh_station";

    public static void Append(List<Vector3> line, PrefabView view, int curve, float start, bool first)
    {
        int steps = Math.Max(1, (int)Math.Ceiling(view.D.NavCurves[curve].Length * (1 - start) / 1.5));
        for (int j = first ? 0 : 1; j <= steps; ++j) line.Add(view.Point(curve, start + (1 - start) * j / steps));
    }

    public static ServiceStop? Choose(PrefabView view, IReadOnlyList<Service> services, Vector2 goal,
                                      IReadOnlyList<List<int>> paths, float fromT, out int selected)
    {
        selected = -1;
        if (services.Count == 0) return null;
        var targets = services.Select(s => (kind: Sites.ServiceKind(s.ServiceType), at: s.Node.Position))
            .Where(s => Supports(s.kind)).OrderBy(s => Vector2.DistanceSquared(goal, Lane.Flat(s.at))).ToList();
        if (targets.Count == 0) return null;
        string kind = targets[0].kind;
        var areas = kind == "parking" ? ParkingAreas(view) : [];
        var lines = paths.Select(path =>
        {
            var line = new List<Vector3>();
            for (int i = 0; i < path.Count; ++i) Append(line, view, path[i], i == 0 ? fromT : 0, i == 0);
            return line;
        }).ToList();
        foreach (var target in targets.Where(s => s.kind == kind))
        {
            ServiceStop? best = null;
            double distance = double.PositiveInfinity;
            for (int p = 0; p < lines.Count; ++p)
            {
                var line = lines[p];
                for (int i = 1; i < line.Count; ++i)
                {
                    var a = line[i-1];var step = line[i] - a;
                    if (step.LengthSquared() == 0) continue;
                    float t = Math.Clamp(Vector3.Dot(target.at - a, step) / step.LengthSquared(), 0, 1);
                    var point = a + t * step;
                    double gap = Vector3.Distance(point, target.at);
                    if (gap >= distance) continue;
                    if (areas.Count > 0 ? !areas.Any(poly => YardExport.Inside(poly, XY.Of(point))) : gap > World.LaneSpacing / 2) continue;
                    selected = p;distance = gap;best = new(kind, target.at, i, point);
                }
            }
            if (best is not null) return best;
        }
        return null;
    }

    static List<List<XY>> ParkingAreas(PrefabView view)
    {
        var points = view.D.TriggerPoints;
        var areas = new List<List<XY>>();
        var seen = new HashSet<int>();
        for (int i = 0; i < points.Count; ++i)
        {
            var first = points[i];
            if (first.Action.ToString() != "hud_parking" || first.SphereTrigger || seen.Contains(i)) continue;
            int k = i;
            var polygon = new List<XY>();
            while (k >= 0 && k < points.Count && seen.Add(k))
            {
                var p = points[k];
                polygon.Add(XY.Of(view.ToWorld(p.Position)));
                k = p.Neighbors.Select(n => (int)n).FirstOrDefault(n => !seen.Contains(n), -1);
                if (k < 0 && polygon.Count >= 3 && p.Neighbors.Any(n => n == i)) areas.Add(polygon);
            }
        }
        return areas;
    }
}
