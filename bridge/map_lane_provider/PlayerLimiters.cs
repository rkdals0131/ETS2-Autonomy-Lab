using System.Diagnostics;
using System.Numerics;
using System.Text.RegularExpressions;
using TruckLib.ScsMap;

// Roads the game closes to the player but not to AI traffic (P1-7, third drive 2026-12-01): a
// Buildings item of a scheme with player_limiter: true (/def/world/building_scheme*.sii; on
// 1.62.3.3 scheme18 "dead end", scheme29 "invisible wall", scheme30 "direction blocker") placed
// across the lane. The player's truck collides with it; AI vehicles drive through (the mini
// roundabout 40c8c804960f1f8b's south exit: the truck stopped dead there at 3.3 m/s while AI cars
// took that exit). Read per opened map: each such item's spline in pieces of at most 2 m, by 32 m
// cell (ROS plane). Both travel directions count as closed (README "셋째 주행의 경로 추종 실패":
// the map's direction blockers do not tell a legal side). A lane crosses a wall only within Reach of
// the wall's base height there: a motorway bridge passes over an invisible wall along the road below
// it (snap-a, 10.5 m). Items without collision are left out, and so are DLC-guarded ones (see Keep).
sealed class PlayerLimiters
{
    const float Cell = 32;
    public const float Reach = 4;     // m between the lane and the wall's base height
    public const float Beyond = 15;   // m past a prefab path's exit node that its check covers
    public readonly Map Map;
    public int Count => items.Count;
    public long Ms {get;}
    public readonly List<(ulong Uid, string Scheme, byte Guard, bool Collision)> items = new();
    readonly Dictionary<(int, int), List<int>> cells = new();
    readonly List<(Vector2 A, Vector2 B, float HeightA, float HeightB, int Item)> pieces = new();
    // Expose original segment endpoints so graph intersections can be checked independently.
    public IEnumerable<object> Segments(ulong uid) {
        foreach (var p in pieces) {
            var item = items[p.Item];
            if (item.Uid == uid)
                yield return new {item.Scheme, item.Guard, item.Collision,
                    a = new[] {p.A.X,p.A.Y,p.HeightA}, b = new[] {p.B.X,p.B.Y,p.HeightB}};
        }
    }
    static (int, int) Key(Vector2 p) => ((int)MathF.Floor(p.X / Cell), (int)MathF.Floor(p.Y / Cell));

    // The walls the game puts there for this player: collision on and no DLC guard. A DLC-guarded
    // item exists only with that DLC (TruckLib Lookup.DlcGuard); the guarded limiters on 1.62.3.3 lie
    // in or at map DLC areas, and none of them is needed to tell a closed road here (README).
    public static bool Keep(Buildings b) => b.Collision && b.DlcGuard == 0;

    // keep: which items of the schemes count; step: the piece length (m).
    public PlayerLimiters(Map map, IReadOnlyDictionary<string, string> schemes, Func<Buildings, bool>? keep = null, float step = 2)
    {
        var watch = Stopwatch.StartNew();
        Map = map;
        keep ??= Keep;
        if (schemes.Count == 0) return;
        foreach (var mapItem in map.MapItems.Values)
        {
            if (mapItem is not Buildings b || b.Node is null || b.ForwardNode is null || !schemes.TryGetValue(b.Name.ToString(), out var scheme) || !keep(b)) continue;
            items.Add((b.Uid, scheme, b.DlcGuard, b.Collision));
            int n = Math.Max(1, (int)Math.Ceiling(Math.Max(b.Length, Vector3.Distance(b.Node.Position, b.ForwardNode.Position)) / step));
            Vector3 At(float t) => t <= 0 ? b.Node.Position : t >= 1 ? b.ForwardNode.Position : b.InterpolateCurve(t).Position;
            var a3 = At(0);
            for (int i = 1; i <= n; ++i)
            {
                var next3 = At((float)i / n);
                var (a, next) = (Lane.Flat(a3), Lane.Flat(next3));
                pieces.Add((a, next, a3.Y, next3.Y, items.Count - 1));
                a3 = next3;
                var (x0, y0) = Key(Vector2.Min(a, next));var (x1, y1) = Key(Vector2.Max(a, next));
                for (int x = x0; x <= x1; ++x) for (int y = y0; y <= y1; ++y)
                {
                    if (!cells.TryGetValue((x, y), out var list)) cells[(x, y)] = list = new();
                    list.Add(pieces.Count - 1);
                }
            }
        }
        Ms = watch.ElapsedMilliseconds;
    }

    // The scheme names with player_limiter: true and their name fields ("dead end", ...).
    public static Dictionary<string, string> Schemes(World world)
    {
        var watch = Stopwatch.StartNew();
        var result = new Dictionary<string, string>();
        foreach (var (name, (title, body)) in SchemeUnits(world))
            if (Regex.IsMatch(body, @"\bplayer_limiter\s*:\s*true\b")) result[name] = title;
        MapLog.Error.WriteLine($"player limiters: {result.Count} building schemes ({string.Join(", ", result.Select(x => $"{x.Key} \"{x.Value}\""))}) in {watch.ElapsedMilliseconds} ms");
        return result;
    }
    // Every building scheme: unit name -> (name field, unit text).
    public static Dictionary<string, (string Name, string Body)> SchemeUnits(World world)
    {
        var result = new Dictionary<string, (string, string)>();
        foreach (var file in world.DefFiles("/def/world/").Where(f => Path.GetFileName(f).StartsWith("building_scheme") && (f.EndsWith(".sii") || f.EndsWith(".sui"))).Order(StringComparer.Ordinal))
        try
        {
            var text = Regex.Replace(world.DefText(file), @"(#|//)[^\n]*", "");
            foreach (Match unit in Regex.Matches(text, @"building_scheme\s*:\s*bld_scheme\.([\w.]+)\s*\{(.*?)\n\s*\}", RegexOptions.Singleline))
                result[unit.Groups[1].Value] = (Regex.Match(unit.Groups[2].Value, @"\bname\s*:\s*""([^""]*)""") is {Success: true} m ? m.Groups[1].Value : unit.Groups[1].Value, unit.Groups[2].Value);
        }
        catch (Exception ex) {MapLog.Error.WriteLine($"{file}: {ex.Message}");}
        return result;
    }

    // Every crossing of the polyline (SCS points) with a wall at its height, in order along the line:
    // the segment index i (line[i] -> line[i + 1]), the fraction along it and along the wall piece,
    // the point (ROS plane), the item and the piece's direction (node -> forward node, ROS plane).
    public List<(int Index, float T, Vector2 Point, int Item, Vector2 WallDir)> Crossings(IReadOnlyList<Vector3> line, bool firstOnly = false)
    {
        var found = new List<(int, float, Vector2, int, Vector2)>();
        if (pieces.Count == 0) return found;
        for (int i = 0; i + 1 < line.Count; ++i)
        {
            var p = Lane.Flat(line[i]);var q = Lane.Flat(line[i + 1]);
            if (p == q) continue;
            var (x0, y0) = Key(Vector2.Min(p, q));var (x1, y1) = Key(Vector2.Max(p, q));
            var here = new List<(float t, int piece)>();
            for (int x = x0; x <= x1; ++x) for (int y = y0; y <= y1; ++y)
            {
                if (!cells.TryGetValue((x, y), out var list)) continue;
                foreach (int k in list)
                {
                    var (a, b, ha, hb, _) = pieces[k];
                    if (Cross(p, q, a, b) is not (float t, float u)) continue;
                    float lane = line[i].Y + (line[i + 1].Y - line[i].Y) * t, wall = ha + (hb - ha) * u;
                    if (MathF.Abs(lane - wall) <= Reach) here.Add((t, k));
                }
            }
            foreach (var (t, k) in here.OrderBy(h => h.t).DistinctBy(h => pieces[h.piece].Item))
            {
                var piece = pieces[k];
                found.Add((i, t, p + (q - p) * t, piece.Item, piece.B - piece.A));
                if (firstOnly) return found;
            }
        }
        return found;
    }
    // The first crossing: segment index, fraction, point (ROS plane) and the wall; null when open.
    public (int Index, float T, Vector2 Point, ulong Uid, string Scheme)? FirstCrossing(IReadOnlyList<Vector3> line) =>
        Crossings(line, firstOnly: true) is [var c, ..] ? (c.Index, c.T, c.Point, items[c.Item].Uid, items[c.Item].Scheme) : null;
    // Segment p-q against a-b (ends included): the fractions along p-q and a-b, or null.
    static (float, float)? Cross(Vector2 p, Vector2 q, Vector2 a, Vector2 b)
    {
        var r = q - p;var s = b - a;
        float d = r.X * s.Y - r.Y * s.X;
        if (MathF.Abs(d) < 1e-9f) return null;   // parallel: a wall along the lane is not across it
        var ap = a - p;
        float t = (ap.X * s.Y - ap.Y * s.X) / d, u = (ap.X * r.Y - ap.Y * r.X) / d;
        return t is >= 0 and <= 1 && u is >= 0 and <= 1 ? (t, u) : null;
    }

    // A prefab path's points (SCS, about 1.5 m apart; the first curve from fromT), after `before` (the
    // lane end it continues) when given.
    public static List<Vector3> PathLine(PrefabView view, List<int> curves, float fromT = 0, Vector3? before = null)
    {
        var line = new List<Vector3>();
        if (before is Vector3 b) line.Add(b);
        for (int i = 0; i < curves.Count; ++i)
        {
            float t0 = i == 0 ? fromT : 0;
            int steps = Math.Max(1, (int)Math.Ceiling(view.D.NavCurves[curves[i]].Length * (1 - t0) / 1.5));
            for (int j = 0; j <= steps; ++j) line.Add(view.Point(curves[i], t0 + (1 - t0) * j / steps));
        }
        return line;
    }
    // The first check (before P1-7 review): straight on for Beyond m along the exit direction.
    public static List<Vector3> Straight(Vector3 end, Vector2 exitDir) => [end + new Vector3(exitDir.X, 0, -exitDir.Y) * Beyond];

    // The lane past a prefab path's end at exit node k, for Beyond m (SCS points after `end`): the
    // road's lane starting nearest the end (6 m), or the next prefab's entry curve nearest it (4.6 m),
    // as the walker goes on, through further items when shorter (Follow). A prefab without curves, no
    // item at all or one not loaded: straight on along the exit direction. P1-7 review: the first check
    // went straight on 15 m and so also met walls beside a sharp bend after the exit.
    public static List<Vector3> After(World world, Prefab prefab, PrefabView view, int k, Vector3 end, Vector2 exitDir, float length = Beyond) =>
        Follow(world, prefab.Nodes[view.MapIndex(k)], prefab.Uid, end, exitDir, length, 0);
    // The lane leaving node (item `from` behind it) at `end` for `left` m, through as many short roads and
    // prefabs as that takes (a 6 m road-end piece often sits between an exit and the road behind it).
    static List<Vector3> Follow(World world, INode node, ulong from, Vector3 end, Vector2 dir, float left, int depth)
    {
        var straight = new List<Vector3> {end + new Vector3(dir.X, 0, -dir.Y) * left};
        var next = node.ForwardItem?.Uid == from ? node.BackwardItem : node.BackwardItem?.Uid == from ? node.ForwardItem : null;
        if (left <= 0) return [];
        // Nothing beyond (a stub of the map's road net, often walled off a few metres on) or deep: straight on.
        if (next is null || depth > 6) return straight;
        var line = new List<Vector3>();
        if (next is Road road)
        {
            LaneGeometry g;
            try {g = world.Geometry(road);} catch (InvalidOperationException) {return straight;}
            bool increasing = road.Node.Uid == node.Uid;
            float t0 = increasing ? 0 : 1;
            var lanes = g.Lanes(increasing);
            if (lanes.Length == 0) return straight;
            int lane = lanes.MinBy(l => Vector2.Distance(Lane.Flat(Lane.Point(road, t0, g.Centers[l])), Lane.Flat(end)));
            if (Vector2.Distance(Lane.Flat(Lane.Point(road, t0, g.Centers[lane])), Lane.Flat(end)) > Lane.RankStepLimit) return straight;
            float span = Math.Min(1, left / Math.Max(road.Length, 1e-3f));
            int steps = Math.Max(1, (int)Math.Ceiling(Math.Min(left, road.Length) / 1.5));
            for (int i = 0; i <= steps; ++i) line.Add(Lane.Point(road, increasing ? span * i / steps : 1 - span * i / steps, g.Centers[lane]));
            if (road.Length < left && line.Count >= 2)
                line.AddRange(Follow(world, increasing ? road.ForwardNode : road.Node, road.Uid, line[^1], Vector2.Normalize(Lane.Flat(line[^1]) - Lane.Flat(line[^2])), left - road.Length, depth + 1));
            return line;
        }
        if (next is Prefab after)
        {
            if (PrefabView.Of(world, after) is not PrefabView v) return straight;
            int at = after.Nodes.FindIndex(x => x.Uid == node.Uid);
            if (at < 0) return straight;
            var inputs = v.D.Nodes[v.Ppd(at)].InputLines.Where(v.Valid).Distinct().ToList();
            if (inputs.Count == 0) return [];
            int c = inputs.MinBy(x => Vector2.Distance(Lane.Flat(v.Point(x, 0)), Lane.Flat(end)));
            if (Vector2.Distance(Lane.Flat(v.Point(c, 0)), Lane.Flat(end)) > Lane.MergeLimit) return straight;
            var exitOf = LaneGraph.ExitOf(v);
            for (int hop = 0; hop < 8 && left > 0 && c >= 0; ++hop)
            {
                float length = Math.Max(v.D.NavCurves[c].Length, 1e-3f), span = Math.Min(1, left / length);
                int steps = Math.Max(1, (int)Math.Ceiling(Math.Min(left, length) / 1.5));
                for (int i = line.Count == 0 ? 0 : 1; i <= steps; ++i) line.Add(v.Point(c, span * i / steps));
                left -= length;
                if (left <= 0) break;
                // Out of this prefab at the curve's node: on into the item there.
                if (exitOf.TryGetValue(c, out var k2)) {line.AddRange(Follow(world, after.Nodes[v.MapIndex(k2)], after.Uid, line[^1], v.Direction(c, 1), left, depth + 1));break;}
                c = v.D.NavCurves[c].NextLines.Where(v.Valid).DefaultIfEmpty(-1).First();
            }
            return line;
        }
        return straight;   // an item of a sector not loaded
    }
}
