using System.Numerics;
using System.Text.Json;

// The entry is on the actual traffic lane. A goal on the other carriageway must not end that lane.
sealed record ServiceApproach(SiteInfo Site, ulong Item, Vector2 Entry, Vector2 Forward, Vector2[] Spots)
{
    public static ILookup<ulong, ServiceApproach> Read(string game)
    {
        var result = new List<ServiceApproach>();
        string file = Path.Combine(ServiceClearance.Library(game), "index.json");
        if (!File.Exists(file)) return result.ToLookup(a => a.Item);
        using var data = JsonDocument.Parse(File.ReadAllBytes(file));
        static Vector2 Point(JsonElement q) => new(q.GetProperty("x").GetSingle(), q.GetProperty("y").GetSingle());
        foreach (var yard in data.RootElement.GetProperty("yards").EnumerateArray())
        {
            if (!yard.TryGetProperty("approach", out var entry) || entry.ValueKind != JsonValueKind.Object) continue;
            double yaw = entry.GetProperty("yaw").GetDouble();
            var site = new SiteInfo(yard.GetProperty("kind").GetString()!, Convert.ToUInt64(yard.GetProperty("prefab_uid").GetString(), 16), null, null, 0);
            result.Add(new(site, Convert.ToUInt64(entry.GetProperty("item").GetString(), 16), Point(entry),
                new((float)Math.Cos(yaw), (float)Math.Sin(yaw)), yard.GetProperty("spots").EnumerateArray().Select(Point).ToArray()));
        }
        return result.ToLookup(a => a.Item);
    }

    public bool Trim(List<Vector3> line, int from)
    {
        for (int i = from + 1; i < line.Count; ++i)
        {
            var a = Lane.Flat(line[i-1]);var step = Lane.Flat(line[i]) - a;
            if (Vector2.Dot(Forward, step) <= 0) continue;
            float t = Math.Clamp(Vector2.Dot(Entry - a, step) / step.LengthSquared(), 0, 1);
            if (Vector2.Distance(Entry, a + t * step) > World.LaneSpacing / 2) continue;
            if (t == 1 && i + 1 < line.Count) continue;
            if (t == 0 && i == from + 1 && Vector2.Dot(Entry - a, step) < 0) return false;
            line[i] = Vector3.Lerp(line[i-1], line[i], t);
            int end = t == 0 ? i : i + 1;
            line.RemoveRange(end, line.Count - end);
            return true;
        }
        return false;
    }
}
