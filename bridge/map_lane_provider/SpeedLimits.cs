using System.Globalization;
using System.Numerics;
using System.Text.Json;
using System.Text.RegularExpressions;
using TruckLib;
using TruckLib.ScsMap;

// Speed limits ahead and stop / give way signs (P2-8, README "제한속도와 정지 표지판").
//
// The definitions (SpeedRules):
// /def/world/traffic_rules*.sii: traffic_rule_data units (rule, num_params, str_params, additional_rules).
// /def/world/sign*.sii (and /def/sign*): sign_model units naming their traffic_rule.
// /def/world/traffic_lane*.sii: traffic_lane_data units with the speed_class of a lane type.
// /def/country/<name>.sui: country_data with country_id; /def/country/<name>/speed_limits*.sii:
//   country_speed_limit units per vehicle_speed_class (truck, car): per lane_speed_class limit, urban_limit, max_limit.
//
// The model, fitted to two recorded drives (README): a truck's limit is a posted limit (the last speed
// limit sign or curve rule on its lane, capped by the country's truck max_limit of the lane's speed class),
// else the country's truck default of the class (urban_limit in an urban area). A sign applies to the lane
// nearest to it whose traffic runs along its facing. An implicit reset (junction end, city and motorway start
// and end, lane join) clears a posted limit for all vehicles, not a truck-only one. Motorway and expressway
// start and end signs set the speed class until a road of another lane class.
sealed class SpeedRules
{
    // What a traffic rule (with its additional rules) does. Truck: km/h of a speed limit that applies to trucks
    // (0 ends a limit), null when it sets none; TruckOnly: that limit is for trucks only (limit_60_t). Car: the
    // limit for other vehicles. Reset: implicit reset (impl_reset). Lanes: "lane" rules as property:value
    // (urban_area:start, motorway:end, urban_area:area). NoPlayerLimit: the player's limit is off (company,
    // gas station and rest areas).
    public sealed record Effect(string Token, double? Truck, bool TruckOnly, double? Car, bool Reset, string[] Lanes, bool Stop, bool GiveWay, bool NoPlayerLimit)
    {
        public bool UrbanArea => Lanes.Contains("urban_area:area");
        public bool Speed => Truck is not null || Car is not null || Reset || NoPlayerLimit || Lanes.Any(l => l.StartsWith("urban_area:") || l.StartsWith("motorway:") || l.StartsWith("expressway:"));
        public bool HasLimit => Truck is not null || Car is not null;
        public string Describe() => $"{Token}{(Truck is double v ? $" truck {v}{(TruckOnly ? " only" : "")}" : "")}{(Car is double c ? $" car {c}" : "")}{(Reset ? " reset" : "")}{(Lanes.Length > 0 ? " " + string.Join(' ', Lanes) : "")}{(Stop ? " stop" : "")}{(GiveWay ? " give_way" : "")}{(NoPlayerLimit ? " no_player_limit" : "")}";
    }
    public sealed record ClassLimit(double Limit, double Urban, double Max);
    public sealed record Unit(string Kind, string Name, Dictionary<string, List<string>> Values);

    // The tables read from the definition files (World.SpeedTables keeps them in the definition cache).
    public sealed class Tables
    {
        public readonly Dictionary<string, Unit> Rules = new();                       // "limit_30" (without "traffic_rule.")
        public readonly Dictionary<string, string> Signs = new();                     // sign model token -> rule token
        public readonly Dictionary<string, string> LaneClasses = new();               // "traffic_lane.road.local" -> speed class
        public readonly Dictionary<int, string> Countries = new();                    // country_id -> name
        public readonly Dictionary<int, Dictionary<string, ClassLimit>> TruckLimits = new(), CarLimits = new();
        public static Tables Parse(World world)
        {
            var t = new Tables();
            foreach (var file in world.DefFiles("/def/world/").Where(f => Path.GetFileName(f).StartsWith("traffic_rule") && (f.EndsWith(".sii") || f.EndsWith(".sui"))).Order(StringComparer.Ordinal))
                foreach (var u in Units(world, file).Where(u => u.Kind == "traffic_rule_data")) t.Rules[Strip(u.Name, "traffic_rule.")] = u;
            foreach (var file in world.DefFiles("/def/world/").Where(f => Path.GetFileName(f).StartsWith("traffic_lane") && f.EndsWith(".sii")).Order(StringComparer.Ordinal))
                foreach (var u in Units(world, file).Where(u => u.Kind == "traffic_lane_data")) t.LaneClasses[u.Name] = First(u, "speed_class") ?? "local_road";
            var signFiles = new[] {"/def/", "/def/world/", "/def/sign/"}.SelectMany(dir => world.DefFiles(dir).Where(f => dir == "/def/sign/" || Path.GetFileName(f).StartsWith("sign"))).Distinct()
                .Where(f => f.EndsWith(".sii") || f.EndsWith(".sui")).Order(StringComparer.Ordinal).ToList();
            foreach (var file in signFiles)
                foreach (var u in Units(world, file).Where(u => u.Kind == "sign_model"))
                    if (First(u, "traffic_rule") is string rule && rule.Length > 0) t.Signs[Strip(u.Name, "sign.")] = Strip(rule, "traffic_rule.");
            foreach (var file in world.DefFiles("/def/country/").Where(f => f.EndsWith(".sui") || f.EndsWith(".sii")).Order(StringComparer.Ordinal))
                foreach (var u in Units(world, file).Where(u => u.Kind == "country_data"))
                    if (int.TryParse(First(u, "country_id"), NumberStyles.Integer, CultureInfo.InvariantCulture, out var id)) t.Countries[id] = Strip(u.Name, "country.data.");
            foreach (var (id, name) in t.Countries)
            {
                var truck = new Dictionary<string, ClassLimit>();var car = new Dictionary<string, ClassLimit>();
                foreach (var file in world.DefFiles($"/def/country/{name}/").Where(f => Path.GetFileName(f).StartsWith("speed_limit") && f.EndsWith(".sii")).Order(StringComparer.Ordinal))
                    foreach (var u in Units(world, file).Where(u => u.Kind == "country_speed_limit"))
                    {
                        var table = First(u, "vehicle_speed_class") switch {"truck" => truck, "car" => car, _ => null};
                        if (table is null) continue;
                        var classes = u.Values.GetValueOrDefault("lane_speed_class") ?? [];
                        double At(string key, int i) => u.Values.TryGetValue(key, out var l) && i < l.Count && double.TryParse(l[i], NumberStyles.Float, CultureInfo.InvariantCulture, out var v) ? v : 0;
                        for (int i = 0; i < classes.Count; ++i) table[classes[i]] = new(At("limit", i), At("urban_limit", i), At("max_limit", i));
                    }
                t.TruckLimits[id] = truck;t.CarLimits[id] = car;
            }
            return t;
        }
        public void Write(BinaryWriter w)
        {
            w.Write(Rules.Count);
            foreach (var (key, u) in Rules)
            {
                w.Write(key);w.Write(u.Kind);w.Write(u.Name);w.Write(u.Values.Count);
                foreach (var (name, values) in u.Values) {w.Write(name);DefCache.Strings(w, values);}
            }
            Pairs(w, Signs);Pairs(w, LaneClasses);
            w.Write(Countries.Count);foreach (var (id, name) in Countries) {w.Write(id);w.Write(name);}
            foreach (var limits in new[] {TruckLimits, CarLimits})
            {
                w.Write(limits.Count);
                foreach (var (id, table) in limits)
                {
                    w.Write(id);w.Write(table.Count);
                    foreach (var (cls, l) in table) {w.Write(cls);w.Write(l.Limit);w.Write(l.Urban);w.Write(l.Max);}
                }
            }
        }
        public static Tables Read(BinaryReader r)
        {
            var t = new Tables();
            for (int n = r.ReadInt32(), i = 0; i < n; ++i)
            {
                string key = r.ReadString(), kind = r.ReadString(), name = r.ReadString();
                var values = new Dictionary<string, List<string>>();
                for (int m = r.ReadInt32(), j = 0; j < m; ++j) values[r.ReadString()] = DefCache.Strings(r).ToList();
                t.Rules[key] = new(kind, name, values);
            }
            ReadPairs(r, t.Signs);ReadPairs(r, t.LaneClasses);
            for (int n = r.ReadInt32(), i = 0; i < n; ++i) t.Countries[r.ReadInt32()] = r.ReadString();
            foreach (var limits in new[] {t.TruckLimits, t.CarLimits})
                for (int n = r.ReadInt32(), i = 0; i < n; ++i)
                {
                    var table = limits[r.ReadInt32()] = new();
                    for (int m = r.ReadInt32(), j = 0; j < m; ++j) table[r.ReadString()] = new(r.ReadDouble(), r.ReadDouble(), r.ReadDouble());
                }
            return t;
        }
        static void Pairs(BinaryWriter w, Dictionary<string, string> map) {w.Write(map.Count);foreach (var (k, v) in map) {w.Write(k);w.Write(v);}}
        static void ReadPairs(BinaryReader r, Dictionary<string, string> map) {for (int n = r.ReadInt32(), i = 0; i < n; ++i) map[r.ReadString()] = r.ReadString();}
    }
    readonly Dictionary<string, Unit> rules;
    readonly Dictionary<string, string> signs, laneClasses;
    readonly Dictionary<int, string> countries;
    readonly Dictionary<int, Dictionary<string, ClassLimit>> truckLimits, carLimits;
    readonly Dictionary<string, Effect?> effects = new();
    public SpeedRules(World world)
    {
        var watch = System.Diagnostics.Stopwatch.StartNew();
        var tables = world.SpeedTables();
        (rules, signs, laneClasses, countries, truckLimits, carLimits) = (tables.Rules, tables.Signs, tables.LaneClasses, tables.Countries, tables.TruckLimits, tables.CarLimits);
        Console.Error.WriteLine($"speed rules: {rules.Count} traffic rules, {signs.Count} sign models with a rule, {laneClasses.Count} lane types, {countries.Count} countries ({truckLimits.Count(t => t.Value.Count > 0)} with truck limits) in {watch.ElapsedMilliseconds} ms");
    }
    static string Strip(string s, string prefix) => s.StartsWith(prefix) ? s[prefix.Length..] : s;
    static string? First(Unit u, string key) => u.Values.TryGetValue(key, out var l) && l.Count > 0 ? l[0] : null;
    // SII units by regex (the SII parser takes seconds for the sign files): kind : name { key: value / key[]: value }.
    static IEnumerable<Unit> Units(World world, string file)
    {
        string text;
        try {text = world.DefText(file);} catch (Exception ex) {Console.Error.WriteLine($"{file}: {ex.Message}");yield break;}
        foreach (Match m in Regex.Matches(text, @"(\w+)\s*:\s*([\w.]+)\s*\{(.*?)\n\s*\}", RegexOptions.Singleline))
        {
            var values = new Dictionary<string, List<string>>();
            foreach (var raw in m.Groups[3].Value.Split('\n'))
            {
                var kv = Regex.Match(Regex.Replace(raw, @"(#|//).*$", "").Trim(), @"^(\w+)(\[\d*\])?\s*:\s*(.*)$");
                if (!kv.Success) continue;
                if (!values.TryGetValue(kv.Groups[1].Value, out var list)) values[kv.Groups[1].Value] = list = new();
                list.Add(kv.Groups[3].Value.Trim().Trim('"'));
            }
            yield return new(m.Groups[1].Value, m.Groups[2].Value, values);
        }
    }
    public string? SignRule(string model) => signs.GetValueOrDefault(model);
    public Effect? Sign(string model) => SignRule(model) is string rule ? Of(rule) : null;
    public string LaneClass(string type) => laneClasses.GetValueOrDefault(type) ?? laneClasses.GetValueOrDefault("traffic_lane.default") ?? "local_road";
    public string Country(int id) => countries.GetValueOrDefault(id, $"#{id}");
    public ClassLimit? Truck(int country, string speedClass) => truckLimits.TryGetValue(country, out var t) && t.TryGetValue(speedClass, out var c) ? c : null;
    public ClassLimit? Car(int country, string speedClass) => carLimits.TryGetValue(country, out var t) && t.TryGetValue(speedClass, out var c) ? c : null;
    public IReadOnlyDictionary<int, string> Countries => countries;
    // The effect of a rule token (null for an unknown token or one that does nothing here).
    public Effect? Of(string token)
    {
        if (token.Length == 0) return null;
        if (effects.TryGetValue(token, out var cached)) return cached;
        double? general = null, truckOnly = null, others = null;bool reset = false, stop = false, giveWay = false, noPlayer = false;
        var lanes = new List<string>();
        var seen = new HashSet<string>();
        void Visit(string name)
        {
            if (!seen.Add(name) || !rules.TryGetValue(name, out var u)) return;
            if (name.StartsWith("give_way")) giveWay = true;
            string kind = First(u, "rule") ?? "";
            var num = (u.Values.GetValueOrDefault("num_params") ?? []).Select(v => double.TryParse(v, NumberStyles.Float, CultureInfo.InvariantCulture, out var d) ? d : 0).ToList();
            var str = u.Values.GetValueOrDefault("str_params") ?? [];
            if (kind == "speed_limit")
            {
                double v = num.Count > 0 ? num[0] : 0;
                bool exclude = num.Count > 1 && num[1] == 1, trucks = str.Any(s => s.StartsWith("truck"));
                if (str.Contains("implicit")) reset = true;
                else if (str.Count == 0) general = v;
                else if (trucks && !exclude) truckOnly = v;       // limit_60_t: for trucks only
                else if (trucks && exclude) others = v;           // limit_80_60: for all but trucks
                else if (exclude) general = v;                    // for all but some other types
            }
            else if (kind == "lane" && str.Count >= 2) lanes.Add($"{str[0]}:{str[1]}");
            else if (kind == "stop" && !str.Contains("tram")) stop = true;
            else if (kind == "property" && num.Count > 0 && num[0] == 30) noPlayer = true;   // no_pl_limit: "No player speed limit"
            foreach (var a in u.Values.GetValueOrDefault("additional_rules") ?? []) Visit(Strip(a, "traffic_rule."));
        }
        Visit(token);
        var e = new Effect(token, truckOnly ?? general, truckOnly is not null, others ?? general, reset, lanes.ToArray(), stop, giveWay, noPlayer);
        return effects[token] = e.Speed || e.Stop || e.GiveWay ? e : null;
    }
}

// A lane file speed_limit event: where the truck's limit changes along the path, the new limit (km/h; 0 none,
// null unknown), where the new value comes from (sign, rule: a curve or traffic area rule, default: the
// country's limit for the lane class), whether it differs from a car's, and the rule token that changed it.
sealed record SpeedEvent(double S, double? Kmh, string Source, bool Truck, string? Rule)
{
    public object Json() => new {type = "speed_limit", s = Math.Round(S, 2), limit_mps = Kmh is double k ? Math.Round(k / 3.6, 2) : (double?)null, source = Source, truck = Truck, rule = Rule};
}

// A lane file road event: where the road's lane speed class (local_road, expressway, motorway, ...; a motorway or
// expressway start sign sets it) or its urban flag changes along the path.
sealed record RoadEvent(double S, string Class, bool Urban)
{
    public object Json() => new {type = "road", s = Math.Round(S, 2), road_class = Class, urban = Urban};
}

// What the path meets: "road" (a road piece starts: its country and lane speed class), "sign" (a sign item's
// rule on the path's lane), "curve" (a navigation curve's TrafficRule), "area_enter" / "area_leave" (a traffic area).
sealed record SpeedNote(string Kind, string? Token, SpeedRules.Effect? Effect, int Country = 0, string? Class = null, ulong Uid = 0);

// Sign items with a speed, stop or give way rule and traffic areas with an urban, limit or no-player-limit rule
// of one opened map, by 64 m cell (World.SpeedIndex rebuilds it when the map reopens).
sealed class SpeedIndex
{
    public sealed record SignRule(ulong Uid, Vector3 Position, Vector2 Facing, SpeedRules.Effect Effect);
    public sealed record AreaRule(ulong Uid, Vector2[] Polygon, Vector2 Min, Vector2 Max, SpeedRules.Effect Effect);
    const float Cell = 64;
    public readonly Map Map;
    readonly Dictionary<(int, int), List<SignRule>> signs = new();
    readonly Dictionary<(int, int), List<AreaRule>> areas = new();
    static (int, int) Key(Vector2 p) => ((int)MathF.Floor(p.X / Cell), (int)MathF.Floor(p.Y / Cell));
    public SpeedIndex(World world, Map map)
    {
        Map = map;
        var rules = world.SpeedRules;
        foreach (var item in map.MapItems.Values)
            try
            {
                if (item is Sign sign && sign.Node is Node node)
                {
                    if (rules.Sign(sign.Model.ToString()) is not {} e) continue;
                    var at = Lane.Flat(node.Position);
                    if (!signs.TryGetValue(Key(at), out var list)) signs[Key(at)] = list = new();
                    list.Add(new(sign.Uid, node.Position, Lane.Flat(Vector3.Transform(-Vector3.UnitZ, node.Rotation)), e));
                }
                else if (item is TrafficArea area && area.Nodes.Count >= 3)
                {
                    if (rules.Of(area.Rule.ToString()) is not {} e || !(e.UrbanArea || e.Truck is > 0 || e.NoPlayerLimit)) continue;
                    var poly = area.Nodes.Select(n => Lane.Flat(n.Position)).ToArray();
                    var rule = new AreaRule(area.Uid, poly, new(poly.Min(p => p.X), poly.Min(p => p.Y)), new(poly.Max(p => p.X), poly.Max(p => p.Y)), e);
                    var (x0, y0) = Key(rule.Min);var (x1, y1) = Key(rule.Max);
                    for (int x = x0; x <= x1; ++x) for (int y = y0; y <= y1; ++y) {if (!areas.TryGetValue((x, y), out var list)) areas[(x, y)] = list = new();list.Add(rule);}
                }
            }
            catch (Exception ex) when (ex is NullReferenceException or InvalidCastException) {}   // a node in a sector not loaded
    }
    // Signs in and around the cells of the points.
    public IEnumerable<SignRule> Signs(IEnumerable<Vector2> points)
    {
        var cells = new HashSet<(int, int)>();
        foreach (var p in points) {var (x, y) = Key(p);for (int dx = -1; dx <= 1; ++dx) for (int dy = -1; dy <= 1; ++dy) cells.Add((x + dx, y + dy));}
        foreach (var c in cells) if (signs.TryGetValue(c, out var list)) foreach (var s in list) yield return s;
    }
    public IEnumerable<AreaRule> AreasAt(Vector2 p) => areas.TryGetValue(Key(p), out var list)
        ? list.Where(a => p.X >= a.Min.X && p.X <= a.Max.X && p.Y >= a.Min.Y && p.Y <= a.Max.Y && SpeedLimits.Inside(a.Polygon, p)) : [];
}

// The speed limit state along a path (README "제한속도와 정지 표지판"): country and lane speed class, the
// motorway/expressway class set by a sign, urban, the traffic areas the path is in, and the posted limit.
sealed class SpeedState
{
    public int Country;
    public string LaneClass = "local_road";
    string? overrideClass, overrideBase;   // set by a motorway/expressway start or end sign, until a road of another lane class
    public bool Urban;
    public readonly Dictionary<ulong, SpeedRules.Effect> Areas = new();
    public (double Value, bool TruckOnly, string Source, string Token)? Posted;
    public double? CarPosted;
    public string Class => overrideClass ?? LaneClass;
    public SpeedState Clone()
    {
        var c = new SpeedState {Country = Country, LaneClass = LaneClass, overrideClass = overrideClass, overrideBase = overrideBase, Urban = Urban, Posted = Posted, CarPosted = CarPosted};
        foreach (var (k, v) in Areas) c.Areas[k] = v;
        return c;
    }
    public void Apply(SpeedNote note)
    {
        switch (note.Kind)
        {
            case "road":
                if (note.Country != 0) Country = note.Country;
                if (note.Class is string c) {if (overrideClass is not null && c != overrideBase) overrideClass = null;LaneClass = c;}
                break;
            // Urban: the latest of entering an urban area, a city start or end sign, and leaving the last urban area
            // the path is in (leaving one of two overlapping areas after a city end sign keeps it rural).
            case "area_enter":
                Areas[note.Uid] = note.Effect!;
                if (note.Effect!.UrbanArea) Urban = true;
                break;
            case "area_leave":
                Areas.Remove(note.Uid);
                if (note.Effect!.UrbanArea && !Areas.Values.Any(a => a.UrbanArea)) Urban = false;
                break;
            case "sign" or "curve":
                var e = note.Effect!;
                // An implicit reset ends a limit for all vehicles; a truck-only limit stays (README).
                if (e.Reset) {if (Posted is {TruckOnly: false}) Posted = null;CarPosted = null;}
                foreach (var l in e.Lanes)
                    switch (l)
                    {
                        case "urban_area:start": Urban = true;break;
                        case "urban_area:end": Urban = false;break;
                        case "motorway:start": overrideClass = "motorway";overrideBase = LaneClass;break;
                        case "expressway:start": overrideClass = "expressway";overrideBase = LaneClass;break;
                        case "motorway:end" or "expressway:end": overrideClass = "local_road";overrideBase = LaneClass;break;
                    }
                if (e.Truck is double t) Posted = t > 0 ? (t, e.TruckOnly, note.Kind == "sign" ? "sign" : "rule", e.Token) : null;
                if (e.Car is double v) CarPosted = v > 0 ? v : null;
                break;
        }
    }
    // The truck's and a car's limit (km/h, 0 none, null unknown: no country table), where the truck's comes
    // from (sign, rule, default) and the rule token behind it.
    public (double? Truck, double? Car, string Source, string? Token) Value(SpeedRules rules)
    {
        if (Areas.Values.FirstOrDefault(a => a.NoPlayerLimit) is {} free) return (0, 0, "rule", free.Token);
        if (Areas.Values.Where(a => a.Truck is > 0).MinBy(a => a.Truck) is {} area) return (area.Truck, area.Car ?? area.Truck, "rule", area.Token);
        var tt = rules.Truck(Country, Class);var ct = rules.Car(Country, Class);
        double? truck = Posted is {} p ? (tt is {Max: > 0} ? Math.Min(p.Value, tt.Max) : p.Value) : tt is null ? null : Urban ? tt.Urban : tt.Limit;
        double? car = CarPosted ?? (ct is null ? null : Urban ? ct.Urban : ct.Limit);
        return (truck, car, Posted?.Source ?? "default", Posted?.Token);
    }
    public string Describe(SpeedRules rules) => $"{rules.Country(Country)} {Class}{(overrideClass is null ? "" : " (sign)")}{(Urban ? " urban" : "")}{(Posted is {} p ? $" posted {p.Value}{(p.TruckOnly ? " truck" : "")} {p.Token}" : "")}{(Areas.Count > 0 ? " areas " + string.Join(',', Areas.Values.Select(a => a.Token)) : "")}";
}

// The speed notes of path pieces (the walker's points and the history before a path start).
static class SpeedNotes
{
    public const double SignReach = 12;    // m from a sign to the lane its rule applies to
    static readonly bool Debug = Environment.GetEnvironmentVariable("SPEED_DEBUG") == "1";   // signs near each piece and their lanes on stderr
    // Where p projects onto sink[a..b]: the index of the segment's first point and the offset along it, and the
    // arc length from sink[a]. Null before sink[a] (unless clampStart) or past sink[b] (unless clampEnd).
    public static (int Index, double Offset, double Along)? Project(List<Vector3> sink, int a, int b, Vector2 p, bool clampStart, bool clampEnd)
    {
        if (b <= a) return clampStart && clampEnd ? (a, 0, 0) : null;
        (int i, float u, double d) best = (a, 0, double.PositiveInfinity);
        for (int i = a; i < b; ++i)
        {
            var s0 = Lane.Flat(sink[i]);var ab = Lane.Flat(sink[i + 1]) - s0;float l2 = ab.LengthSquared();
            float u = l2 > 0 ? Vector2.Dot(p - s0, ab) / l2 : 0;
            double d = Vector2.Distance(p, s0 + Math.Clamp(u, 0, 1) * ab);
            if (d < best.d) best = (i, u, d);
        }
        if (best.i == a && best.u < 0 && !clampStart || best.i == b - 1 && best.u > 1 && !clampEnd) return null;
        double along = 0;
        for (int i = a; i < best.i; ++i) along += Vector2.Distance(Lane.Flat(sink[i]), Lane.Flat(sink[i + 1]));
        double offset = Math.Clamp(best.u, 0, 1) * Vector2.Distance(Lane.Flat(sink[best.i]), Lane.Flat(sink[best.i + 1]));
        return (best.i, offset, along + offset);
    }
    // The signs whose rule applies to the lane (road uid and lane index, or prefab uid and curve) along sink[a..b].
    static List<(SpeedIndex.SignRule Sign, (int Index, double Offset, double Along) At)> SignsOn(World world, ulong item, int lane, List<Vector3> sink, int a, int b, bool clampStart, bool clampEnd)
    {
        var result = new List<(SpeedIndex.SignRule, (int, double, double))>();
        var samples = new List<Vector2>();
        double walked = double.PositiveInfinity;
        for (int i = a; i <= b; ++i) {if (walked >= 16 || i == b) {samples.Add(Lane.Flat(sink[i]));walked = 0;} if (i < b) walked += Vector3.Distance(sink[i], sink[i + 1]);}
        foreach (var sign in world.SpeedIndex.Signs(samples).DistinctBy(s => s.Uid))
        {
            var at = world.Attach(sign);
            if (Debug && Vector2.Distance(Lane.Flat(sign.Position), Lane.Flat(sink[a])) < 300) Console.Error.WriteLine($"speed sign {sign.Uid:x} {sign.Effect.Token}: on {(at is {} x ? $"{x.Item:x}/{string.Join(',', x.Curves)} {x.Distance:F1} m" : "no lane")}, piece {item:x}/{lane}");
            if (at is {} on && on.Item == item && on.Curves.Contains(lane) && Project(sink, a, b, Lane.Flat(sign.Position), clampStart, clampEnd) is {} p) result.Add((sign, p));
        }
        // Signs at one place (a limit and an end of expressway on one pole): the resets and class changes before the limits.
        return result.OrderBy(x => Math.Round(x.Item2.Item3 * 2)).ThenBy(x => x.Item1.Effect.HasLimit ? 1 : 0).ThenBy(x => x.Item2.Item3).ToList();
    }
    static int CountryOf(Road road, bool increasing)
    {
        var (a, b) = increasing ? (road.Node.ForwardCountry, road.ForwardNode.BackwardCountry) : (road.ForwardNode.BackwardCountry, road.Node.ForwardCountry);
        return a != 0 ? a : b;
    }
    // A road piece of lane `lane` in sink[from..]: where it starts (country, lane class) and the signs on the lane.
    public static void Road(World world, Road road, int lane, bool increasing, List<Vector3> sink, int from, bool clampStart, bool clampEnd, List<(int, double, SpeedNote)> notes)
    {
        var g = world.Geometry(road);
        notes.Add((from, 0, new("road", null, null, CountryOf(road, increasing), world.SpeedRules.LaneClass(g.Types[lane]))));
        foreach (var (sign, at) in SignsOn(world, road.Uid, lane, sink, from, sink.Count - 1, clampStart, clampEnd))
            notes.Add((at.Index, at.Offset, new("sign", sign.Effect.Token, sign.Effect, Uid: sign.Uid)));
    }
    // Prefab curves (curveFirst: the sink index where curve i starts; the last ends at the sink's end): each
    // curve's TrafficRule where it starts (not the first when skipFirstRule) and the signs on it.
    public static void Curves(World world, PrefabView view, List<int> curves, int[] curveFirst, List<Vector3> sink, bool clampStart, bool clampEnd, bool skipFirstRule, List<(int, double, SpeedNote)> notes)
    {
        for (int i = 0; i < curves.Count; ++i)
        {
            int a = curveFirst[i], b = i + 1 < curves.Count ? curveFirst[i + 1] : sink.Count - 1;
            var curve = view.D.NavCurves[curves[i]];
            if (!(i == 0 && skipFirstRule) && world.SpeedRules.Of(curve.TrafficRule.ToString()) is {} rule && (rule.Speed || rule.Stop || rule.GiveWay))
                notes.Add((a, 0, new("curve", rule.Token, rule, Uid: view.Prefab.Uid)));
            foreach (var (sign, at) in SignsOn(world, view.Prefab.Uid, curves[i], sink, a, b, clampStart || i > 0, clampEnd || i + 1 < curves.Count))
                notes.Add((at.Index, at.Offset, new("sign", sign.Effect.Token, sign.Effect, Uid: sign.Uid)));
        }
    }
    // Stop and give way signs of a junction's approach inside the prefab: signs on curves that only traffic from
    // the path's entry lane uses (the entry node's entry curves starting within 1 m of the path's, and the curves
    // they reach that no other entry reaches). A sign standing past the point where the entry lane fans out into
    // its turns lies nearer to one turn's curve than to the path's.
    // A path starting inside the prefab (kIn -1): the entry curves that reach its start curve, when they all come
    // from one node.
    public static (bool Stop, bool GiveWay) Approach(World world, PrefabView view, int kIn, int start)
    {
        var d = view.D;int n = d.NavCurves.Count;
        bool In(int c) => c >= 0 && c < n;
        HashSet<int> Reach(IEnumerable<int> from)
        {
            var seen = new HashSet<int>();var stack = new Stack<int>(from);
            while (stack.Count > 0) {int x = stack.Pop();if (!seen.Add(x)) continue;foreach (var y in d.NavCurves[x].NextLines.Where(In)) stack.Push(y);}
            return seen;
        }
        var entries = Enumerable.Range(0, d.Nodes.Count).SelectMany(k => d.Nodes[k].InputLines.Where(In).Distinct().Select(c => (k, c))).ToList();
        HashSet<int> ours;
        if (kIn >= 0)
        {
            var p0 = Lane.Flat(view.Point(start, 0));
            ours = entries.Where(e => e.k == kIn && Vector2.Distance(Lane.Flat(view.Point(e.c, 0)), p0) <= 1).Select(e => e.c).Append(start).ToHashSet();
        }
        else
        {
            var leading = entries.Where(e => Reach([e.c]).Contains(start)).ToList();
            if (leading.Select(e => e.k).Distinct().Count() != 1) return (false, false);
            ours = leading.Select(e => e.c).ToHashSet();
        }
        var others = Reach(entries.Where(e => !ours.Contains(e.c)).Select(e => e.c));
        var only = Reach(ours).Where(c => !others.Contains(c)).ToHashSet();
        bool stop = false, giveWay = false;
        foreach (var sign in world.SpeedIndex.Signs(view.Prefab.Nodes.Select(x => Lane.Flat(x.Position))).DistinctBy(s => s.Uid))
            if ((sign.Effect.Stop || sign.Effect.GiveWay) && world.Attach(sign) is {} at && at.Item == view.Prefab.Uid && at.Curves.Any(only.Contains))
                {stop |= sign.Effect.Stop;giveWay |= sign.Effect.GiveWay;}
        return (stop, giveWay);
    }
    // Traffic areas entered and left at sink[from..] (inside: the areas the path is in, kept between pieces).
    public static void Areas(World world, List<Vector3> sink, int from, HashSet<ulong> inside, List<(int, double, SpeedNote)> notes)
    {
        var index = world.SpeedIndex;
        var known = new Dictionary<ulong, SpeedIndex.AreaRule>();
        for (int i = from; i < sink.Count; ++i)
        {
            var p = Lane.Flat(sink[i]);
            var here = index.AreasAt(p).ToList();
            foreach (var a in here) known[a.Uid] = a;
            foreach (var a in here.Where(a => !inside.Contains(a.Uid)).OrderBy(a => a.Uid)) {inside.Add(a.Uid);notes.Add((i, 0, new("area_enter", a.Effect.Token, a.Effect, Uid: a.Uid)));}
            foreach (var uid in inside.Where(u => here.All(a => a.Uid != u)).Order().ToList())
            {
                inside.Remove(uid);
                // An area no longer indexed (map reopened elsewhere) leaves with its rule looked up again.
                var effect = known.TryGetValue(uid, out var k) ? k.Effect : AreaEffect(world, uid);
                if (effect is not null) notes.Add((i, 0, new("area_leave", effect.Token, effect, Uid: uid)));
            }
        }
    }
    static SpeedRules.Effect? AreaEffect(World world, ulong uid) => world.Map.MapItems.TryGetValue(uid, out var item) && item is TrafficArea a ? world.SpeedRules.Of(a.Rule.ToString()) : null;
}

// The speed state at a path start from the lane behind it (the walker only goes forward): back up to Reach along
// the one lane the truck can have come by (road lanes whose end meets this lane's start within 6 m, prefab exit
// curves within 4.6 m and their predecessors), then its notes in driving order. It ends where lanes join behind
// (a curve with several predecessors, two road lanes merging into this one: a limit sign on the other lane is
// not this lane's), at a prefab without curves, and at items in sectors not loaded.
static class SpeedHistory
{
    public const double Reach = 1500;
    static readonly bool Debug = Environment.GetEnvironmentVariable("SPEED_DEBUG") == "1";   // the pieces and their notes on stderr
    sealed record Piece(Road? Road, int Lane, bool Increasing, float T0, float T1, PrefabView? View, List<int>? Curves, float LastT, bool Start);
    static IMapObject? Other(INode node, ulong from) => node.ForwardItem?.Uid == from ? node.BackwardItem : node.BackwardItem?.Uid == from ? node.ForwardItem : null;
    // From curve c back while each curve has one predecessor (small-vehicle curves count: a curve the truck is on
    // can continue one where the two overlap): the curves in driving order and the entry node, -1 when the chain
    // ends at a curve that several curves lead into.
    static (List<int> Curves, int Node) Back(PrefabView view, int c)
    {
        var d = view.D;var chain = new List<int> {c};
        while (true)
        {
            int node = Enumerable.Range(0, d.Nodes.Count).FirstOrDefault(k => d.Nodes[k].InputLines.Contains(chain[0]), -1);
            if (node >= 0) return (chain, node);
            var preds = d.NavCurves[chain[0]].PreviousLines.Where(p => p >= 0 && p < d.NavCurves.Count && !chain.Contains(p)).Distinct().ToList();
            if (preds.Count != 1 || chain.Count > 48) return (chain, -1);
            chain.Insert(0, preds[0]);
        }
    }
    public static (SpeedState State, HashSet<ulong> Areas, int Pieces, double Length) Before(World world, StartPoint start)
    {
        var pieces = new List<Piece>();
        double length = 0;
        INode node;ulong from;Vector2 anchor;
        if (start.Road is Road road)
        {
            var g = world.Geometry(road);
            float t0 = start.Increasing ? 0 : 1;
            pieces.Add(new(road, start.Lane, start.Increasing, t0, start.T, null, null, 0, true));
            length += Math.Abs(start.T - t0) * road.Length;
            node = start.Increasing ? road.Node : road.ForwardNode;from = road.Uid;anchor = Lane.Flat(Lane.Point(road, t0, g.Centers[start.Lane]));
        }
        else
        {
            var view = PrefabView.Of(world, start.Prefab!);
            if (view is null) return Fold(world, pieces, length);
            var (curves, k) = Back(view, start.Lane);
            pieces.Add(new(null, 0, true, 0, 0, view, curves, start.T, true));
            length += curves.Take(curves.Count - 1).Sum(c => view.D.NavCurves[c].Length) + view.D.NavCurves[start.Lane].Length * start.T;
            if (k < 0) return Fold(world, pieces, length);
            node = start.Prefab!.Nodes[view.MapIndex(k)];from = start.Prefab.Uid;anchor = Lane.Flat(view.Point(curves[0], 0));
        }
        while (length < Reach && pieces.Count < 40)
        {
            var item = Other(node, from);
            if (item is Road r)
            {
                bool inc = r.ForwardNode.Uid == node.Uid;
                if (!inc && r.Node.Uid != node.Uid) break;
                LaneGeometry g;
                try {g = world.Geometry(r);} catch (InvalidOperationException) {break;}
                var lanes = g.Lanes(inc);
                if (lanes.Length == 0) break;
                int lane = lanes.MinBy(l => Vector2.Distance(Lane.Flat(Lane.Point(r, inc ? 1 : 0, g.Centers[l])), anchor));
                if (Vector2.Distance(Lane.Flat(Lane.Point(r, inc ? 1 : 0, g.Centers[lane])), anchor) > Lane.RankStepLimit) break;
                pieces.Add(new(r, lane, inc, inc ? 0 : 1, inc ? 1 : 0, null, null, 0, false));
                length += r.Length;
                node = inc ? r.Node : r.ForwardNode;from = r.Uid;anchor = Lane.Flat(Lane.Point(r, inc ? 0 : 1, g.Centers[lane]));
            }
            else if (item is Prefab p && PrefabView.Of(world, p) is PrefabView view)
            {
                int index = p.Nodes.FindIndex(x => x.Uid == node.Uid);
                if (index < 0) break;
                var outs = view.D.Nodes[view.Ppd(index)].OutputLines.Where(view.Valid).Distinct().ToList();
                if (outs.Count == 0) break;
                int last = outs.MinBy(c => Vector2.Distance(Lane.Flat(view.Point(c, 1)), anchor));
                if (Vector2.Distance(Lane.Flat(view.Point(last, 1)), anchor) > Lane.MergeLimit) break;
                var (curves, k) = Back(view, last);
                pieces.Add(new(null, 0, true, 0, 0, view, curves, 1, false));
                length += curves.Sum(c => view.D.NavCurves[c].Length);
                if (k < 0) break;   // lanes join in this prefab: which one the truck came by is not known
                node = p.Nodes[view.MapIndex(k)];from = p.Uid;anchor = Lane.Flat(view.Point(curves[0], 0));
            }
            else break;   // road end, a prefab without curves, an item not loaded
        }
        pieces.Reverse();
        return Fold(world, pieces, length);
    }
    // A history that begins in a prefab has no road piece for the country and lane class: the prefab's node
    // countries and the lane class of a road joined to it (the one at its first curve's entry node first).
    static SpeedNote? PrefabRoad(World world, Piece piece)
    {
        if (piece.View is not PrefabView view) return null;
        var prefab = view.Prefab;
        int k = Enumerable.Range(0, view.D.Nodes.Count).FirstOrDefault(k => view.D.Nodes[k].InputLines.Contains(piece.Curves![0]), -1);
        var nodes = prefab.Nodes.OrderBy(x => k >= 0 && x.Uid == prefab.Nodes[view.MapIndex(k)].Uid ? 0 : 1).ToList();
        int country = nodes.Select(x => x.ForwardCountry != 0 ? x.ForwardCountry : x.BackwardCountry).FirstOrDefault(c => c != 0);
        string? cls = null;
        foreach (var x in nodes)
        {
            if (Other(x, prefab.Uid) is not Road r) continue;
            try {var g = world.Geometry(r);var lanes = g.Lanes(r.ForwardNode.Uid == x.Uid);if (lanes.Length > 0) {cls = world.SpeedRules.LaneClass(g.Types[lanes[0]]);break;}}
            catch (InvalidOperationException) {}
        }
        return new("road", null, null, country, cls);
    }
    static (SpeedState, HashSet<ulong>, int, double) Fold(World world, List<Piece> pieces, double length)
    {
        var state = new SpeedState();var inside = new HashSet<ulong>();
        if (pieces.Count > 0 && PrefabRoad(world, pieces[0]) is {} entry) state.Apply(entry);
        foreach (var piece in pieces)
        {
            var sink = new List<Vector3>();var notes = new List<(int, double, SpeedNote)>();
            if (piece.Road is Road road)
            {
                var g = world.Geometry(road);
                int steps = Math.Max(1, (int)Math.Ceiling(Math.Abs(piece.T1 - piece.T0) * road.Length / 1.5));
                for (int i = 0; i <= steps; ++i) sink.Add(Lane.Point(road, piece.T0 + (piece.T1 - piece.T0) * i / steps, g.Centers[piece.Lane]));
                SpeedNotes.Areas(world, sink, 0, inside, notes);
                SpeedNotes.Road(world, road, piece.Lane, piece.Increasing, sink, 0, true, !piece.Start, notes);
            }
            else
            {
                var view = piece.View!;var curves = piece.Curves!;var first = new int[curves.Count];
                for (int i = 0; i < curves.Count; ++i)
                {
                    float t1 = i + 1 == curves.Count ? piece.LastT : 1;
                    first[i] = Math.Max(0, sink.Count - 1);
                    int steps = Math.Max(1, (int)Math.Ceiling(view.D.NavCurves[curves[i]].Length * t1 / 1.5));
                    for (int j = i == 0 ? 0 : 1; j <= steps; ++j) sink.Add(view.Point(curves[i], t1 * j / steps));
                }
                SpeedNotes.Areas(world, sink, 0, inside, notes);
                // The start curve's own rule comes with the path (at its first point).
                var rules = new List<(int, double, SpeedNote)>();
                SpeedNotes.Curves(world, view, curves, first, sink, true, !piece.Start, false, rules);
                if (piece.Start) rules.RemoveAll(n => n.Item3.Kind == "curve" && n.Item1 == first[^1]);
                notes.AddRange(rules);
            }
            foreach (var (_, _, note) in notes.OrderBy(n => n.Item1).ThenBy(n => n.Item2)) state.Apply(note);
            if (Debug) Console.Error.WriteLine($"speed history: {(piece.Road is Road rr ? $"road {rr.Uid:x} lane {piece.Lane}" : $"prefab {piece.View!.Prefab.Uid:x} curves [{string.Join(',', piece.Curves!)}]")}: "
                + $"{string.Join(' ', notes.Where(n => n.Item3.Kind != "road").Select(n => $"{n.Item3.Kind}:{n.Item3.Token}:{n.Item3.Uid:x}"))} -> {state.Describe(world.SpeedRules)}");
        }
        return (state, inside, pieces.Count, length);
    }
}

// --speed-trace <trajectory.json>, --sign-stats and --sign-selftest (README "제한속도와 정지 표지판").
static class SpeedLimits
{
    public static bool Handles(Dictionary<string, string> options) => options.ContainsKey("--speed-trace") || options.ContainsKey("--sign-selftest") || options.ContainsKey("--sign-stats");
    public static int Run(Dictionary<string, string> options, string game)
    {
        using var world = new World(game);
        return options.TryGetValue("--speed-trace", out var file) ? Trace(world, file) : options.ContainsKey("--sign-stats") ? Stats(world) : SelfTest(world, options);
    }
    // --sign-stats: the whole map (about 1-2 min): sign items, navigation curves (by prefab instance) and traffic
    // areas by rule token; for sign items, the distance to the lane their rule applies to by kind (limit, end,
    // reset or lane rule, stop, give way) and how many have none within SignReach. JSON on stdout.
    static int Stats(World world)
    {
        world.RequireAll();
        var rules = world.SpeedRules;
        var watch = System.Diagnostics.Stopwatch.StartNew();
        _ = world.SpeedIndex;

        var byToken = new Dictionary<string, int>();var byKind = new Dictionary<string, int[]>();
        string[] bins = ["0-3", "3-6", "6-9", "9-12", "none"];
        foreach (var item in world.Map.MapItems.Values.OfType<Sign>())
        {
            if (item.Node is not Node node || rules.Sign(item.Model.ToString()) is not {} e) continue;
            byToken[e.Token] = byToken.GetValueOrDefault(e.Token) + 1;
            string kind = e.Stop ? "stop" : e.GiveWay ? "give_way" : e.Truck is > 0 || e.Car is > 0 ? "limit" : e.Truck == 0 ? "end" : e.Speed ? "reset_or_lane" : "other";
            var at = world.Attach(new SpeedIndex.SignRule(item.Uid, node.Position, Lane.Flat(Vector3.Transform(-Vector3.UnitZ, node.Rotation)), e));
            int bin = at is {} a ? Math.Min(3, (int)(a.Distance / 3)) : 4;
            if (!byKind.TryGetValue(kind, out var counts)) byKind[kind] = counts = new int[bins.Length];
            ++counts[bin];
        }
        var curves = new Dictionary<string, int>();
        foreach (var prefab in world.Map.MapItems.Values.OfType<Prefab>())
        {
            if (world.Descriptor(prefab) is not {} d) continue;
            foreach (var c in d.NavCurves) if (rules.Of(c.TrafficRule.ToString()) is {} e && (e.Speed || e.Stop || e.GiveWay)) curves[e.Token] = curves.GetValueOrDefault(e.Token) + 1;
        }
        var areas = new Dictionary<string, int>();
        foreach (var area in world.Map.MapItems.Values.OfType<TrafficArea>())
            if (rules.Of(area.Rule.ToString()) is {} e && (e.UrbanArea || e.Truck is > 0 || e.NoPlayerLimit)) areas[e.Describe()] = areas.GetValueOrDefault(e.Describe()) + 1;
        Console.WriteLine(JsonSerializer.Serialize(new
        {
            sign_items = byToken.OrderByDescending(x => x.Value).ToDictionary(x => x.Key, x => x.Value),
            sign_lane_distance_m = byKind.ToDictionary(x => x.Key, x => bins.Zip(x.Value).ToDictionary(b => b.First, b => b.Second)),
            curve_rules_by_prefab_instance = curves.OrderByDescending(x => x.Value).ToDictionary(x => x.Key, x => x.Value),
            traffic_areas = areas.OrderByDescending(x => x.Value).ToDictionary(x => x.Key, x => x.Value),
            truck_limits = rules.Countries.OrderBy(c => c.Value).ToDictionary(c => c.Value, c => new[] {"local_road", "expressway", "motorway"}.ToDictionary(k => k, k => rules.Truck(c.Key, k) is {} l ? $"{l.Limit}/{l.Urban}/{l.Max}" : null)),
            seconds = Math.Round(watch.Elapsed.TotalSeconds, 1),
        }, new JsonSerializerOptions {WriteIndented = true}));
        return 0;
    }
    static double R(double v) => Math.Round(v, 2);
    public static bool Inside(Vector2[] poly, Vector2 p)
    {
        bool inside = false;
        for (int i = 0, j = poly.Length - 1; i < poly.Length; j = i++)
            if ((poly[i].Y > p.Y) != (poly[j].Y > p.Y) && p.X < (poly[j].X - poly[i].X) * (p.Y - poly[i].Y) / (poly[j].Y - poly[i].Y) + poly[i].X) inside = !inside;
        return inside;
    }
    static double Angle(Vector2 a, Vector2 b) => Math.Atan2(a.X * b.Y - a.Y * b.X, a.X * b.X + a.Y * b.Y) * 180 / Math.PI;

    // --speed-trace <trajectory.json>: lines up along a recorded drive ({"points": [[x, y, z, sdk_limit_mps], ...]},
    // ROS world, about 2 m apart) the map's sign items with a rule within 40 m (projection s, left offset, facing
    // against the travel direction, the lane the sign applies to and the drive's lane there), the navigation curves
    // the drive follows with their TrafficRule, traffic areas entered and left, the lane under the truck (look, lane
    // type, speed class, node countries) and the SDK limit changes. JSON lines sorted by s on stdout.
    static int Trace(World world, string file)
    {
        using var doc = JsonDocument.Parse(File.ReadAllText(file));
        var raw = doc.RootElement.GetProperty("points").EnumerateArray().Select(p => (x: p[0].GetDouble(), y: p[1].GetDouble(), z: p[2].GetDouble(), limit: p[3].GetDouble())).ToList();
        var line = raw.Select(p => new Vector2((float)p.x, (float)p.y)).ToList();
        var s = new double[line.Count];
        for (int i = 1; i < line.Count; ++i) s[i] = s[i - 1] + Vector2.Distance(line[i - 1], line[i]);
        world.Require(line.Where((_, i) => i % 50 == 0).Append(line[^1]).Select(p => new Vector3(p.X, 0, -p.Y)), 400);
        var rules = world.SpeedRules;
        var cells = new Dictionary<(int, int), List<int>>();
        for (int i = 0; i + 1 < line.Count; ++i) {var k = ((int)Math.Floor(line[i].X / 64), (int)Math.Floor(line[i].Y / 64));if (!cells.TryGetValue(k, out var l)) cells[k] = l = new();l.Add(i);}
        (double s, double left, double distance, Vector2 dir) Project(Vector2 p)
        {
            var best = (s: 0.0, left: 0.0, distance: double.PositiveInfinity, dir: Vector2.UnitX);
            int cx = (int)Math.Floor(p.X / 64), cy = (int)Math.Floor(p.Y / 64);
            for (int dx = -1; dx <= 1; ++dx) for (int dy = -1; dy <= 1; ++dy)
                if (cells.TryGetValue((cx + dx, cy + dy), out var list))
                    foreach (var i in list)
                    {
                        var a = line[i];var ab = line[i + 1] - a;float l2 = ab.LengthSquared();
                        if (l2 <= 1e-6f) continue;
                        float t = Math.Clamp(Vector2.Dot(p - a, ab) / l2, 0, 1);
                        double d = Vector2.Distance(p, a + t * ab);
                        if (d < best.distance) {var dir = Vector2.Normalize(ab);best = (s[i] + t * (s[i + 1] - s[i]), Vector2.Dot(p - a, new Vector2(-dir.Y, dir.X)), d, dir);}
                    }
            return best;
        }
        string Where(StartPoint l) => l.Road is Road r ? $"road {r.Uid:x} lane {l.Lane}" : $"prefab {l.Prefab!.Uid:x} curve {l.Lane}";
        var rows = new List<(double s, object row)>();
        foreach (var sign in world.SpeedIndex.Signs(line.Where((_, i) => i % 10 == 0)).DistinctBy(x => x.Uid))
        {
            var at = Lane.Flat(sign.Position);
            var p = Project(at);
            if (p.distance > 40) continue;
            var attach = world.Attach(sign);
            string? drive = null;
            try
            {
                int k = Math.Clamp(Array.BinarySearch(s, p.s) is var b && b < 0 ? ~b : b, 0, line.Count - 1);
                drive = Where(world.Locate(new Vector3(line[k].X, (float)raw[k].z, -line[k].Y), new Vector3(p.dir.X, 0, -p.dir.Y)));
            }
            catch (InvalidOperationException) {}
            string? signLane = attach is {} a ? (world.Map.MapItems.TryGetValue(a.Item, out var item) && item is Road ? $"road {a.Item:x} lane {a.Lane}" : $"prefab {a.Item:x} curve {a.Lane}") : null;
            rows.Add((p.s, new {kind = "sign", s = R(p.s), left_m = R(p.left), distance_m = R(p.distance), facing_deg = Math.Round(Angle(p.dir, sign.Facing), 1), sign = sign.Uid.ToString("x"), rule = sign.Effect.Describe(),
                ros = new[] {R(at.X), R(at.Y)}, lane_distance_m = attach is {} b2 ? R(b2.Distance) : (double?)null, sign_lane = signLane, drive_lane = drive, on_drive_lane = signLane is not null && signLane == drive}));
        }
        foreach (var area in world.Map.MapItems.Values.OfType<TrafficArea>())
        {
            string token = area.Rule.ToString();
            if (token.Length == 0 || area.Nodes.Count < 3) continue;
            var poly = area.Nodes.Select(n => Lane.Flat(n.Position)).ToArray();
            bool inside = false;
            for (int i = 0; i < line.Count; ++i)
            {
                bool now = Inside(poly, line[i]);
                if (now != inside) rows.Add((s[i], new {kind = now ? "area_enter" : "area_leave", s = R(s[i]), area = area.Uid.ToString("x"), rule = token, effect = rules.Of(token)?.Describe()}));
                inside = now;
            }
        }
        foreach (var prefab in world.Map.MapItems.Values.OfType<Prefab>().Where(p => p.Nodes.Any(n => Project(Lane.Flat(n.Position)).distance < 80)))
        {
            var view = PrefabView.Of(world, prefab);
            if (view is null) continue;
            foreach (var sg in view.D.Signs)
            {
                if (rules.Sign(sg.Model.ToString()) is not {} effect) continue;
                var p = Project(Lane.Flat(view.ToWorld(sg.Position)));
                if (p.distance <= 40) rows.Add((p.s, new {kind = "prefab_sign", s = R(p.s), left_m = R(p.left), prefab = prefab.Uid.ToString("x"), model = sg.Model.ToString(), rule = effect.Describe()}));
            }
            for (int c = 0; c < view.D.NavCurves.Count; ++c)
            {
                var curve = view.D.NavCurves[c];
                string token = curve.TrafficRule.ToString();
                if (token.Length == 0) continue;
                int n = Math.Max(2, (int)Math.Ceiling(curve.Length));
                bool follows = true;double s0 = 0;
                for (int i = 0; i <= n && follows; ++i)
                {
                    var p = Project(Lane.Flat(view.Point(c, (float)i / n)));
                    if (p.distance > 1.5 || Math.Abs(Angle(p.dir, view.Direction(c, (float)i / n))) > 30) follows = false;
                    if (i == 0) s0 = p.s;
                }
                if (follows) rows.Add((s0, new {kind = "curve", s = R(s0), prefab = prefab.Uid.ToString("x"), model = prefab.Model.ToString(), curve = c, rule = token, effect = rules.Of(token)?.Describe()}));
            }
        }
        string last = "";
        for (int i = 0; i < line.Count; i += 3)
        {
            var dir = i + 1 < line.Count ? Vector2.Normalize(line[i + 1] - line[i]) : Vector2.Normalize(line[i] - line[i - 1]);
            string what;
            try
            {
                var at = world.Locate(new Vector3(line[i].X, (float)raw[i].z, -line[i].Y), new Vector3(dir.X, 0, -dir.Y));
                if (at.Distance > at.Width / 2) what = "off lane";
                else if (at.Road is Road road)
                {
                    var g = world.Geometry(road);
                    var node = at.Increasing ? road.Node : road.ForwardNode;
                    what = $"road {road.RoadType} {g.Types[at.Lane].Replace("traffic_lane.", "")} class {rules.LaneClass(g.Types[at.Lane])} country {rules.Country(at.Increasing ? node.ForwardCountry : node.BackwardCountry)}";
                }
                else what = $"prefab {at.Prefab!.Model} {at.Prefab.Uid:x}";
            }
            catch (InvalidOperationException) {what = "off lane";}
            if (what != last) rows.Add((s[i], new {kind = "lane", s = R(s[i]), what}));
            last = what;
        }
        double? prev = null;
        for (int i = 0; i < raw.Count; ++i)
        {
            double v = raw[i].limit < 0 ? -1 : Math.Round(raw[i].limit * 3.6);
            if (prev != v) rows.Add((s[i], new {kind = "sdk", s = R(s[i]), limit_kmh = v, ros = new[] {R(line[i].X), R(line[i].Y)}}));
            prev = v;
        }
        foreach (var (_, row) in rows.OrderBy(r => r.s)) Console.WriteLine(JsonSerializer.Serialize(row));
        return 0;
    }

    // --sign-selftest: the definitions (rule effects, German truck limits), one-shot lanes from map positions on
    // the two recorded drives of 2026-12-01 (Germany) against the SDK limit changes there (README), and the
    // junction stop / give way flags at known junctions. Exit code 1 on a failure.
    // From: the truck's position and heading in the bag (ROS world, deg); Changes: where the SDK limit changed
    // (between the two powertrain samples) and to what; Window: m from that place's projection on the lane.
    sealed record DriveCase(string Name, string From, double Distance, double StartKmh, (double X, double Y, double Kmh)[] Changes, double Window);
    static readonly DriveCase[] Drives =
    [
        // Drive 1 (20261201-010731), in the junction ch_2y00k before ger9, urban: limit_60 at drive s 2685.1 (SDK 50 -> 60).
        new("d1-limit60", "5340.4,19140.5,-70.7", 25, 50, [(5341.94, 19133.85, 60)], 2),
        // Drive 1 before the 80/60-for-trucks sign (drive s 2880.7, 60 from limit_60 behind): the trucks' 60 stays through
        // the expressway start (drive s 3052.8, an implicit reset); limit_120 -> 80 for trucks (drive s 3090.8).
        new("d1-truck60", "5333.7,18937.1,-87.5", 250, 60, [(5330.52, 18728.95, 80)], 2),
        // Drive 1 on ger8 (drive s 3949.7): limit_60 + expressway end -> 60 (s 4064.4), motorway start -> 80 (s 4299.3).
        new("d1-mw-start", "5814.4,18040.6,-59.7", 700, 80, [(5859.81, 17936.34, 60), (5817.76, 17722.84, 80)], 2),
        // Drive 2 (20261201-023026, drive s 1349): the motorway end sign on a motorway look -> 60 (local road for trucks).
        new("d2-mw-end", "3445.5,17519.1,175.2", 300, 80, [(3350.40, 17548.56, 60)], 2),
    ];
    static int SelfTest(World world, Dictionary<string, string> options)
    {
        var failures = new List<string>();
        var rules = world.SpeedRules;
        void Check(bool ok, string what) {if (!ok) failures.Add(what);}
        // Definitions.
        var de = rules.Countries.FirstOrDefault(c => c.Value == "germany").Key;
        Check(rules.Truck(de, "local_road") == new SpeedRules.ClassLimit(60, 50, 60), $"germany truck local_road {rules.Truck(de, "local_road")}");
        Check(rules.Truck(de, "motorway") == new SpeedRules.ClassLimit(80, 80, 80), $"germany truck motorway {rules.Truck(de, "motorway")}");
        Check(rules.Truck(de, "expressway") is {Limit: 80, Urban: 50, Max: 80}, $"germany truck expressway {rules.Truck(de, "expressway")}");
        Check(rules.Of("limit_80_60") is {Truck: 60, TruckOnly: true, Car: 80}, $"limit_80_60 {rules.Of("limit_80_60")?.Describe()}");
        Check(rules.Of("limit_60") is {Truck: 60, TruckOnly: false, Car: 60, Reset: false}, $"limit_60 {rules.Of("limit_60")?.Describe()}");
        Check(rules.Of("limit_end") is {Truck: 0, Car: 0}, $"limit_end {rules.Of("limit_end")?.Describe()}");
        Check(rules.Of("city_start") is {Reset: true} e1 && e1.Lanes.Contains("urban_area:start"), $"city_start {rules.Of("city_start")?.Describe()}");
        Check(rules.Of("motorway_end") is {Reset: true} e2 && e2.Lanes.Contains("motorway:end"), $"motorway_end {rules.Of("motorway_end")?.Describe()}");
        Check(rules.Of("cross_end") is {Reset: true, Truck: null}, $"cross_end {rules.Of("cross_end")?.Describe()}");
        Check(rules.Of("stop") is {Stop: true}, "stop rule");
        Check(rules.Of("give_way") is {GiveWay: true} && rules.Of("give_way_m") is {GiveWay: true}, "give_way rules");
        Check(rules.Of("city_area") is {UrbanArea: true}, "city_area");
        var runs = new List<object>();
        foreach (var c in Drives)
        {
            var v = c.From.Split(',').Select(t => double.Parse(t, CultureInfo.InvariantCulture)).ToArray();
            var at = new Vector3((float)v[0], 0, -(float)v[1]);
            at.Y = world.GroundHeight(at) ?? 0;
            double h = v[2] * Math.PI / 180;
            RollingLane lane;
            try {lane = RollingLane.Start(world, at, new Vector3((float)Math.Cos(h), 0, -(float)Math.Sin(h)), 1);lane.Fill(c.Distance);}
            catch (InvalidOperationException ex) {failures.Add($"{c.Name}: {ex.Message}");continue;}
            if (options.TryGetValue("--out", out var dir)) {Directory.CreateDirectory(dir);lane.Write(Path.Combine(dir, c.Name + ".json"), 1);}
            Check(lane.SpeedStartKmh == c.StartKmh, $"{c.Name}: start {lane.SpeedStartKmh} km/h, expected {c.StartKmh} (history {lane.SpeedHistoryNote})");
            var events = lane.SpeedEvents.Where(e => e.S <= lane.EndS).ToList();
            var errors = new List<double>();
            foreach (var (x, y, kmh) in c.Changes)
            {
                var (s, d) = lane.Project(x, y);
                var hit = events.Where(e => Math.Abs(e.S - s) <= c.Window + 1).MinBy(e => Math.Abs(e.S - s));
                if (d > 3) failures.Add($"{c.Name}: the SDK change at ({x}, {y}) is {d:F1} m off the lane");
                else if (hit is null || hit.Kmh != kmh) failures.Add($"{c.Name}: no {kmh} km/h event within {c.Window + 1} m of s {s:F1} (events {string.Join(' ', events.Select(e => $"{e.S:F1}:{e.Kmh}"))})");
                else {errors.Add(R(hit.S - s));events.Remove(hit);}
            }
            foreach (var e in events) failures.Add($"{c.Name}: unexpected event s {e.S:F1} {e.Kmh} km/h ({e.Source} {e.Rule})");
            runs.Add(new {name = c.Name, length_m = R(lane.EndS), start_kmh = lane.SpeedStartKmh, history = lane.SpeedHistoryNote, events = lane.SpeedEvents.Select(e => new {s = R(e.S), kmh = e.Kmh, source = e.Source, rule = e.Rule}), error_m = errors});
        }
        // Stop and give way signs at junctions: the give way T junction 2f99e818098718a1 (minor approach, README
        // "교차로·충돌 event"), and junction stop / give way counts over the junction self-test's map starts.
        int stops = 0, giveWays = 0, junctions = 0;
        foreach (var (name, from) in JunctionEvents.Starts)
        {
            var v = from.Split(',').Select(t => double.Parse(t, CultureInfo.InvariantCulture)).ToArray();
            var at = new Vector3((float)v[0], 0, -(float)v[1]);
            at.Y = world.GroundHeight(at) ?? 0;
            double h = v[2] * Math.PI / 180;
            RollingLane lane;
            try {lane = RollingLane.Start(world, at, new Vector3((float)Math.Cos(h), 0, -(float)Math.Sin(h)), 1);lane.Fill(1000);}
            catch (InvalidOperationException ex) {failures.Add($"{name}: {ex.Message}");continue;}
            junctions += lane.Junctions.Count;stops += lane.Junctions.Count(j => j.StopSign);giveWays += lane.Junctions.Count(j => j.GiveWaySign);
            if (name.StartsWith("give_way_t"))
                Check(lane.Junctions.FirstOrDefault(j => j.Prefab == 0x2f99e818098718a1) is {GiveWaySign: true, StopSign: false}, $"{name}: junction 2f99e818098718a1 without give_way_sign");
            runs.Add(new {name, junctions = lane.Junctions.Count, stop_signs = lane.Junctions.Where(j => j.StopSign).Select(j => j.Prefab.ToString("x")), give_way_signs = lane.Junctions.Where(j => j.GiveWaySign).Select(j => j.Prefab.ToString("x")),
                speed_events = lane.SpeedEvents.Select(e => $"{e.S:F1}:{e.Kmh}:{e.Source}:{e.Rule}")});
        }
        foreach (var (name, from, prefab) in StopStarts)
        {
            var v = from.Split(',').Select(t => double.Parse(t, CultureInfo.InvariantCulture)).ToArray();
            var at = new Vector3((float)v[0], 0, -(float)v[1]);
            at.Y = world.GroundHeight(at) ?? 0;
            double h = v[2] * Math.PI / 180;
            RollingLane lane;
            try {lane = RollingLane.Start(world, at, new Vector3((float)Math.Cos(h), 0, -(float)Math.Sin(h)), 1);lane.Fill(300);}
            catch (InvalidOperationException ex) {failures.Add($"{name}: {ex.Message}");continue;}
            Check(lane.Junctions.FirstOrDefault(j => j.Prefab == prefab) is {StopSign: true}, $"{name}: junction {prefab:x} without stop_sign ({string.Join(' ', lane.Junctions.Select(j => $"{j.Prefab:x}:{j.StopSign}:{j.GiveWaySign}"))})");
            runs.Add(new {name, junctions = lane.Junctions.Select(j => new {prefab = j.Prefab.ToString("x"), stop_sign = j.StopSign, give_way_sign = j.GiveWaySign, priority = j.Priority})});
        }
        Console.WriteLine(JsonSerializer.Serialize(new {ok = failures.Count == 0, junctions, stop_signs = stops, give_way_signs = giveWays, failures, runs}, new JsonSerializerOptions {WriteIndented = true}));
        return failures.Count == 0 ? 0 : 1;
    }
    // Junctions with a stop sign on the approach (--junction-signs, README): 30 m before the sign along its facing.
    static readonly (string Name, string From, ulong Prefab)[] StopStarts =
    [
        ("stop_de", "2505.0,-6066.3,96", 0x49ce22980a8f088a),     // stop_de 4b45278ca1ec0001 on the entry curves (mod_ger_67)
        ("stop_fr", "-9739.1,-48242.1,126", 0x2f99e8188a8733bb),  // stop_fr 2f99e818390739be past the fan-out of the entry lane (fr_r1_x_r1_t_narrow_tmpl)
    ];
}
