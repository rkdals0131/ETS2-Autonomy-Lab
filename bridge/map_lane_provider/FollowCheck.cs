using System.Globalization;
using System.Numerics;
using System.Text.Json;

static class FollowCheck
{
    public static bool Handles(Dictionary<string, string> options) => options.ContainsKey("--follow-selftest");

    sealed record Pose(double X, double Y, double Z, double Yaw, string Clock)
    {
        public Vector3 Position => new((float)X, (float)Z, -(float)Y);
        public Vector3 Forward => new((float)Math.Cos(Yaw), 0, -(float)Math.Sin(Yaw));
        public override string ToString() => $"{Clock} ({X:F1}, {Y:F1})";
    }

    static Pose Read(JsonElement e) => new(e[0].GetDouble(), e[1].GetDouble(), e[2].GetDouble(), e[3].GetDouble(), e[4].GetString()!);
    static ulong Hex(JsonElement e) => ulong.Parse(e.GetString()!, NumberStyles.HexNumber, CultureInfo.InvariantCulture);

    public static int SelfTest(Dictionary<string, string> options, string game)
    {
        string testdata = Path.Combine(Environment.CurrentDirectory, "bridge", "map_lane_provider", "testdata");
        string[] fixtures = options.TryGetValue("--fixture", out var one) ? [one] : [Path.Combine(testdata, "drive-20261207.json"), Path.Combine(testdata, "drive-20261207-0308.json"), Path.Combine(testdata, "drive-20261207-2135.json")];
        int failures = 0, checks = 0;
        void Check(bool ok, string what)
        {
            ++checks;
            if (!ok) ++failures;
            Console.WriteLine($"{(ok ? "ok  " : "FAIL")} {what}");
        }
        using var world = new World(game);
        foreach (var fixture in fixtures)
        {
            Console.WriteLine($"fixture {fixture}");
            using var doc = JsonDocument.Parse(File.ReadAllText(fixture));
            if (doc.RootElement.TryGetProperty("route", out _)) NamedPoses(world, doc.RootElement, Check);
            else Generic(world, doc.RootElement, Check);
        }
        Console.WriteLine($"follow selftest: {checks - failures}/{checks} passed");
        return failures == 0 ? 0 : 1;
    }

    static RouteGuide UseRoute(JsonElement route)
    {
        string file = Path.Combine(Path.GetTempPath(), $"follow-selftest-{Environment.ProcessId}.route.json");
        File.WriteAllText(file, route.GetRawText());
        try {return RouteGuide.Load(file);}
        finally {File.Delete(file);}
    }
    static RollingLane Lane(World world, Pose p, double length)
    {
        var lane = RollingLane.Start(world, p.Position, p.Forward, 1);
        lane.Walker.Record = true;
        lane.Fill(length);
        return lane;
    }
    // The exit node by which the lane leaves that prefab, and the end reason when the lane ends in it.
    static (ulong? Exit, string? End) Through(RollingLane lane, ulong prefab)
    {
        int at = lane.Walker.Trace.FindIndex(t => t.Kind == 'p' && t.Uid == prefab);
        if (at < 0) return (null, lane.EndReason);
        bool last = at == lane.Walker.Trace.Count - 1;
        return (lane.Walker.Trace[at].Exit, last && !lane.Extendable ? lane.EndReason : null);
    }
    static string Name(ulong? uid) => uid is ulong u ? u.ToString("x") : "none";

    // lanes: a lane started at from leaves prefab by exit; kept: the lane started at from holds the truck at every pose
    // (held) or at none; mismatch: the lane started at from has the route_lane_mismatch at prefab with lanes_ok and lane,
    // and leave_s that far (leave_m, within within_m) from it, or none (leave_m null); lane_end: the lane started at from
    // has a lane_end merging to the side merge within within_m of the point at.
    static void Generic(World world, JsonElement root, Action<bool, string> Check)
    {
        var routes = root.GetProperty("routes");
        IEnumerable<JsonElement> Section(string name) => root.TryGetProperty(name, out var list) ? list.EnumerateArray() : [];
        foreach (var c in Section("lanes"))
        {
            world.Route = UseRoute(routes.GetProperty(c.GetProperty("route").GetString()!));
            var from = Read(c.GetProperty("from"));
            ulong prefab = Hex(c.GetProperty("prefab")), want = Hex(c.GetProperty("exit"));
            var (exit, end) = Through(Lane(world, from, 300), prefab);
            Check(exit == want && end is null, $"{c.GetProperty("name").GetString()}: the lane from {from} leaves prefab {prefab:x} by {want:x} (by {Name(exit)}{(end is null ? "" : $", ends {end}")})");
        }
        foreach (var c in Section("kept"))
        {
            world.Route = UseRoute(routes.GetProperty(c.GetProperty("route").GetString()!));
            var from = Read(c.GetProperty("from"));
            bool held = c.GetProperty("held").GetBoolean();
            var lane = Lane(world, from, 300);
            foreach (var e in c.GetProperty("poses").EnumerateArray())
            {
                var p = Read(e);
                var at = lane.Project(p.X, p.Y);
                Check(lane.Holds(at) == held, $"{c.GetProperty("name").GetString()}: {p} {at.distance:F2} m off the lane from {from}: {(held ? "kept" : "left")}");
            }
        }
        foreach (var c in Section("mismatch"))
        {
            world.Route = UseRoute(routes.GetProperty(c.GetProperty("route").GetString()!));
            var from = Read(c.GetProperty("from"));
            ulong prefab = Hex(c.GetProperty("prefab"));
            var ok = c.GetProperty("lanes_ok").EnumerateArray().Select(x => x.GetInt32()).ToArray();
            int rank = c.GetProperty("lane").GetInt32();
            double? leave = c.GetProperty("leave_m").ValueKind == JsonValueKind.Null ? null : c.GetProperty("leave_m").GetDouble();
            double within = c.TryGetProperty("within_m", out var w) ? w.GetDouble() : 0;
            var lane = Lane(world, from, 600);
            var found = lane.RouteEvents.Where(e => e.Note.Type == "route_lane_mismatch" && e.Note.Prefab == prefab).Select(e => e.Note).FirstOrDefault();
            Check(found is not null && found.LanesOk.SequenceEqual(ok) && found.Lane == rank && (leave is double want ? found.Leave is double l && Math.Abs(l - want) <= within : found.Leave is null),
                $"{c.GetProperty("name").GetString()}: the lane from {from} has route_lane_mismatch at {prefab:x}, lanes [{string.Join(',', ok)}], lane {rank}, {(leave is null ? "no parting point" : $"parting {leave:F1} m in")}"
                + (found is null ? " (none)" : $" (lanes [{string.Join(',', found.LanesOk)}], lane {found.Lane}, parting {found.Leave:F1} m in)"));
        }
        foreach (var c in Section("lane_end"))
        {
            world.Route = UseRoute(routes.GetProperty(c.GetProperty("route").GetString()!));
            var from = Read(c.GetProperty("from"));
            string merge = c.GetProperty("merge").GetString()!;
            var at = new Vector2((float)c.GetProperty("at")[0].GetDouble(), (float)c.GetProperty("at")[1].GetDouble());
            double within = c.GetProperty("within_m").GetDouble();
            var lane = Lane(world, from, 300);
            var ends = lane.LaneEnds.Select(e => (e.Merge, At: lane.Points.MinBy(q => Math.Abs(q.S - e.S)))).Select(e => (e.Merge, Off: Vector2.Distance(new((float)e.At.X, (float)e.At.Y), at))).ToList();
            Check(ends.Any(e => e.Merge == merge && e.Off <= within),
                $"{c.GetProperty("name").GetString()}: the lane from {from} ends merging {merge} within {within:F1} m of ({at.X:F1}, {at.Y:F1})"
                + $" ({(ends.Count == 0 ? "no lane end" : string.Join("; ", ends.Select(e => $"merging {e.Merge ?? "nowhere"} {e.Off:F2} m away")))})");
        }
    }

    static void NamedPoses(World world, JsonElement root, Action<bool, string> Check)
    {
        var poses = root.GetProperty("poses");
        Pose P(string name) => Read(poses.GetProperty(name));
        world.Route = UseRoute(root.GetProperty("route"));
        {
            RollingLane Lane(Pose p, double length) => FollowCheck.Lane(world, p, length);

            // In this prefab only small-vehicle curves lead from the truck's entry to the route's exit, and an invisible
            // wall closes the straight exit to the player.
            ulong turnPrefab = Hex(root.GetProperty("wide_turn_prefab")), turnExit = Hex(root.GetProperty("wide_turn_route_exit"));
            var before = Lane(P("before_turn"), 300);
            var (exit, end) = Through(before, turnPrefab);
            Check(exit == turnExit && end is null, $"wide turn: the lane from {P("before_turn")} leaves prefab {turnPrefab:x} by the route's exit {turnExit:x} (by {Name(exit)}{(end is null ? "" : $", ends {end}")})");
            double worst = 0;
            foreach (var e in root.GetProperty("wide_turn").EnumerateArray())
            {
                var p = Read(e);
                var at = before.Project(p.X, p.Y);
                worst = Math.Max(worst, at.distance);
                Check(before.Holds(at), $"wide turn: {p} {at.distance:F2} m off the lane: kept");
            }
            Console.WriteLine($"wide turn: the truck at most {worst:F2} m off the lane");
            var reset = Lane(P("turn_reset"), 300);
            (exit, end) = Through(reset, turnPrefab);
            Check(exit == turnExit && end is null, $"wide turn: a lane started at {P("turn_reset")} leaves by the route's exit {turnExit:x} (by {Name(exit)}{(end is null ? "" : $", ends {end}")})");

            ulong changePrefab = Hex(root.GetProperty("lane_change_prefab")), changeExit = Hex(root.GetProperty("lane_change_route_exit"));
            var middle = Lane(P("before_lane_change"), 300);
            var moved = middle.Project(P("lane_change_done").X, P("lane_change_done").Y);
            Check(!middle.Holds(moved), $"lane change: at {P("lane_change_done")} the truck is {moved.distance:F2} m off the lane it left: a new lane starts");
            foreach (var name in new[] {"lane_change_done", "inside_exit_prefab"})
            {
                var lane = Lane(P(name), 300);
                (exit, end) = Through(lane, changePrefab);
                Check(exit == changeExit && end is null, $"lane change: a lane started at {P(name)} leaves prefab {changePrefab:x} by the route's exit {changeExit:x} (by {Name(exit)}{(end is null ? "" : $", ends {end}")})");
            }

            var yard = P("yard_start");
            NoLaneException? none = null;
            try {Lane(yard, 300);} catch (NoLaneException ex) {none = ex;}
            Check(none is {Reason: "off_lane", Distance: > global::Lane.OffRoad}, $"yard: no lane at {yard}, farther than a lane change takes the truck ({none?.Reason ?? "a lane"}, {none?.Distance:F2} m)");
            if (none is not null)
            {
                string file = Path.Combine(Path.GetTempPath(), $"follow-selftest-{Environment.ProcessId}.json");
                try
                {
                    RollingLane.WriteNone(file, 7, none, yard.X, yard.Y);
                    using var written = JsonDocument.Parse(File.ReadAllText(file));
                    var w = written.RootElement;
                    bool ok = w.GetProperty("frame_id").GetString() == "world" && w.GetProperty("points").GetArrayLength() == 0 && w.GetProperty("end_reason").GetString() == "no_lane"
                        && w.GetProperty("path_id").ValueKind == JsonValueKind.Null && w.GetProperty("revision").GetInt32() == 7 && !w.TryGetProperty("lane_width_m", out _)
                        && w.GetProperty("no_lane").GetProperty("reason").GetString() == "off_lane" && Math.Abs(w.GetProperty("no_lane").GetProperty("distance_m").GetDouble() - none.Distance!.Value) < .06;
                    Check(ok, $"yard: the lane file says no lane: {w.GetRawText()}");
                }
                finally {File.Delete(file);}
            }
        }
    }
}
