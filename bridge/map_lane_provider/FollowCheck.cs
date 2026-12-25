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
        string[] fixtures = options.TryGetValue("--fixture", out var one) ? [one] : [
            Path.Combine(testdata, "drive-20261207.json"), Path.Combine(testdata, "drive-20261207-0308.json"),
            Path.Combine(testdata, "drive-20261207-2135.json"), Path.Combine(testdata, "drive-20261210-0236.json"),
            Path.Combine(testdata, "drive-20261213-first-exit.json")];
        int failures = 0, checks = 0;
        void Check(bool ok, string what)
        {
            ++checks;
            if (!ok) ++failures;
            Console.WriteLine($"{(ok ? "ok  " : "FAIL")} {what}");
        }
        Synthetic(Check);
        using var world = new World(game);
        // Erfurt. A path reset in the middle of this road left the rear
        // corner of the trailer 13 m behind the first point of the file.
        var erfurt = new Pose(934.0, -396.01, 35.22, -2.687, "Erfurt");
        world.Require([erfurt.Position], 1000);
        var resetLane = RollingLane.Start(world, erfurt.Position, erfurt.Forward, 1);
        resetLane.Fill(40);
        JsonElement resetFile = default;
        resetLane.Write("lane", 1, publish: (file, data) => {if (file == "lane") resetFile = JsonSerializer.SerializeToElement(data);});
        var firstPoint = resetFile.GetProperty("points")[0];
        Check(resetFile.TryGetProperty("rear_points", out var rear) && rear.GetArrayLength() > 0 &&
              (rear[0][0].GetDouble()-erfurt.X)*Math.Cos(erfurt.Yaw)+(rear[0][1].GetDouble()-erfurt.Y)*Math.Sin(erfurt.Yaw) < -13 &&
              Math.Abs(firstPoint[0].GetDouble()-erfurt.X) < .2 && Math.Abs(firstPoint[1].GetDouble()-erfurt.Y) < .2,
              "Erfurt: road under the trailer survives a path reset without moving the path origin");
        // Kassel: the ramp crosses the approach more than 300 m later.
        // A jump to the second pass used to trim the road under the truck.
        var ramp = resetLane.Fork(world);
        ramp.Points.Clear();
        ramp.Points.AddRange([(-100, 0, 0), (20, 0, 120), (100, 0, 200),
                              (100, -80, 280), (0, -80, 380), (0, 50, 510)]);
        var approach = ramp.Project(0, .25, (1, 0));
        var crossing = ramp.Project(0, .25, (0, 1));
        ramp.Trim(approach.s - 300);
        Check(Math.Abs(approach.s - 100) < .01 && ramp.Project(-13, 0).distance < .01 &&
              Math.Abs(crossing.s - 460.25) < .01, "Kassel: keep the approach and trailer at a grade-separated crossing");
        // The surface selftest's development plaza. Follow each truck approach
        // and check the selected arm or the request to change entry lanes.
        const ulong plaza = 0x04df141890370001UL;
        world.Require([new YardExport.XY(-36924, -26337).Game], 1000);
        if (world.Map.MapItems.GetValueOrDefault(plaza) is TruckLib.ScsMap.Prefab prefab && PrefabView.Of(world, prefab) is {} view)
        {
            bool manual = false, automatic = false;
            foreach (var c in view.D.Nodes.SelectMany(n => n.InputLines).Where(view.Valid).Distinct())
            {
                var dir = view.Direction(c, 0);
                var forward = new Vector3(dir.X, 0, -dir.Y);
                var lane = RollingLane.Start(world, view.Point(c, 0) - 20 * forward, forward, 1);
                lane.Fill(500);
                var key = lane.Events.FirstOrDefault(e => e.Key?.Prefab == plaza && e.Key.Booths != null).Key;
                if (key?.Booths is not {} row) continue;
                bool usable = row.List.Any(b => b.Semaphore == key.SemaphoreId && b.Taken && b.Trucks && b.Usable);
                manual |= usable && key.Type == "BarrierManualTimed";
                automatic |= usable && key.Type == "BarrierAutomatic";
                Check(usable || lane.RouteEvents.Any(e => e.Note.Prefab == plaza && e.Note.Reason == "toll_booth"),
                      $"truck booth or lane change on approach {c}, arm {key.SemaphoreId}");
            }
            Check(manual && automatic, "truck approaches to both manual and automatic booths");
        }
        else Check(false, "development toll plaza");
        // 12/21 de_2x00a. Only the right approach reaches 25 directly.
        // Never carry an unreachable or small-car booth forward.
        const ulong recorded = 0x4cd14de44866b317UL;
        foreach (var (p, reachesAutomatic) in new[] {
            (new Pose(6638.17, 19801.42, -.43, -176.95 * Math.PI / 180, "left"), false),
            (new Pose(6637.92, 19805.91, -.43, -176.93 * Math.PI / 180, "right"), true)})
        {
            world.Require([p.Position], 1000);
            foreach (uint target in new uint[] {1, 25, 11})
            {
                var lane = RollingLane.Start(world, p.Position, p.Forward, 1, preferredBooth:(recorded, target));
                lane.Fill(500);
                var key = lane.Events.FirstOrDefault(e => e.Key?.Prefab == recorded && e.Key.Booths != null).Key;
                uint expected = target == 25 && reachesAutomatic ? 25u : 1u;
                Check(key?.Booths is {} row && row.List.Any(b => b.Taken && b.Trucks && b.Usable && b.Semaphore == expected)
                      && lane.BoothAhead(lane.StartS) == (recorded, expected) && lane.BoothAhead(lane.EndS) is null,
                      $"de_2x00a {p.Clock} rewalk prefers {target}, selected {key?.SemaphoreId}");
            }
        }
        // At the December split the truck was still on the approach, then
        // crossed onto the next arm. A fresh path must retain a reachable
        // selection but must not relabel the occupied small-car lane as paid.
        var entry = new Pose(6521.82, 19794.90, -.43, -3.09, "entry");
        var planned = RollingLane.Start(world, entry.Position, entry.Forward, 1);
        planned.Fill(500);
        foreach (var (p, arm) in new[] {
            (new Pose(6476.745, 19796.31, -.433, 3.133, "split"), 1u),
            (new Pose(6463.567, 19795.358, -.442, -3.029, "rematch"), 10u)})
        {
            var at = planned.Project(p.X, p.Y);
            var selection = planned.BoothAhead(at.s);
            var rewalk = RollingLane.Start(world, p.Position, p.Forward, 2, preferredBooth:selection);
            rewalk.Fill(500);
            var actual = rewalk.Events.FirstOrDefault(e => e.Key?.Prefab == recorded && e.Key.Booths != null).Key;
            Check(selection == (recorded, 1u) && planned.Holds(at) == (arm == 1) && actual?.SemaphoreId == arm &&
                  (rewalk.BoothAhead(rewalk.StartS) is not null) == (arm == 1),
                  $"de_2x00a {p.Clock} offset {at.distance:F2} m, occupied arm {actual?.SemaphoreId}");
        }
        ServiceLanes(world, Check);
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

    // The GPS polyline ends on the access road. The published stop must be inside the
    // facility, and a new lane from the stopped tractor must join the road beyond it.
    static void ServiceLanes(World world, Action<bool, string> check)
    {
        // The same service pin on a divided road must only truncate the approach on its own side.
        var approach = new ServiceApproach(new("gas_station", 1, null, null, 0), 2, new(2, 0), Vector2.UnitX, [new(2, 10)]);
        var incoming = new List<Vector3> {new(0, 0, 0), new(4, 0, 0)};
        check(!approach.Trim([new(4, 0, 0), new(0, 0, 0)], 0) && !approach.Trim([new(0, 0, 4), new(4, 0, 4)], 0)
            && approach.Trim(incoming, 0) && incoming[^1].X == 2, "only the mapped entry and heading hand over to the yard");
        // A long wall beyond the bend must only narrow the part beside the lane.
        check(ServiceClearance.Edges(0, 0, 1, 1, [[-10, 1, 0, 2]], 2) is {} edge &&
            Math.Abs(edge.Left - Math.Sqrt(.5)) < 1e-9 && edge.Right == -2, "service wall clipped to the travelled segment");

        foreach (var (kind, pose, road, gate, goal, stop) in new[] {
            ("entry", new Pose(-47675.25, -28024.783, 43.01, -2.26, "Bordeaux"),
                "05a2228d54480001", "05a22284ead80001", new Vector2(-47704.898f, -28061.434f), new Vector2(-47687.453f, -28036.262f)),
            ("gas_station", new Pose(-30097.45, -36035.844, 32.89, Math.PI, "Montpellier"),
                "4c36969a2070001", "673d90e5d3b0000", new Vector2(-30203.688f, -35977.902f), new Vector2(-30203.275f, -35977.902f)),
            ("parking", new Pose(24893.29, -11696.35, 54, .403, "Bratislava"),
                "2935df7390cc91", "2935dfd040cc92", new Vector2(25009.977f, -11663.273f), new Vector2(25003.803f, -11656.043f))})
        {
            world.Require([pose.Position], 1000);
            var node = world.Map.Nodes[Convert.ToUInt64(gate, 16)];
            var access = (TruckLib.ScsMap.Road)world.Map.MapItems[Convert.ToUInt64(road, 16)];
            var start = access.Node.Uid == node.Uid ? access.ForwardNode : access.Node;
            world.Route = UseRoute(JsonSerializer.SerializeToElement(new {
                goal = new[] {goal.X, goal.Y}, polyline = new[] {new[] {pose.X, pose.Y}, new double[] {node.Position.X, -node.Position.Z}},
                items = new[] {new {kind = "road", uid = road, entry_node = start.Uid.ToString("x"), exit_node = gate}}
            }));
            var lane = Lane(world, pose, 500);
            JsonElement file = default;
            lane.Write("lane", 1, publish: (key, data) => {if (key == "lane") file = JsonSerializer.SerializeToElement(data);});
            var last = lane.Points[^1];
            if (kind == "entry")
            {
                check(lane.EndReason == "route_end" && file.GetProperty("events").EnumerateArray().Any(e =>
                    e.GetProperty("type").GetString() == "service_entry" && e.GetProperty("prefab").GetString() == "04a67e5c030b0001"),
                    $"{pose.Clock} passes the destination prefab to the yard session at the road end ({lane.EndReason})");
                world.Route = null;
                continue;
            }
            check(lane.EndReason == "route_end" && double.Hypot(last.X - stop.X, last.Y - stop.Y) < lane.Width / 2 &&
                file.GetProperty("events").EnumerateArray().Any(e => e.GetProperty("type").GetString() == "service_stop" &&
                    e.GetProperty("kind").GetString() == kind && e.GetProperty("s").GetDouble() == lane.EndS),
                $"{pose.Clock} {kind} beyond the access road ({last.X:F2}, {last.Y:F2}, {lane.EndReason})");
            world.Route = null;
            double s = lane.EndS - 4.658 - 2; // drive axle to front bumper, then the stop margin
            var (x, y) = lane.At(s);
            var (dx, dy) = lane.Direction(s);
            var departure = Lane(world, new Pose(x, y, pose.Z, Math.Atan2(dy, dx), pose.Clock), 500);
            check(departure.Pieces.FirstOrDefault().Uid == lane.EndSite?.Prefab && departure.Pieces.Count > 1,
                $"{pose.Clock} joins the road again from the service lane");
        }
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
    // and leave_s that far (leave_m, within within_m) from it, or none (leave_m null; not looked at without leave_m), and
    // none at the prefabs none_at; lane_end: the lane started at from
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
            bool checkLeave = c.TryGetProperty("leave_m", out var leaveM);
            double? leave = !checkLeave || leaveM.ValueKind == JsonValueKind.Null ? null : leaveM.GetDouble();
            double within = c.TryGetProperty("within_m", out var w) ? w.GetDouble() : 0;
            var lane = Lane(world, from, 600);
            var found = lane.RouteEvents.Where(e => e.Note.Type == "route_lane_mismatch" && e.Note.Prefab == prefab).Select(e => e.Note).FirstOrDefault();
            Check(found is not null && found.LanesOk.SequenceEqual(ok) && found.Lane == rank && (!checkLeave || (leave is double want ? found.Leave is double l && Math.Abs(l - want) <= within : found.Leave is null)),
                $"{c.GetProperty("name").GetString()}: the lane from {from} has route_lane_mismatch at {prefab:x}, lanes [{string.Join(',', ok)}], lane {rank}{(!checkLeave ? "" : leave is null ? ", no parting point" : $", parting {leave:F1} m in")}"
                + (found is null ? " (none)" : $" (lanes [{string.Join(',', found.LanesOk)}], lane {found.Lane}, parting {found.Leave:F1} m in)"));
            // Prefabs before it where the lane has no route_lane_mismatch (the route goes on along this lane there).
            if (c.TryGetProperty("none_at", out var noneAt))
                foreach (var e in noneAt.EnumerateArray())
                {
                    ulong at = Hex(e);
                    var other = lane.RouteEvents.Where(x => x.Note.Type == "route_lane_mismatch" && x.Note.Prefab == at).Select(x => x.S).ToList();
                    Check(other.Count == 0, $"{c.GetProperty("name").GetString()}: no route_lane_mismatch at {at:x} ({(other.Count == 0 ? "none" : $"at s {string.Join(',', other.Select(s => s.ToString("F1")))}")})");
                }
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
                    var write = new LaneLoss().Next(false, none.Reason, none.Distance, none.Message, yard.X, yard.Y, new DateTime(2026, 12, 7, 1, 10, 29, 370, DateTimeKind.Utc))!;
                    RollingLane.WriteNone(file, 7, write.Info);
                    using var written = JsonDocument.Parse(File.ReadAllText(file));
                    var w = written.RootElement;
                    bool ok = !write.Keep && w.GetProperty("frame_id").GetString() == "world" && w.GetProperty("points").GetArrayLength() == 0 && w.GetProperty("end_reason").GetString() == "no_lane"
                        && w.GetProperty("path_id").ValueKind == JsonValueKind.Null && w.GetProperty("revision").GetInt32() == 7 && !w.TryGetProperty("lane_width_m", out _)
                        && w.GetProperty("no_lane").GetProperty("reason").GetString() == "off_lane" && Math.Abs(w.GetProperty("no_lane").GetProperty("distance_m").GetDouble() - none.Distance!.Value) < .06
                        && w.GetProperty("no_lane").GetProperty("since").GetString() == "2026-12-07T01:10:29.370Z";
                    Check(ok, $"yard: the lane file says no lane: {w.GetRawText()}");
                }
                finally {File.Delete(file);}
            }

            // A lane change on a straight road (recorded poses from before_lane_change to lane_change_done). A new route
            // revision while the truck is past the published lane's half width walks the lane the truck moves onto: the
            // truck at lane_change_done is on it. Within the half width the lane stays (the same route).
            var done = P("lane_change_done");
            foreach (var e in root.GetProperty("lane_change").EnumerateArray())
            {
                var p = Read(e);
                var at = middle.Project(p.X, p.Y);
                if (!middle.Holds(at)) continue;
                var walked = RollingLane.RouteRewalk(world, middle, at, p.Position, p.Forward, 2, 300);
                if (at.distance > middle.Width / 2)
                {
                    double off = walked is null ? double.NaN : walked.Project(done.X, done.Y).distance;
                    Check(walked is not null && off <= walked.Width / 2, $"lane change: a new route revision at {p}, {at.distance:F2} m off the lane, walks the lane the truck is on at {done} ({(walked is null ? "the lane stays" : $"{off:F2} m from it")})");
                }
                else Check(walked is null, $"lane change: a new route revision at {p}, {at.distance:F2} m off the lane, keeps the lane ({(walked is null ? "kept" : "walked again")})");
            }
            // The side lanes kept beside the published lane at the recorded poses up to the change: the one the truck
            // is on at lane_change_done goes on as the main lane there.
            var start = P("before_lane_change");
            string sideFile = Path.Combine(Path.GetTempPath(), $"follow-selftest-{Environment.ProcessId}.side.json");
            try
            {
                int ids = 1;
                var sides = new[] {new Neighbour(-1, sideFile), new Neighbour(1, sideFile)};
                foreach (var n in sides) n.Update(world, middle, middle.Project(start.X, start.Y).s, start.Position.Y, start.X, start.Y, true, true, 300, 300, 0, ref ids);
                foreach (var e in root.GetProperty("lane_change").EnumerateArray())
                {
                    var p = Read(e);
                    foreach (var n in sides) n.Update(world, middle, middle.Project(p.X, p.Y).s, p.Position.Y, p.X, p.Y, false, false, 300, 300, 0, ref ids);
                }
                var on = sides.Select(n => n.Lane).FirstOrDefault(l => l is not null && l.Project(done.X, done.Y).distance <= l.Width / 2);
                var next = Lane(done, 300);
                var taken = RollingLane.SideTaken(sides.Select(n => n.Lane), next, done.X, done.Y);
                Check(on is not null && taken == on, $"lane change: at {done} the side lane the truck is on (path {on?.PathId.ToString() ?? "none"}) goes on as the main lane (path {taken?.PathId.ToString() ?? "none"})");
                if (taken is not null)
                {
                    foreach (var n in sides)
                    {
                        n.Release(taken);
                        n.Update(world, taken, taken.Project(done.X, done.Y).s, done.Position.Y,
                                 done.X, done.Y, true, true, 300, 300, 0, ref ids, middle);
                    }
                    Check(sides.Count(n => n.Lane == middle) == 1,
                          "lane change: the previous lane still covers the trailer after the neighbour becomes main");
                }
            }
            finally {File.Delete(sideFile);}
        }
    }

    // Rules checked on hand-built inputs, where the answer follows from the construction.
    static void Synthetic(Action<bool, string> Check)
    {
        // Curves near the truck (distance to it) and their faults: the truck is on the curve nearest to it and on a
        // curve within half a lane; a curve one lane over (3.5 m) is the next lane.
        StartPoint C(int curve, double distance) => new(null, null, 0, curve, true, distance, World.LaneSpacing);
        (string, bool)? Wall = ("runs into a player wall", false), Off = ("misses the route's exit", true);
        int Pick(StartPoint pick, (StartPoint c, (string, bool)? fault)[] curves) =>
            World.Prefer(pick, curves.Select(c => c.c), s => curves.First(c => c.c == s).fault, out _).Lane;
        var near = C(1, 1.0);
        Check(Pick(near, [(near, Off), (C(2, 2.0), null), (C(3, 3.5), null)]) == 2, "prefer: off the route at 1.0 m, the route's curve at 2.0 m (the truck on both): the route's curve");
        Check(Pick(near, [(near, Off), (C(2, 2.4), null), (C(3, 3.5), null)]) == 1, "prefer: off the route at 1.0 m, the route's curves at 2.4 and 3.5 m (beside the truck's lane): the truck's curve");
        Check(Pick(near, [(near, Wall), (C(2, 2.0), Wall), (C(3, 3.5), null)]) == 3, "prefer: walls at 1.0 and 2.0 m, an open curve at 3.5 m: the open curve");
        Check(Pick(near, [(near, Wall), (C(3, 3.9), null)]) == 1, "prefer: a wall at 1.0 m, an open curve at 3.9 m (past half a lane and a wide turn): the nearest curve");
        Check(Pick(near, [(near, null), (C(2, 0.6), null)]) == 1, "prefer: the nearest curve without a fault stays");

        // The main file while no lane starts at the truck, cycle by cycle.
        var loss = new LaneLoss();
        var t0 = new DateTime(2026, 12, 7, 14, 8, 37, 418, DateTimeKind.Utc);
        string Text(LaneLoss.Write? w) => w is null ? "nothing" : $"{(w.Keep ? "lane_lost" : "no_lane")} {JsonSerializer.Serialize(w.Info)}";
        JsonElement Info(LaneLoss.Write w) => JsonSerializer.SerializeToElement(w.Info);
        var w0 = loss.Next(true, "off_lane", 4.2, "outside", 1, 2, t0);
        Check(w0 is {Keep: true} && Info(w0).GetProperty("distance_m").GetDouble() == 4.2 && Info(w0).GetProperty("since").GetString() == "2026-12-07T14:08:37.418Z", $"loss: 4.2 m off with a lane in the file: the lane stays, marked ({Text(w0)})");
        var w1 = loss.Next(true, "off_lane", 4.4, "outside", 1, 2, t0.AddSeconds(.5));
        Check(w1 is null, $"loss: 4.4 m, the same whole metre: nothing new ({Text(w1)})");
        var w2 = loss.Next(true, "off_lane", 5.6, "outside", 1, 2, t0.AddSeconds(1));
        Check(w2 is {Keep: true} && Info(w2).GetProperty("since").GetString() == "2026-12-07T14:08:37.418Z", $"loss: 5.6 m: marked again, since the first cycle ({Text(w2)})");
        var w3 = loss.Next(true, "off_lane", 12.0, "outside", 1, 2, t0.AddSeconds(1.5));
        Check(w3 is {Keep: false} && loss.Keeping == false && Info(w3).GetProperty("since").GetString() == "2026-12-07T14:08:37.418Z", $"loss: 12 m, farther than a lane change takes the truck: the no-lane file ({Text(w3)})");
        var w4 = loss.Next(false, "off_lane", 8.0, "outside", 1, 2, t0.AddSeconds(2));
        Check(w4 is {Keep: false}, $"loss: 8 m with the no-lane file in place: the no-lane file ({Text(w4)})");
        loss.Found();
        Check(loss.Since is null, "loss: a lane again: no state");
        var w5 = loss.Next(true, "no_lane_near", null, "no lane along the heading", 1, 2, t0.AddSeconds(9));
        Check(w5 is {Keep: false} && Info(w5).GetProperty("distance_m").ValueKind == JsonValueKind.Null && Info(w5).GetProperty("since").GetString() == "2026-12-07T14:08:46.418Z", $"loss: no lane along the heading: the no-lane file, a new since ({Text(w5)})");
        loss.Found();
        var w6 = loss.Next(true, "error", null, "map", 1, 2, t0.AddSeconds(10));
        Check(w6 is {Keep: true} && loss.Keeping, $"loss: a failure that says nothing of the truck's place: the lane stays, marked ({Text(w6)})");
    }
}
