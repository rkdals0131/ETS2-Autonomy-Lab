using System.Diagnostics;
using System.IO.Pipes;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Text;
using System.Text.Json;
using System.Text.RegularExpressions;
using System.Globalization;
using TruckLib;
using TruckLib.HashFs;
using TruckLib.Models.Ppd;
using TruckLib.ScsMap;
using TruckLib.Sii;

try
{
    var options = new Dictionary<string, string>();
    for (int i = 0; i < args.Length; ++i)
    {
        if (!args[i].StartsWith("--")) throw new ArgumentException("Options require --name value pairs");
        // Options without a value.
        if (args[i] is "--follow" or "--game-route" or "--plan-route" or "--sdmap-build" or "--route-selftest" or "--export-lane-graph" or "--game-route-selftest" or "--junction-selftest" or "--sign-selftest" or "--export-yard" or "--export-surface" or "--surface-cells" or "--yard-selftest" or "--follow-selftest" or "--force") {options[args[i]] = "1"; continue;}
        if (i + 1 == args.Length) throw new ArgumentException($"{args[i]} requires a value");
        options.Add(args[i], args[++i]);
    }
    double Number(string name, double fallback, double min = double.Epsilon)
    {
        double value = options.TryGetValue(name, out var text) ? double.Parse(text, CultureInfo.InvariantCulture) : fallback;
        if (!double.IsFinite(value) || value < min) throw new ArgumentException($"{name} must be a finite number >= {min}");
        return value;
    }
    // ParseRoute on synthetic memory images; needs neither the game nor its files.
    if (options.ContainsKey("--game-route-selftest")) return GameRoute.SelfTest();
    if (options.ContainsKey("--yard-selftest")) return YardExport.SelfTest(options.GetValueOrDefault("--game") ?? Environment.GetEnvironmentVariable("ETS2_DIR"));
    string game = options.GetValueOrDefault("--game") ?? Environment.GetEnvironmentVariable("ETS2_DIR")
        ?? throw new ArgumentException("Pass --game <ETS2 install directory> or set ETS2_DIR");
    if (options.TryGetValue("--audit-looks", out var audit))
    {
        using var all = new World(game);
        Audit.Run(all, audit);
        return 0;
    }
    if (JunctionEvents.Handles(options)) return JunctionEvents.SelfTest(options, game);
    if (FollowCheck.Handles(options)) return FollowCheck.SelfTest(options, game);
    if (LaneGraphExport.Handles(options)) return LaneGraphExport.Run(options, game);
    if (RouteCli.Handles(options)) return RouteCli.Run(options, game);
    if (SemaphoreDump.Handles(options)) return SemaphoreDump.Run(options, game);
    if (JunctionDump.Handles(options)) return JunctionDump.Run(options, game);
    if (SpeedLimits.Handles(options)) return SpeedLimits.Run(options, game);
    if (YardExport.Handles(options)) return YardExport.Run(options, game);
    double distance = Number("--distance-m", FollowState.Distance);
    bool follow = options.ContainsKey("--follow");
    // Rolling mode: extend once less than extend-below is left ahead, drop points keep-behind past the truck.
    double extendBelow = ExtendBelow(distance), keepBehind = Number("--keep-behind-m", 300, 0), period = Number("--period-s", .5);
    // Follow: the map around the truck for Foxglove (<out>.scene.json); 0 turns it off. Wide:
    // the hud draws a smaller radius around the truck from it until the next rewrite.
    double sceneRadius = Number("--scene-radius-m", 180, 0);
    string? snapshotSource = options.GetValueOrDefault("--snapshot");
    string output = options.GetValueOrDefault("--out", Path.Combine(Environment.CurrentDirectory, "bridge", "recordings", "gt-path", "current-lane.json"));
    Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(output))!);
    // "-" reads one snapshot JSON per stdin line (offline follow replay); a file is re-read every cycle.
    // poseTimeS: the last snapshot's t_s (s; the simulator's or the recording's clock), null without one.
    double? poseTimeS = null;
    (Vector3 position, Vector3 forward)? Placement()
    {
        string? text = null;
        if (snapshotSource == "-") {do text = Console.In.ReadLine(); while (text is not null && text.Trim().Length == 0); if (text is null) return null;}
        else if (snapshotSource is not null) text = File.ReadAllText(snapshotSource);
        using var snapshot = text is null ? ReadSnapshot() : JsonDocument.Parse(text);
        var state = snapshot.RootElement;
        poseTimeS = state.TryGetProperty("t_s", out var t) && t.ValueKind == JsonValueKind.Number && double.IsFinite(t.GetDouble()) ? t.GetDouble() : null;
        if (state.TryGetProperty("snapshot", out var nested)) state = nested;
        if (!state.TryGetProperty("sdk", out var sdk) || !sdk.TryGetProperty("truck.world.placement", out var entry) || !entry.TryGetProperty("value", out var placement))
            throw new InvalidOperationException("No truck placement in the snapshot (game loading, in a menu or not driving)");
        var xyz = placement.GetProperty("position_m");
        double heading = placement.GetProperty("euler_rotations")[0].GetDouble() * Math.Tau;
        return (new Vector3(xyz[0].GetSingle(), xyz[1].GetSingle(), xyz[2].GetSingle()), new Vector3(-(float)Math.Sin(heading), 0, -(float)Math.Cos(heading)));
    }
    double ExtendBelow(double distance) => Number("--extend-below-m", Math.Max(Math.Min(600, distance), distance - FollowState.Extension));
    if (follow && snapshotSource == "-" && options.TryGetValue("--serve", out var pipeName)) return Serve(pipeName);
    // stdin holds the first placement already: its map sectors open together with the archives.
    (Vector3 position, Vector3 forward)? initial = snapshotSource == "-" && (follow || !options.ContainsKey("--from")) ? Placement() ?? throw new InvalidOperationException("No snapshot on stdin") : null;
    using var world = new World(game, initial?.position);
    if (options.TryGetValue("--route", out var routeFile)) world.Route = RouteGuide.Load(routeFile);
    // One-shot from a map position: --from x,y,heading_deg (ROS world, heading counter-clockwise
    // from +x; the height is the nearest road's, as --export-lane-graph does).
    if (!follow && options.TryGetValue("--from", out var fromText))
    {
        var v = fromText.Split(',').Select(t => double.Parse(t, CultureInfo.InvariantCulture)).ToArray();
        double h = (v.Length > 2 ? v[2] : 0) * Math.PI / 180;
        var at = new Vector3((float)v[0], 0, -(float)v[1]);
        at.Y = world.GroundHeight(at) ?? throw new InvalidOperationException("No road near --from");
        initial = (at, new Vector3((float)Math.Cos(h), 0, -(float)Math.Sin(h)));
    }
    for (string? waiting = null; initial is null; )
    {
        try {initial = Placement() ?? throw new InvalidOperationException("No snapshot on stdin");}
        catch (Exception ex) when (follow && snapshotSource != "-")
        {
            // A resident provider may start before the game: wait for the first placement.
            if (ex.Message != waiting) Console.WriteLine(JsonSerializer.Serialize(new {revision = 0, path_id = 0, updated = false, error = ex.Message}));
            waiting = ex.Message;
            Thread.Sleep(TimeSpan.FromSeconds(period));
        }
    }
    var first = initial.Value;
    world.Preload(first.position);
    if (!follow)
    {
        var lane = RollingLane.Start(world, first.position, first.forward, 1);
        lane.Fill(distance);
        lane.Write(output, 1);
        var o = lane.Origin;
        Console.WriteLine(RouteGuide.Status(world, lane, JsonSerializer.Serialize(new {output, start_item = o.Road is not null ? "road" : "prefab", road_uid = o.Road?.Uid.ToString("x"), road_type = o.Road?.RoadType.ToString(), lane_index = o.Lane,
            road_direction = o.Road is null ? null : o.Increasing ? "forward" : "backward", prefab_uid = o.Prefab?.Uid.ToString("x"), prefab_model = o.Prefab?.Model.ToString(), prefab_curve = o.Road is null ? o.Lane : (int?)null,
            projection_distance_m = o.Distance, lane_width_m = lane.Width, point_count = lane.Points.Count, length_m = lane.EndS, end_reason = lane.EndReason, prefabs = lane.Walker.PrefabCount,
            junction_choices = lane.Walker.Choices, events = lane.Events.Count, max_join_m = lane.Walker.MaxJoin, max_join_turn_deg = lane.Walker.MaxJoinTurn, blends = lane.Walker.Blends, max_blend_m = lane.Walker.MaxBlend, sectors = world.Sectors,
            speed_history = lane.SpeedHistoryNote})));
        return 0;
    }
    return Follow(world, first, output, distance, sceneRadius, extendBelow);

    // --follow --snapshot - --serve <pipe name>: follows one after another on the same archives and definitions. A client
    // of the named pipe sends a request line ({"out", "route", "log", "distance_m", "scene_radius_m"}: the arguments of a
    // one-follow start), then the placements as on stdin, and ends its follow by closing the pipe. Each follow starts from
    // the map state of a fresh start (World.Reset).
    int Serve(string pipeName)
    {
        World? world = null;
        var (stdin, stdout, stderr) = (Console.In, Console.Out, Console.Error);
        var utf8 = new UTF8Encoding(false);
        try
        {
            // A client that leaves breaks the pipe under the last flush: that ends its follow, not the server.
            for (;;) try {Client();} catch (IOException ex) {stderr.WriteLine($"pipe: {ex.Message}");}
        }
        finally {world?.Dispose();}

        void Client()
        {
            using var pipe = new NamedPipeServerStream(pipeName, PipeDirection.InOut, 1, PipeTransmissionMode.Byte);
            pipe.WaitForConnection();
            using var reader = new StreamReader(pipe, utf8, false, 4096, leaveOpen: true);
            using var writer = new StreamWriter(pipe, utf8, 4096, leaveOpen: true) {AutoFlush = true};
            if (reader.ReadLine() is not string line) return;
            using var request = JsonDocument.Parse(line);
            var r = request.RootElement;
            string Text(string name) => r.TryGetProperty(name, out var v) && v.ValueKind == JsonValueKind.String ? v.GetString() ?? "" : "";
            string runOutput = Text("out");
            if (runOutput.Length == 0) throw new IOException("The request has no \"out\"");
            Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(runOutput))!);
            using var log = new StreamWriter(Text("log") is {Length: > 0} logFile ? logFile : runOutput + ".provider.log", false, utf8) {AutoFlush = true};
            Console.SetIn(reader);Console.SetOut(writer);Console.SetError(log);
            try
            {
                double runDistance = r.TryGetProperty("distance_m", out var d) ? d.GetDouble() : FollowState.Distance, runScene = r.GetProperty("scene_radius_m").GetDouble();
                if (!double.IsFinite(runDistance) || runDistance <= 0 || !double.IsFinite(runScene) || runScene < 0) throw new ArgumentException("distance_m > 0 and scene_radius_m >= 0");
                var start = Placement() ?? throw new InvalidOperationException("No snapshot on stdin");
                if (world is null) world = new World(game, start.position);
                else world.Reset(start.position);
                world.Route = Text("route") is {Length: > 0} route ? RouteGuide.Load(route) : null;
                world.Preload(start.position);
                Follow(world, start, runOutput, runDistance, runScene, ExtendBelow(runDistance));
            }
            catch (Exception ex) {Console.Error.WriteLine(ex.Message);}
            finally {Console.SetIn(stdin);Console.SetOut(stdout);Console.SetError(stderr);}
        }
    }

    int Follow(World world, (Vector3 position, Vector3 forward) first, string output, double distance, double sceneRadius, double extendBelow)
    {
        var state = new FollowState(world, output, distance, sceneRadius, extendBelow, keepBehind);
        // The game's GPS route (<out>.route.json), read from the running game; not in replay. Every
        // revision written also goes to <out>.route-history.jsonl (one line each, started anew here).
        using var gameRoute = options.ContainsKey("--game-route") && snapshotSource != "-" ? new GameRoute(FollowState.SidePath(output, "route"), Path.ChangeExtension(FollowState.SidePath(output, "route-history"), ".jsonl")) : null;
        for (var placement = first; ; )
        {
            long started = Stopwatch.GetTimestamp();
            state.Step(placement, poseTimeS, started, gameRoute, snapshotSource == "-");
            if (snapshotSource != "-") Thread.Sleep(TimeSpan.FromSeconds(Math.Max(0, period - Stopwatch.GetElapsedTime(started).TotalSeconds)));
            while (true)
            {
                try {var next = Placement(); if (next is null) return 0; placement = next.Value; break;}
                catch (Exception ex) when (snapshotSource != "-")
                {
                    // The game may be paused, loading or closed: keep the last file and retry.
                    state.ReportError(ex);
                    Thread.Sleep(TimeSpan.FromSeconds(period));
                }
            }
        }
    }
}
catch (Exception ex) {Console.Error.WriteLine(ex.Message);return 1;}


static JsonDocument ReadSnapshot()
{
    using var pipe = new NamedPipeClientStream(".", "ot", PipeDirection.InOut, PipeOptions.Asynchronous);
    pipe.Connect(3000);
    using var timeout = new CancellationTokenSource(TimeSpan.FromSeconds(3));
    var request = Encoding.UTF8.GetBytes("{\"cmd\":\"snapshot\"}\n");
    pipe.WriteAsync(request, timeout.Token).AsTask().GetAwaiter().GetResult();
    using var reader = new StreamReader(pipe, Encoding.UTF8, false, 4096, leaveOpen: true);
    using var reply = JsonDocument.Parse(reader.ReadLineAsync(timeout.Token).AsTask().GetAwaiter().GetResult() ?? throw new IOException("Core closed the pipe"));
    if (!reply.RootElement.GetProperty("ok").GetBoolean()) throw new IOException(reply.RootElement.GetProperty("error").GetString());
    return JsonDocument.Parse(reply.RootElement.GetProperty("result").GetRawText());
}


// 파일·표준 입력과 도시 DLL이 같은 차로 추적 상태를 한 주기씩 갱신한다.
// DLL에서는 변경된 지도 자료를 콜백으로 직접 전달한다.
sealed class FollowState(World world, string output, double distance, double sceneRadius, double extendBelow, double keepBehind,
                         Action<string, object?>? publish = null)
{
    // The planner's route range always lies ahead; each extension adds this much lane.
    public const double Extension = 400, Distance = RouteAhead.Horizon + Extension;
    public static string SidePath(string output, string side) => Path.Combine(Path.GetDirectoryName(Path.GetFullPath(output))!, Path.GetFileNameWithoutExtension(output) + "." + side + Path.GetExtension(output));
    // inFile: the lane the main file holds (null: none of this run, or the no-lane file).
    RollingLane? rolling = null, inFile = null;
    int revision = 0, pathId = 0;
    bool unwritten = false;
    string? lastError = null;
    LaneLoss loss = new LaneLoss();
    (int path, ulong prefab) held = default;
    // Follow mode also keeps the same-direction lane on each side (<out>.left.json,
    // <out>.right.json; no file without one) for the driver's lane change by turn signal
    // and for re-acquiring the lane the driver changed to before this lane resets.
    readonly Neighbour[] sides = new[] {new Neighbour(-1, publish is null ? SidePath(output, "left") : "-1", publish), new Neighbour(1, publish is null ? SidePath(output, "right") : "1", publish)};
    readonly Scene? scene = sceneRadius > 0 ? new Scene(publish is null ? SidePath(output, "scene") : "2", sceneRadius, publish) : null;

    // 속도 제한과 재탐색 타이머, 아직 발행하지 않은 차로까지 분기한다.
    public FollowState Fork(World view, Action<string, object?> send)
    {
        var copy = new FollowState(view, output, distance, sceneRadius, extendBelow, keepBehind, send)
        {
            rolling = rolling?.Fork(view), revision = revision, pathId = pathId, unwritten = unwritten,
            lastError = lastError, held = held, loss = loss.Fork()
        };
        copy.inFile = ReferenceEquals(inFile, rolling) ? copy.rolling : inFile?.Fork(view);
        for (int i = 0; i < sides.Length; ++i) copy.sides[i] = sides[i].Fork(view, send);
        if (scene is not null) copy.scene!.CopyFrom(scene);
        return copy;
    }

    public void ReportError(Exception ex)
    {
        if (ex.Message != lastError) Console.WriteLine(JsonSerializer.Serialize(new {revision, path_id = pathId, updated = false, error = ex.Message}));
        lastError = ex.Message;
    }

    public void Step((Vector3 position, Vector3 forward) placement, double? poseTimeS, long started, GameRoute? gameRoute, bool report)
    {
        bool updated = false, reset = false;
        string? error = null;
        (double s, double distance) projection = (0, 0);
        try
        {
            world.Swap();
            var (x, y) = ((double)placement.position.X, -(double)placement.position.Z);
            var heading = ((double)placement.forward.X, -(double)placement.forward.Z);
            if (rolling is not null) projection = rolling.Project(x, y, heading);
            // A new revision of the route file: the published lane was walked with the route it had
            // then, and a lane that does not go on (loop, road end) was never walked again. Every cycle
            // reads a changed file.
            bool routeChanged = world.Route?.Refresh() == true;
            RollingLane? rewalked = null, former = null;
            if (routeChanged && (world.Route!.Count > 0 || world.Route.Last is not null) && rolling is not null && rolling.Holds(projection))
                rewalked = RollingLane.RouteRewalk(world, rolling, projection, placement.position, placement.forward, pathId + 1, distance);
            if (rolling is not null && projection.distance > rolling.Width * .75 && rolling.Holds(projection) && rolling.TurnAt(projection.s) is {} turn && held != (rolling.PathId, turn.Prefab))
            {
                held = (rolling.PathId, turn.Prefab);
                MapLog.Error.WriteLine($"path {rolling.PathId}: kept with the truck {projection.distance:F2} m off it in prefab {turn.Prefab:x}, where it turns {turn.Turn:F0} deg (up to {rolling.Width * .75 + Lane.WideTurn:F2} m)");
            }
            // Off the published lane (lane change, other road, end passed): start a new path here.
            if (rolling is null || !rolling.Holds(projection))
            {
                // A lane change or a turn off the published lane: the new path keeps the speed state of the lane
                // left at the truck (the history behind the new start can run back where lanes join).
                var seed = rolling is not null && projection.distance <= rolling.Width * 2 ? rolling.SpeedStateAt(projection.s) : null;
                var previous = rolling;
                rolling = null;
                var booth = previous is not null && projection.distance <= previous.Width * 2
                    ? previous.BoothAhead(projection.s) : null;
                var next = RollingLane.Start(world, placement.position, placement.forward, pathId + 1, seed, booth);
                next.Fill(distance);
                if (next.Points.Count < 2) throw new NoLaneException("lane_ends_here", $"The lane at the truck ends at once ({next.EndReason})", next.Origin.Distance);
                // The side lane the truck moved onto goes on as the main lane under its own path_id when the
                // lane started at the truck is that lane and goes the same way.
                if (RollingLane.SideTaken(sides.Select(s => s.Lane), next, x, y) is {} taken)
                {
                    MapLog.Error.WriteLine($"path {taken.PathId}: the side lane the truck is on ({taken.Project(x, y, heading).distance:F2} m) goes on as the main lane");
                    foreach (var side in sides) side.Release(taken);
                    if (!routeChanged) former = previous;
                    rolling = taken;
                }
                else {rolling = next;++pathId;}
                projection = rolling.Project(x, y, heading);
                updated = reset = true;
            }
            else if (rewalked is not null)
            {
                // The new route changes the way ahead: the lane walked again from the truck replaces it.
                rolling = rewalked;++pathId;
                projection = rolling.Project(x, y, heading);
                updated = reset = true;
            }
            else if (rolling.Extendable && rolling.EndS - projection.s < extendBelow)
            {
                rolling.Fill(projection.s + distance);
                rolling.Trim(projection.s - keepBehind);
                updated = true;
            }
            if (updated) {++revision;unwritten = true;}
            if (unwritten)
                try {rolling.Write(output, revision, publish: publish);unwritten = false;inFile = rolling;}
                catch (InvalidOperationException) {unwritten = false;throw;}
            double clockS = poseTimeS ?? Stopwatch.GetTimestamp() / (double)Stopwatch.Frequency;
            foreach (var side in sides) side.Update(world, rolling, projection.s, placement.position.Y, x, y, updated, reset, distance, keepBehind, clockS, ref pathId, former);
            // The sectors the next cycles need: around the truck, 1.2 km along its heading, and the
            // published lane's end and 600 m on along its last direction (an extension reaches
            // about 400 m past the end; on a curving road the heading misses it).
            var end = rolling.Points[^1];var before = rolling.Points[Math.Max(0, rolling.Points.Count - 6)];
            double ex = end.X - before.X, ey = end.Y - before.Y, el = Math.Max(1e-6, Math.Sqrt(ex * ex + ey * ey));
            world.Prefetch(placement.position, placement.position + placement.forward * 1200, [placement.position + placement.forward * 600, placement.position + placement.forward * 1200,
                new Vector3((float)end.X, placement.position.Y, -(float)end.Y),
                new Vector3((float)(end.X + ex / el * 600), placement.position.Y, -(float)(end.Y + ey / el * 600))]);
        }
        catch (Exception ex)
        {
            error = ex.Message;
            // No lane starts at the truck: the main file says so (LaneLoss).
            if (rolling is null)
            {
                var none = ex as NoLaneException;
                if (loss.Next(inFile is not null, none?.Reason ?? "error", none?.Distance, ex.Message, placement.position.X, -placement.position.Z, DateTime.UtcNow) is {} write)
                    try
                    {
                        if (write.Keep) inFile!.Write(output, ++revision, write.Info, publish);
                        else {RollingLane.WriteNone(output, ++revision, write.Info, publish);inFile = null;}
                    }
                    catch (Exception io) when (io is IOException or UnauthorizedAccessException or InvalidOperationException) {MapLog.Error.WriteLine($"no lane file: {io.Message}");loss.Retry();}
                if (!loss.Keeping) foreach (var side in sides) side.Clear();
            }
        }
        if (rolling is not null) loss.Found();
        // The scene apart from the lane: it is drawn also off the mapped lanes (yard, parking),
        // and a scene failure never stops the lane files.
        (bool written, double ms, int items)? sceneUpdate = null;
        if (scene is not null)
            try {sceneUpdate = scene.Update(world, placement.position);scene.LastError = null;}
            catch (Exception ex) {if (ex.Message != scene.LastError) MapLog.Error.WriteLine($"scene: {ex.Message}");scene.LastError = ex.Message;}
        (bool written, int items)? routeUpdate = null;
        if (gameRoute is not null)
            try {routeUpdate = gameRoute.Update();gameRoute.LastError = null;}
            catch (Exception ex) {if (ex.Message != gameRoute.LastError) MapLog.Error.WriteLine($"game route: {ex.Message}");gameRoute.LastError = ex.Message;}
        // Replay mode reports every cycle so the driver can step in lockstep.
        if (publish is null && (updated || routeUpdate?.written == true || report || (error is not null && error != lastError)))
            Console.WriteLine(RouteGuide.Status(world, rolling, JsonSerializer.Serialize(new {revision, path_id = rolling?.PathId, updated, reset, start_s = rolling?.StartS, end_s = rolling?.EndS, truck_s = rolling is null ? (double?)null : projection.s,
                ahead_m = rolling is null ? (double?)null : rolling.EndS - projection.s, offset_m = rolling is null ? (double?)null : projection.distance, point_count = rolling?.Points.Count,
                end_reason = rolling?.EndReason, prefabs = rolling?.Walker.PrefabCount, left_path_id = sides[0].Lane?.PathId, right_path_id = sides[1].Lane?.PathId, sectors = world.Sectors, elapsed_ms = Stopwatch.GetElapsedTime(started).TotalMilliseconds,
                scene_written = sceneUpdate?.written, scene_ms = sceneUpdate?.ms, scene_items = sceneUpdate?.items, route_written = routeUpdate?.written, route_nodes = routeUpdate?.items, error, lost_since = loss.Since})));
        lastError = error;
    }
}

// Lateral lane centres of a road look in the road frame (x right of the road direction).
// Forward: traffic runs in the road direction. Drivable: not a tram/rail lane.
record LaneGeometry(float[] Centers, bool[] Forward, float[] Widths, bool[] Drivable, string[] Types)
{
    // Drivable lanes carrying traffic in the travel direction, ordered from the left of travel.
    public int[] Lanes(bool increasing) => Enumerable.Range(0, Centers.Length).Where(i => Drivable[i] && Forward[i] == increasing)
        .OrderBy(i => increasing ? Centers[i] : -Centers[i]).ToArray();
    public string Describe() => string.Join(' ', Enumerable.Range(0, Centers.Length).Select(i => $"{Centers[i]:+0.00;-0.00}{(Forward[i] ? "F" : "B")}{(Drivable[i] ? "" : "*")}"));
}

// The road look unit attributes the lane model reads (World.Build, LaneLess, Invisible). SII road look units give
// lanes_left/right as lists of traffic lane pointers, road_offset as a number, lane_offsets_left/right as lists of
// float pairs (x first) and invisible as a bool. Error: the message reading them failed with.
sealed record LookDef(string[] Left, string[] Right, bool LeftEmpty, bool RightEmpty, float Offset, float[] OffsetsLeft, float[] OffsetsRight,
    bool TemplateLeft, bool Invisible, string? Error, bool ErrorIsInvalidOperation)
{
    public static LookDef Of(Unit unit)
    {
        bool Empty(string name) => !unit.Attributes.TryGetValue(name, out var v) || v is System.Collections.ICollection {Count: 0};
        string[] Types(string name) => unit.Attributes.TryGetValue(name, out var v) && v is System.Collections.IEnumerable list && v is not string
            ? list.Cast<object>().Select(o => o is LinkPointer lp ? lp.Value.ToString() : o?.ToString() ?? "").ToArray() : [];
        float Float(string name) => unit.Attributes.TryGetValue(name, out var v) ? Convert.ToSingle(v, CultureInfo.InvariantCulture) : 0;
        float[] Offsets(string name) => unit.Attributes.TryGetValue(name, out var v) && v is System.Collections.IList list
            ? list.Cast<object>().Select(o => o switch {Vector2 p => p.X, ITuple t => Convert.ToSingle(t[0], CultureInfo.InvariantCulture), _ => 0f}).ToArray() : [];
        bool leftEmpty = Empty("lanes_left"), rightEmpty = Empty("lanes_right"), templateLeft = unit.Attributes.ContainsKey("template_left");
        bool invisible = unit.Attributes.TryGetValue("invisible", out var shown) && shown is true;
        try
        {
            var left = Types("lanes_left");var right = Types("lanes_right");
            float offset = Float("road_offset");
            var offsetsLeft = Offsets("lane_offsets_left");var offsetsRight = Offsets("lane_offsets_right");
            return new(left, right, leftEmpty, rightEmpty, offset, offsetsLeft, offsetsRight, templateLeft, invisible, null, false);
        }
        catch (Exception ex) {return new([], [], leftEmpty, rightEmpty, 0, [], [], templateLeft, invisible, ex.Message, ex is InvalidOperationException);}
    }
    public static void Write(BinaryWriter w, List<(string Name, LookDef Look)> looks)
    {
        w.Write(looks.Count);
        foreach (var (name, l) in looks)
        {
            w.Write(name);DefCache.Strings(w, l.Left);DefCache.Strings(w, l.Right);w.Write(l.LeftEmpty);w.Write(l.RightEmpty);w.Write(l.Offset);
            DefCache.Floats(w, l.OffsetsLeft);DefCache.Floats(w, l.OffsetsRight);w.Write(l.TemplateLeft);w.Write(l.Invisible);
            w.Write(l.Error is not null);if (l.Error is not null) w.Write(l.Error);w.Write(l.ErrorIsInvalidOperation);
        }
    }
    public static List<(string Name, LookDef Look)> Read(BinaryReader r)
    {
        var looks = new List<(string, LookDef)>();
        for (int n = r.ReadInt32(), i = 0; i < n; ++i)
        {
            string name = r.ReadString();
            var left = DefCache.Strings(r);var right = DefCache.Strings(r);bool leftEmpty = r.ReadBoolean(), rightEmpty = r.ReadBoolean();float offset = r.ReadSingle();
            var offsetsLeft = DefCache.Floats(r);var offsetsRight = DefCache.Floats(r);bool templateLeft = r.ReadBoolean(), invisible = r.ReadBoolean();
            string? error = r.ReadBoolean() ? r.ReadString() : null;
            looks.Add((name, new(left, right, leftEmpty, rightEmpty, offset, offsetsLeft, offsetsRight, templateLeft, invisible, error, r.ReadBoolean())));
        }
        return looks;
    }
}

// Where a new path starts: on a road lane (Road set, Lane = lane index) or on a prefab
// navigation curve (Prefab set, Lane = curve index).
record StartPoint(Road? Road, Prefab? Prefab, float T, int Lane, bool Increasing, double Distance, float Width, float Allowance = 0);

sealed class NoLaneException(string reason, string message, double? distance) : InvalidOperationException(message)
{
    public string Reason => reason;
    public double? Distance => distance;
}

// What the main lane file says while no lane starts at the truck (follow). The published lane stays, with the state
// in its lane_lost field, while the truck is within OffRoad of the nearest lane along its heading (between two lanes
// for a cycle or two, the edge of a wide turn) or the failure says nothing of the truck's place (reason "error");
// otherwise, and with no lane of this run in the file, the no-lane file says it (no_lane). A file is written when the
// choice, the reason or the distance in whole metres changes. Since: the first cycle without a lane (UTC).
sealed class LaneLoss
{
    public sealed record Write(bool Keep, object Info);
    string? state;
    public string? Since {get; private set;}
    public bool Keeping {get; private set;}
    public Write? Next(bool published, string reason, double? distance, string detail, double x, double y, DateTime utc)
    {
        Since ??= utc.ToString("yyyy-MM-ddTHH:mm:ss.fffZ", CultureInfo.InvariantCulture);
        Keeping = published && (distance is double d ? d <= Lane.OffRoad : reason == "error");
        string key = $"{Keeping}:{reason}:{distance:F0}";
        if (key == state) return null;
        state = key;
        return new(Keeping, new {reason, distance_m = distance is double m ? Math.Round(m, 1) : (double?)null, truck = new[] {Math.Round(x, 2), Math.Round(y, 2)}, since = Since, detail});
    }
    // The write failed: the next cycle writes again.
    public void Retry() => state = null;
    public LaneLoss Fork() => (LaneLoss)MemberwiseClone();
    public void Found() {state = null;Since = null;Keeping = false;}
}

// Installed map assets: road looks, prefab descriptors and the loaded map sectors of the
// base map and every installed map DLC (dlc_east, dlc_fr, dlc_north, ...).
sealed class World : IDisposable
{
    public const float LaneSpacing = 4.5f;      // AI lane grid of every road look (see README)
    const float LocateMargin = Map.SectorSize;
    const string BaseMap = "base_map.scs";
    readonly List<IHashFsReader> archives = new();
    readonly string defKey, cacheKey;
    readonly AssetLoader fs, mapFs;
    readonly Dictionary<string, LookDef> looks = new();
    readonly Dictionary<string, string> prefabPaths = new();
    readonly Dictionary<string, LaneGeometry> geometries = new();
    readonly Dictionary<string, string> unsupported = new();
    readonly Dictionary<string, PrefabDescriptor?> descriptors = new();
    readonly Dictionary<string, string> modelPaths = new();
    readonly Dictionary<string, Vector3?> compOff = new();
    Dictionary<string, bool>? lightProfiles;
    readonly Dictionary<string, string[]> profileSlots = new();
    HashSet<SectorCoordinate> loaded = new();
    // DLL 안에서는 설치 파일과 같은 구역의 읽기 전용 결과를 한 번만 연다.
    // 열린 구역, 경로와 차로 추적 상태는 차량마다 따로 둔다.
    sealed record Region(Map Map, ItemIndex Index, SpeedIndex Signs, PlayerLimiters Walls);
    Dictionary<string, Region>? regions;

    public World SimulationView()
    {
        if (regions is null)
        {
            PrefabPaths();
            _ = SpeedRules;
            TrafficLightProfile("");
            limiterSchemes = PlayerLimiters.Schemes(this);
            regions = new();
        }
        var view = (World)MemberwiseClone();
        view.loaded = new(loaded);
        if (pendingSectors is not null) view.pendingSectors = new(pendingSectors);
        view.attached = new(attached);
        view.Route = Route?.Fork();
        return view;
    }

    public Map Map {get; private set;} = new();
    public RouteGuide? Route;   // --route: the exits to take at prefabs on the planned route
    // Roads and prefabs by 64 m cell of the current map, for Locate (it scanned every road).
    ItemIndex index = ItemIndex.Empty;
    // Background loading: a reopen took 0.7-2.4 s inside a follow cycle (2026-10-21; a lane
    // reset after a lane change then waited for it). The map for the sectors around the truck
    // and ahead is opened on its own archive readers while the loop runs, and swapped in at
    // the start of a cycle (items are kept by UID, so a swap is like any reopen).
    readonly List<string> mapPaths = new();
    List<IHashFsReader> currentReaders = new();   // readers of a background-opened Map (none: mapFs)
    Task<(Map Map, ItemIndex Index, PlayerLimiters? Limiters, List<IHashFsReader> Readers, long Ms)>? pending;
    HashSet<SectorCoordinate>? pendingSectors;
    int opens, pendingOpens;
    public int Sectors => loaded.Count;
    public IReadOnlyDictionary<string, LookDef> Looks => looks;
    // preload: the first placement when it is known before the archives open; its sectors open with them.
    public readonly ServiceClearance Clearance;
    readonly Lazy<List<ServiceApproach>> approaches;
    (ulong Last, Vector2 Goal, ServiceApproach? Entry)? approachCache;
    public ServiceApproach? DestinationEntry()
    {
        if (Route?.Last is not {} last || Route.Goal is not Vector2 goal) return null;
        if (approachCache is {} cached && cached.Last == last.Uid && cached.Goal == goal) return cached.Entry;
        var entry = approaches.Value.Where(a => last.Uid == a.Site.Prefab ||
                a.Spots.Any(s => Vector2.Distance(goal, s) <= LaneSpacing / 2))
            .MinBy(a => a.Spots.Min(s => Vector2.DistanceSquared(goal, s)));
        approachCache = (last.Uid, goal, entry);
        return entry;
    }
    public ServiceApproach? Approach(ulong item) => DestinationEntry() is {} entry && entry.Item == item ? entry : null;
    public World(string game, Vector3? preload = null)
    {
        Clearance = new(game);approaches = new(() => ServiceApproach.Read(game));
        var watch = Stopwatch.StartNew();
        // DLC archives override base ones (first match wins in AssetLoader); only archives
        // with map sectors, world definitions or their prefab/road models are kept open.
        var maps = new List<IHashFsReader>();var assets = new List<IHashFsReader>();var keyParts = new List<string>();var stamps = new List<string>();
        // Every archive is opened at once (each reads its own file table); the lists keep the file order.
        var dlcFiles = Directory.GetFiles(game, "dlc_*.scs").Order(StringComparer.Ordinal).ToArray();
        var dlcOpens = dlcFiles.Select(file => Task.Run(() =>
        {
            try {return (Reader: (IHashFsReader?)HashFsReader.Open(file), Error: (string?)null);}
            catch (Exception ex) {return (null, ex.Message);}
        })).ToArray();
        string[] baseNames = ["def.scs", BaseMap, "base_share.scs", "base.scs"];
        var baseOpens = baseNames.Select(name => Task.Run(() => (IHashFsReader)HashFsReader.Open(Path.Combine(game, name)))).ToArray();
        for (int i = 0; i < dlcFiles.Length; ++i)
        {
            var file = dlcFiles[i];
            stamps.Add(Stamp(file));
            var (opened, error) = dlcOpens[i].GetAwaiter().GetResult();
            if (opened is not {} reader) {MapLog.Error.WriteLine($"{Path.GetFileName(file)}: {error}");continue;}
            bool map = reader.DirectoryExists("/map/europe"), def = reader.DirectoryExists("/def/world");
            if (!map && !def && !reader.DirectoryExists("/prefab2") && !reader.DirectoryExists("/prefab") && !reader.DirectoryExists("/road_template")) {reader.Dispose();continue;}
            archives.Add(reader);assets.Add(reader);
            if (map) {maps.Add(reader);mapPaths.Add(file);}
            if (def) keyParts.Add(Stamp(file));
        }
        var dlcs = archives.Count;
        mapPaths.Add(Path.Combine(game, BaseMap));
        if (preload is {} first) Load(Wanted([first], LocateMargin), null);
        for (int i = 0; i < baseNames.Length; ++i)
        {
            var name = baseNames[i];
            var reader = baseOpens[i].GetAwaiter().GetResult();
            archives.Add(reader);assets.Add(reader);
            stamps.Add(Stamp(Path.Combine(game, name)));
            if (name == BaseMap) maps.Add(reader);
            if (name == "def.scs") keyParts.Insert(0, Stamp(Path.Combine(game, name)));
        }
        defKey = string.Join(';', keyParts);
        cacheKey = DefCache.Key(game, stamps);
        fs = new AssetLoader(assets.ToArray());
        mapFs = new AssetLoader(maps.ToArray());
        foreach (var (name, look) in DefCache.Load("road-look-cache.bin", cacheKey, ParseLooks, LookDef.Write, LookDef.Read)) looks[name] = look;
        MapLog.Error.WriteLine($"archives: {dlcs} dlc ({maps.Count - 1} with map sectors), {looks.Count} road look units in {watch.ElapsedMilliseconds} ms");
    }
    List<(string Name, LookDef Look)> ParseLooks()
    {
        var parsed = new Dictionary<string, LookDef>();
        foreach (var file in fs.GetFiles("/def/world/").Where(f => Path.GetFileName(f).StartsWith("road_look") && f.EndsWith(".sii")).Order(StringComparer.Ordinal))
        foreach (var unit in SiiFile.Open(file, fs).Units) parsed[unit.Name] = LookDef.Of(unit);
        return parsed.Select(kv => (kv.Key, kv.Value)).ToList();
    }
    // The speed rule tables of the installed definitions (SpeedLimits.cs).
    public SpeedRules.Tables SpeedTables() => DefCache.Load("speed-rule-cache.bin", cacheKey, () => SpeedRules.Tables.Parse(this), (w, t) => t.Write(w), SpeedRules.Tables.Read);
    static string Stamp(string file) {var info = new FileInfo(file);return $"{info.Name}:{info.Length}:{info.LastWriteTimeUtc.Ticks}";}
    // Prefab unit -> .ppd path, read when the lane first reaches a prefab. Parsing the
    // prefab SII takes about 5 s, so the table is cached beside the provider build,
    // keyed by the installed def.scs and definition-carrying DLC archives (size, time).
    Dictionary<string, string> PrefabPaths() => UnitTable(prefabPaths, "prefab_desc", "prefab-desc-cache.json", "prefab definitions");
    // Prefab unit -> model .pmd path (model_desc), only for the yard files' marker (comp_off); its own cache file.
    Dictionary<string, string> ModelPaths() => UnitTable(modelPaths, "model_desc", "prefab-model-cache.json", "prefab models");
    public string? ModelPath(Prefab prefab) => ModelPaths().GetValueOrDefault("prefab." + prefab.Model);
    Dictionary<string, string> UnitTable(Dictionary<string, string> table, string attribute, string cacheName, string what)
    {
        if (table.Count > 0) return table;
        string cache = Path.Combine((Path.GetDirectoryName(typeof(DefCache).Assembly.Location) ?? AppContext.BaseDirectory), cacheName);
        try
        {
            var stored = JsonSerializer.Deserialize<Dictionary<string, string>>(File.ReadAllText(cache));
            if (stored is not null && stored.Remove("", out var storedKey) && storedKey == defKey) {foreach (var (k, v) in stored) table[k] = v;return table;}
        }
        catch (Exception) {} // missing or stale cache: rebuild below
        var watch = Stopwatch.StartNew();
        foreach (var file in fs.GetFiles("/def/world/").Where(f => Path.GetFileName(f).StartsWith("prefab") && f.EndsWith(".sii")).Order(StringComparer.Ordinal))
        foreach (var unit in SiiFile.Open(file, fs).Units)
            if (unit.Attributes.TryGetValue(attribute, out var desc)) table[unit.Name] = ((string)desc.ToString()).Trim('"');
        MapLog.Error.WriteLine($"{what}: {table.Count} in {watch.ElapsedMilliseconds} ms");
        // Atomic replace: another provider process may read the cache at the same time.
        try {var staging = cache + "." + Environment.ProcessId + ".tmp";File.WriteAllText(staging, JsonSerializer.Serialize(new Dictionary<string, string>(table) {[""] = defKey}));File.Move(staging, cache, true);}
        catch (Exception ex) {MapLog.Error.WriteLine($"{what} cache not written: {ex.Message}");}
        return table;
    }
    // The locator comp_off of the prefab's model (.pmg; its first one in part order), in model space, which is the
    // descriptor's space (PrefabView.ToWorld places it). Null when the model has none or cannot be read. The game puts
    // the company's unload select marker there (research/job_target 9.4 and its fallback), cached by unit.
    public Vector3? CompOff(Prefab prefab)
    {
        string key = "prefab." + prefab.Model;
        if (compOff.TryGetValue(key, out var cached)) return cached;
        Vector3? found = null;
        try
        {
            if (ModelPaths().TryGetValue(key, out var pmd))
                found = YardExport.CompOff(TruckLib.Models.Model.Open(pmd, fs).Parts.SelectMany(p => p.Locators).Select(l => (l.Name.ToString(), l.Position)));
        }
        catch (Exception ex) {MapLog.Error.WriteLine($"{key} model: {ex.Message}");}
        return compOff[key] = found;
    }
    public void Dispose()
    {
        try {pending?.Wait();} catch (AggregateException) {}
        if (pending is {IsCompletedSuccessfully: true}) foreach (var r in pending.Result.Readers) r.Dispose();
        foreach (var r in currentReaders) r.Dispose();
        foreach (var a in archives) a.Dispose();
    }
    HashSet<SectorCoordinate> Wanted(IEnumerable<Vector3> positions, float margin)
    {
        var want = new HashSet<SectorCoordinate>();
        foreach (var p in positions) foreach (var dx in new[] {-margin, 0, margin}) foreach (var dz in new[] {-margin, 0, margin})
            want.Add(new((int)Math.Floor((p.X + dx) / Map.SectorSize), (int)Math.Floor((p.Z + dz) / Map.SectorSize)));
        return want;
    }
    // Starts opening the map in the background when it lacks a sector the next cycles need
    // (one load at a time): Locate's margin (a sector) around the truck and around the point
    // `soon` it will reach (Locate runs there after a sector boundary: side lanes, a reset),
    // and the walker's (500 m) along the way ahead. Loaded neighbours of the new area are kept.
    public void Prefetch(Vector3 truck, Vector3 soon, IEnumerable<Vector3> ahead)
    {
        if (pending is not null) return;
        var want = Wanted([truck, soon], Map.SectorSize);want.UnionWith(Wanted(ahead, 500));
        if (want.IsSubsetOf(loaded)) return;
        var set = new HashSet<SectorCoordinate>(want);
        set.UnionWith(loaded.Where(s => want.Any(w => Math.Abs(w.X - s.X) <= 1 && Math.Abs(w.Z - s.Z) <= 1)));
        // The limiter walls of the new map too: built off the follow cycle (the schemes are read once on this
        // thread; the build only reads the map).
        Load(set, limiterSchemes ??= PlayerLimiters.Schemes(this));
    }
    // The first placement: its sectors open in the background (unless the constructor started them) while this
    // thread reads the definitions the first lane needs.
    public void Preload(Vector3 truck)
    {
        if (pending is null && loaded.Count == 0) Load(Wanted([truck], LocateMargin), limiterSchemes ??= PlayerLimiters.Schemes(this));
        PrefabPaths();
        _ = SpeedRules;
        TrafficLightProfile("");
    }
    // The map state of a fresh World(game, truck): the archives and definitions stay.
    public void Reset(Vector3 truck)
    {
        try {pending?.Wait();} catch (AggregateException) {}
        if (pending is {IsCompletedSuccessfully: true}) foreach (var r in pending.Result.Readers) r.Dispose();
        pending = null;pendingSectors = null;
        foreach (var r in currentReaders) r.Dispose();
        currentReaders = new();
        Map = new();index = ItemIndex.Empty;limiters = null;loaded.Clear();++opens;
        Load(Wanted([truck], LocateMargin), null);
    }
    // TruckLib의 MapItemSerializerFactory는 최초로 읽는 항목 형식을 정적 Dictionary에
    // 추가한다. 동기 읽기와 미리 읽기가 이 캐시를 동시에 바꾸지 않도록 열기만 보호한다.
    static readonly Lock mapReader = new();
    static Map ReadSectors(AssetLoader files, List<SectorCoordinate> sectors)
    {
        lock (mapReader) return Map.Open("/map/europe.mbd", files, sectors);
    }
    // schemes null: no limiter walls with the map (the Limiters getter builds them).
    void Load(HashSet<SectorCoordinate> set, Dictionary<string, string>? schemes)
    {
        pendingSectors = set;pendingOpens = opens;
        // SIL은 벽시계에 따른 작업 완료 여부와 무관하게 다음 갱신에서 지도를 교체한다.
        if (regions is not null) return;
        var list = set.ToList();var paths = mapPaths.ToList();
        pending = Task.Run(() =>
        {
            var watch = Stopwatch.StartNew();
            var readers = paths.Select(f => (IHashFsReader)HashFsReader.Open(f)).ToList();
            try
            {
                var map = ReadSectors(new AssetLoader(readers.ToArray()), list);
                return (map, ItemIndex.Build(map), schemes is null ? null : new PlayerLimiters(map, schemes), readers, watch.ElapsedMilliseconds);
            }
            catch {foreach (var r in readers) r.Dispose();throw;}
        });
    }
    // Between cycles: takes a finished background map. False when none is ready, it failed,
    // or a synchronous reopen came after it started (then it is dropped; Prefetch again).
    public bool Swap()
    {
        if (regions is not null && pendingSectors is {} next)
        {
            pendingSectors = null;
            if (opens != pendingOpens) return false;
            loaded = next;
            Open();
            return true;
        }
        if (pending is not {IsCompleted: true}) return false;
        var task = pending;pending = null;
        if (!task.IsCompletedSuccessfully) {MapLog.Error.WriteLine($"map: background open failed: {task.Exception?.GetBaseException().Message}");return false;}
        var (map, idx, walls, readers, ms) = task.Result;
        if (opens != pendingOpens) {foreach (var r in readers) r.Dispose();return false;}
        foreach (var r in currentReaders) r.Dispose();
        Map = map;index = idx;limiters = walls;currentReaders = readers;++opens;
        loaded.Clear();loaded.UnionWith(pendingSectors!);
        MapLog.Error.WriteLine($"map: {loaded.Count} sectors opened in the background in {ms} ms" + (walls is null ? "" : $" ({walls.Count} limiter walls, {walls.Ms} ms)"));
        return true;
    }
    // Loads the sectors within margin of the positions. Returns true when the map was
    // reopened: every item and node reference taken before is then stale.
    public bool Require(IEnumerable<Vector3> positions, float margin = 500)
    {
        var want = Wanted(positions, margin);
        if (want.IsSubsetOf(loaded)) return false;
        // A background load that covers them: wait for it rather than open the map twice.
        if (pending is not null && pendingSectors!.IsSupersetOf(want))
        {
            try {pending.Wait();} catch (AggregateException) {}
            if (Swap() && want.IsSubsetOf(loaded)) return true;
        }
        // Logged: a synchronous reopen in a follow cycle is what the background loading avoids.
        MapLog.Error.WriteLine($"map: synchronous open for {string.Join(' ', positions.Select(p => $"({p.X:F0},{p.Z:F0})"))} margin {margin:F0}"
            + (pending is null ? ", nothing loading" : $", loading {pendingSectors!.Count} sectors without {string.Join(' ', want.Except(pendingSectors).Select(c => $"{c.X},{c.Z}"))}"));
        // Keep loaded neighbours of the new area so a rolling path does not reload them; drop the rest.
        var keep = loaded.Where(s => want.Any(w => Math.Abs(w.X - s.X) <= 1 && Math.Abs(w.Z - s.Z) <= 1)).ToList();
        loaded.Clear();loaded.UnionWith(want);loaded.UnionWith(keep);
        Open();
        return true;
    }
    // Every sector of the base map and the installed map DLCs (audit).
    public void RequireAll()
    {
        loaded.Clear();
        loaded.UnionWith(mapFs.GetFiles("/map/europe").Where(f => f.EndsWith(".base")).Select(Sector.SectorCoordsFromSectorFilePath));
        Open();
    }
    void Open()
    {
        var watch = Stopwatch.StartNew();
        if (regions is not null)
        {
            var key = string.Join(';', loaded.OrderBy(s => s.X).ThenBy(s => s.Z).Select(s => $"{s.X},{s.Z}"));
            if (!regions.TryGetValue(key, out var region))
            {
                var map = ReadSectors(mapFs, loaded.ToList());
                region = new(map, ItemIndex.Build(map), new SpeedIndex(this, map), new PlayerLimiters(map, limiterSchemes!));
                regions.Add(key, region);
            }
            (Map, index, speedIndex, limiters) = (region.Map, region.Index, region.Signs, region.Walls);
            ++opens;
            return;
        }
        Map = ReadSectors(mapFs, loaded.ToList());
        index = ItemIndex.Build(Map);++opens;
        foreach (var r in currentReaders) r.Dispose();
        currentReaders = new();
        MapLog.Error.WriteLine($"map: {loaded.Count} sectors [{(loaded.Count > 30 ? "..." : string.Join(' ', loaded.Select(s => $"{s.X},{s.Z}")))}] in {watch.ElapsedMilliseconds} ms");
    }
    // Ways the game draws no road for (Sites.cs): road looks with invisible: true (GPS lines across terminals,
    // yards and plazas; "invis road 1" blke40 ...) and the prefabs of that network, whose descriptors lie in an /invis/
    // folder (/prefab2/fork_temp/invis, /cross_temp/invis: invisible forks and joins).
    HashSet<string>? invisibleLooks;
    public bool Invisible(Road road) => (invisibleLooks ??= looks.Where(kv => kv.Key.StartsWith("road.") && kv.Value.Invisible)
        .Select(kv => kv.Key[5..]).ToHashSet()).Contains(road.RoadType.ToString());
    // A ferry entrance is the ferry's whatever its descriptor (Priwall's is the invisible fork 14004).
    public bool Invisible(Prefab prefab) => prefab.Ferry is null && !prefab.IsFerryEntrance && DescriptorPath(prefab)?.Contains("/invis/", StringComparison.OrdinalIgnoreCase) == true;
    public bool Invisible(IMapObject? item) => item switch {Road r => Invisible(r), Prefab p => Invisible(p), _ => false};
    // The site a prefab is (its company, service or garage item; Sites.cs), null for other prefabs.
    public IReadOnlyList<Service> Services(Prefab prefab) => index.Services(prefab.Uid);
    public (string Kind, string? Name, string? City)? Site(Prefab prefab) => index.Site(prefab.Uid);
    // Roads and prefabs of the current map by cell (YardExport's search for traffic near a yard).
    public ItemIndex Index => index;
    // A look without any AI lanes (yard and depot access roads, dirt tracks), unlike rail and
    // tram tracks, which have lanes of their own: drivable, but not by the lane model.
    public bool LaneLess(Road road)
    {
        return looks.TryGetValue("road." + road.RoadType, out var look) && look.LeftEmpty && look.RightEmpty;
    }
    // Unsupported looks always throw InvalidOperationException (cached).
    public LaneGeometry Geometry(Road road)
    {
        string key = "road." + road.RoadType + (road.LeftHandTraffic ? ":lht" : "");
        if (geometries.TryGetValue(key, out var cached)) return cached;
        if (unsupported.TryGetValue(key, out var reason)) throw new InvalidOperationException(reason);
        try
        {
            var g = Build("road." + road.RoadType);
            // Left-hand traffic keeps the lane positions and swaps their directions.
            if (road.LeftHandTraffic) g = g with {Forward = g.Forward.Select(f => !f).ToArray()};
            MapLog.Error.WriteLine($"{key}: {g.Describe()}");
            return geometries[key] = g;
        }
        catch (Exception ex)
        {
            unsupported[key] = ex is InvalidOperationException ? ex.Message : $"No lane geometry for {key}: {ex.Message}";
            MapLog.Error.WriteLine(unsupported[key]);
            throw new InvalidOperationException(unsupported[key]);
        }
    }
    // Lane centres follow the game's AI lane grid, which every road look uses and which
    // the prefab navigation curves join (audited over the whole map, README):
    // - two-way (lanes on both sides, or a divided look with template_left): right lane i
    //   (counted from the centre) at road_offset + 2.25 + 4.5 i + lane_offsets_right[i].x,
    //   left lane i mirrored and carrying traffic against the road direction;
    // - one-way (lanes on one side only): the lanes centred on the reference line with the
    //   odd lane to the left, 4.5 (k + 0.5) for k = -ceil(n/2) .. floor(n/2)-1, plus offsets.
    // Template width, shoulders and legacy road_size do not move the AI lanes.
    LaneGeometry Build(string key)
    {
        if (!looks.TryGetValue(key, out var look)) throw new InvalidOperationException($"No road look definition for {key}");
        if (look.Error is string error) throw look.ErrorIsInvalidOperation ? new InvalidOperationException(error) : new FormatException(error);
        var left = look.Left;var right = look.Right;
        float offset = look.Offset;
        var offsetsLeft = look.OffsetsLeft;var offsetsRight = look.OffsetsRight;
        float At(float[] a, int i) => i < a.Length ? a[i] : 0;
        var lanes = new List<(float x, bool forward, string type)>();
        if (left.Length > 0 && right.Length > 0 || look.TemplateLeft)
        {
            for (int i = 0; i < right.Length; ++i) lanes.Add((offset + LaneSpacing * (i + .5f) + At(offsetsRight, i), true, right[i]));
            for (int i = 0; i < left.Length; ++i) lanes.Add((-(offset + LaneSpacing * (i + .5f) + At(offsetsLeft, i)), false, left[i]));
        }
        else
        {
            bool forward = right.Length > 0;
            var types = forward ? right : left;var laneOffsets = forward ? offsetsRight : offsetsLeft;
            for (int j = 0, k = -((types.Length + 1) / 2); j < types.Length; ++j, ++k)
            {
                float x = LaneSpacing * (k + .5f) + offset + At(laneOffsets, j);
                lanes.Add((forward ? x : -x, forward, types[j]));
            }
        }
        // Rail and tram tracks share the road but are not lanes to drive in (road lanes shared
        // with trams, traffic_lane.road.*.tram, are).
        bool Drivable(string type) => !type.StartsWith("traffic_lane.rail");
        if (!lanes.Any(l => Drivable(l.type))) throw new InvalidOperationException($"No drivable lanes in {key} (lanes_left=[{string.Join(',', left)}], lanes_right=[{string.Join(',', right)}])");
        var centers = lanes.Select(l => l.x).ToArray();
        var drivable = lanes.Select(l => Drivable(l.type)).ToArray();
        // Width: spacing to the nearest other drivable lane centre, 3-4.5 m (narrow roads
        // put both directions' AI lanes within one physical lane).
        var widths = centers.Select((c, i) => Math.Clamp(centers.Where((o, j) => j != i && drivable[j]).Select(o => Math.Abs(o - c)).DefaultIfEmpty(LaneSpacing).Min(), 3f, LaneSpacing)).ToArray();
        return new(centers, lanes.Select(l => l.forward).ToArray(), widths, drivable, lanes.Select(l => l.type).ToArray());
    }
    // Semaphore profile name -> it has a traffic light slot (traffic_light*). Profiles of only
    // barriers and models (toll and yard gates, gas stations, level crossings) are false.
    public bool? TrafficLightProfile(string profile)
    {
        if (lightProfiles is null)
        {
            lightProfiles = new();
            // A text scan (the SII parser takes about 2 s for these files): unit name and its type[] values.
            var watch = Stopwatch.StartNew();
            foreach (var file in fs.GetFiles("/def/world/").Where(f => Path.GetFileName(f).StartsWith("semaphore_profile") && f.EndsWith(".sii")).Order(StringComparer.Ordinal))
            try
            {
                var text = Regex.Replace(fs.ReadAllText(file), @"(#|//)[^\n]*", "");
                foreach (Match unit in Regex.Matches(text, @"tr_semaphore_profile\s*:\s*tr_sem_prof\.([\w.]+)\s*\{(.*?)\n\s*\}", RegexOptions.Singleline))
                {
                    lightProfiles[unit.Groups[1].Value] = Regex.IsMatch(unit.Groups[2].Value, @"\btype(\[\d*\])?\s*:\s*""?traffic_light");
                    // type[k] or type[] in order: the slot type of the semaphore with SemaphoreId k.
                    var slots = new List<string>();
                    foreach (Match m in Regex.Matches(unit.Groups[2].Value, @"\btype\[(\d*)\]\s*:\s*""?(\w+)"))
                    {
                        int k = m.Groups[1].Value.Length > 0 ? int.Parse(m.Groups[1].Value, CultureInfo.InvariantCulture) : slots.Count;
                        while (slots.Count <= k) slots.Add("");
                        slots[k] = m.Groups[2].Value;
                    }
                    profileSlots[unit.Groups[1].Value] = slots.ToArray();
                }
            }
            catch (Exception ex) {MapLog.Error.WriteLine($"{file}: {ex.Message}");}
            MapLog.Error.WriteLine($"semaphore profiles: {lightProfiles.Count}, {lightProfiles.Count(x => x.Value)} with traffic lights, in {watch.ElapsedMilliseconds} ms");
        }
        return lightProfiles.TryGetValue(profile, out var light) ? light : null;
    }
    // A UseProfile semaphore's type: its profile's type[SemaphoreId] as the descriptor type
    // (traffic_light_minor -> TrafficLightMinor). The game's semaphore holds this value (README).
    // Null when the profile has no such slot or the slot name is not a descriptor type.
    public SemaphoreType? ProfileSlotType(string profile, uint id) => ProfileSlotName(profile, id) is string name ? ProfileSlotTypeOf(name) : null;
    // A descriptor semaphore's type as the game holds it: the explicit type, or a UseProfile
    // semaphore's profile slot type (UseProfile when the slot is not found).
    public SemaphoreType Resolve(TruckLib.Models.Ppd.Semaphore s) => s.Type is SemaphoreType.UseProfile ? ProfileSlotType(s.Profile.ToString(), s.SemaphoreId) ?? s.Type : s.Type;
    public static bool IsBarrier(SemaphoreType t) => t is SemaphoreType.BarrierManualTimed or SemaphoreType.BarrierDistanceActivated or SemaphoreType.BarrierGas or SemaphoreType.BarrierAutomatic;
    public static bool IsTrafficLight(SemaphoreType t) => t is SemaphoreType.TrafficLight or SemaphoreType.TrafficLightMinor or SemaphoreType.TrafficLightMajor or SemaphoreType.TrafficLightBlockable;
    public static SemaphoreType? ProfileSlotTypeOf(string name) => name switch
    {
        // Profile slot names that differ from the descriptor type names.
        "barrier_distance" => SemaphoreType.BarrierDistanceActivated,
        "barrier_manual" => SemaphoreType.BarrierManualTimed,
        _ => SlotTypeByName(name),
    };
    static SemaphoreType? SlotTypeByName(string name) =>
        !int.TryParse(name, out _) && Enum.TryParse<SemaphoreType>(string.Concat(name.Split('_').Select(w => w.Length == 0 ? w : char.ToUpperInvariant(w[0]) + w[1..])), out var type) && Enum.IsDefined(type) ? type : null;
    // The game reads a SemaphoreId past the profile's last type slot from that last slot (a one-type
    // profile types every id; ab_toll's ids 11-19 are barrier_automatic in the game's semaphores).
    public string? ProfileSlotName(string profile, uint id)
    {
        TrafficLightProfile(profile);
        return profileSlots.TryGetValue(profile, out var slots) && slots.Length > 0 && slots[Math.Min(id, (uint)slots.Length - 1)] is {Length: > 0} slot ? slot : null;
    }
    // The profile's type slots by SemaphoreId ("" where a slot is not given); empty for an unknown profile.
    public string[] ProfileSlots(string profile) {TrafficLightProfile(profile);return profileSlots.TryGetValue(profile, out var slots) ? slots : [];}
    // The descriptor semaphore a curve's SemaphoreId names: several locators can share an id (a toll
    // booth's barrier and its lane light with another profile); a barrier one first, else the first.
    public TruckLib.Models.Ppd.Semaphore? CurveSemaphore(PrefabDescriptor d, int id)
    {
        if (id < 0) return null;
        TruckLib.Models.Ppd.Semaphore? first = null;
        foreach (var s in d.Semaphores)
        {
            if (s.SemaphoreId != (uint)id) continue;
            if (IsBarrier(Resolve(s))) return s;
            first ??= s;
        }
        return first;
    }
    // Every slot name in the semaphore profiles (--dump-semaphores).
    public IEnumerable<string> ProfileSlotNames() {TrafficLightProfile("");return profileSlots.Values.SelectMany(s => s).Where(s => s.Length > 0).Distinct().Order();}
    // The semaphore profile unit's text (--dump-semaphores).
    public string? ProfileText(string profile)
    {
        foreach (var file in fs.GetFiles("/def/world/").Where(f => Path.GetFileName(f).StartsWith("semaphore_profile") && f.EndsWith(".sii")).Order(StringComparer.Ordinal))
        {
            var m = Regex.Match(fs.ReadAllText(file), @"tr_semaphore_profile\s*:\s*tr_sem_prof\." + Regex.Escape(profile) + @"\s*\{.*?\n\s*\}", RegexOptions.Singleline);
            if (m.Success) return file + "\n" + m.Value;
        }
        return null;
    }
    // Definition files of a directory over every archive (empty when none has it), and a file's text (SpeedRules).
    public IList<string> DefFiles(string dir) {try {return fs.GetFiles(dir);} catch (DirectoryNotFoundException) {return [];}}
    public string DefText(string path) => fs.ReadAllText(path);
    // The speed limit rules of the installed definitions (SpeedLimits.cs), read on first use.
    SpeedRules? speedRules;
    public SpeedRules SpeedRules => speedRules ??= new SpeedRules(this);
    // Signs with a speed, stop or give way rule and traffic areas of the open map, rebuilt after a reopen.
    SpeedIndex? speedIndex;
    public SpeedIndex SpeedIndex => speedIndex is {} x && ReferenceEquals(x.Map, Map) ? x : speedIndex = new SpeedIndex(this, Map);
    // Buildings across a lane that close it to the player (PlayerLimiters.cs): the schemes read once,
    // the pieces of the open map rebuilt after a reopen.
    Dictionary<string, string>? limiterSchemes;
    PlayerLimiters? limiters;
    public PlayerLimiters Limiters
    {
        get
        {
            if (limiters is {} l && ReferenceEquals(l.Map, Map)) return l;
            // A synchronous open (start, a Require in the cycle): built here; a background open brings its own (Swap).
            limiters = new PlayerLimiters(Map, limiterSchemes ??= PlayerLimiters.Schemes(this));
            MapLog.Error.WriteLine($"player limiters: {limiters.Count} walls in the {Sectors} sectors, {limiters.Ms} ms");
            return limiters;
        }
    }
    // The lane a sign's rule applies to (README "제한속도와 정지 표지판"): the nearest drivable road lane or prefab
    // navigation curve (small-vehicle curves too) within SpeedNotes.SignReach whose traffic runs within 60 deg of
    // the sign's facing (its -Z axis): road uid and lane index, or prefab uid and curve. On a prefab, Curves also
    // holds the curves that run there together with it (within 1 m more: the curves that fan out of one entry
    // lane). Cached by sign uid.
    Dictionary<ulong, (ulong Item, int Lane, double Distance, int[] Curves)?> attached = new();
    public (ulong Item, int Lane, double Distance, int[] Curves)? Attach(SpeedIndex.SignRule sign)
    {
        if (attached.TryGetValue(sign.Uid, out var cached)) return cached;
        var near = NearestLane(sign);
        if (near is {} n && Map.MapItems.TryGetValue(n.Item, out var item) && item is Prefab prefab && PrefabView.Of(this, prefab) is PrefabView view)
        {
            var facing = Vector2.Normalize(sign.Facing);
            var together = Enumerable.Range(0, view.D.NavCurves.Count).Where(c =>
            {
                int steps = Math.Max(2, (int)Math.Ceiling(view.D.NavCurves[c].Length * 2));
                return Enumerable.Range(0, steps + 1).Any(i => Vector3.Distance(view.Point(c, (float)i / steps), sign.Position) <= n.Distance + 1 && Vector2.Dot(view.Direction(c, (float)i / steps), facing) >= .5f);
            }).ToArray();
            return attached[sign.Uid] = (n.Item, n.Lane, n.Distance, together);
        }
        return attached[sign.Uid] = near is {} r ? (r.Item, r.Lane, r.Distance, [r.Lane]) : null;
    }
    (ulong Item, int Lane, double Distance)? NearestLane(SpeedIndex.SignRule sign)
    {
        (ulong Item, int Lane, double Distance)? best = null;
        var p = sign.Position;
        var facing = sign.Facing.LengthSquared() > 1e-6f ? Vector2.Normalize(sign.Facing) : Vector2.Zero;
        double reach = SpeedNotes.SignReach;
        foreach (var road in index.Roads(p))
        {
            LaneGeometry g;
            try {g = Geometry(road);} catch (InvalidOperationException) {continue;}
            int n = Math.Max(1, (int)Math.Ceiling(road.Length / 2));
            float t0 = 0, d0 = float.PositiveInfinity;
            for (int i = 0; i <= n; ++i) {float t = (float)i / n;float d = Vector3.DistanceSquared(road.InterpolateCurve(t).Position, p);if (d < d0) {d0 = d;t0 = t;}}
            if (MathF.Sqrt(d0) > reach + 40) continue;   // lanes lie within about 30 m of the reference line
            var tangent = Vector2.Normalize(Lane.Flat(Vector3.Transform(-Vector3.UnitZ, road.InterpolateCurve(t0).Rotation)));
            for (int lane = 0; lane < g.Centers.Length; ++lane)
            {
                if (!g.Drivable[lane] || Vector2.Dot(g.Forward[lane] ? tangent : -tangent, facing) < .5f) continue;
                float low = Math.Max(0, t0 - 8 / road.Length), high = Math.Min(1, t0 + 8 / road.Length);
                for (int k = 0; k < 24; ++k)
                {
                    float a = low + (high - low) / 3, b = high - (high - low) / 3;
                    if (Vector3.DistanceSquared(Lane.Point(road, a, g.Centers[lane]), p) < Vector3.DistanceSquared(Lane.Point(road, b, g.Centers[lane]), p)) high = b; else low = a;
                }
                double d = Vector3.Distance(Lane.Point(road, (low + high) / 2, g.Centers[lane]), p);
                if (d <= reach && (best is null || d < best.Value.Distance)) best = (road.Uid, lane, d);
            }
        }
        foreach (var prefab in index.Prefabs(p, 300))
        {
            var view = PrefabView.Of(this, prefab);
            if (view is null) continue;
            for (int c = 0; c < view.D.NavCurves.Count; ++c)
            {
                var curve = view.D.NavCurves[c];
                // Every point of a curve lies within its length of its start.
                if (Vector3.Distance(view.Point(c, 0), p) > reach + Math.Max(curve.Length, Vector3.Distance(curve.StartPosition, curve.EndPosition)) + 1) continue;
                int steps = Math.Max(2, (int)Math.Ceiling(curve.Length * 2));
                for (int i = 0; i <= steps; ++i)
                {
                    float t = (float)i / steps;
                    double d = Vector3.Distance(view.Point(c, t), p);
                    if (d > reach || best is not null && d >= best.Value.Distance || Vector2.Dot(view.Direction(c, t), facing) < .5f) continue;
                    best = (prefab.Uid, c, d);
                }
            }
        }
        return best;
    }
    // Sign model token -> its model path and name (sign_model units of /def/sign*, /def/world/sign*, /def/sign/sign*; --dump-junction).
    Dictionary<string, string>? signModels;
    public string? SignModel(string token)
    {
        if (signModels is null)
        {
            signModels = new();
            var files = new[] {"/def/", "/def/world/", "/def/sign/"}.SelectMany(dir => {try {return fs.GetFiles(dir).Where(f => dir == "/def/sign/" || Path.GetFileName(f).StartsWith("sign"));} catch (Exception) {return [];}}).Distinct().ToList();
            foreach (var file in files.Where(f => f.EndsWith(".sii") || f.EndsWith(".sui")))
            try
            {
                foreach (Match unit in Regex.Matches(fs.ReadAllText(file), @"sign_model\s*:\s*(?:sign\.)?([\w.]+)\s*\{(.*?)\n\s*\}", RegexOptions.Singleline))
                {
                    string Field(string name) => Regex.Match(unit.Groups[2].Value, name + @"\s*:\s*""?([^""\n]*)") is {Success: true} m ? m.Groups[1].Value.Trim() : "";
                    signModels[unit.Groups[1].Value] = $"{Field("model_desc")} {Field("sign_name")}".Trim();
                }
            }
            catch (Exception ex) {MapLog.Error.WriteLine($"{file}: {ex.Message}");}
            MapLog.Error.WriteLine($"sign models: {signModels.Count} from {files.Count} files ({string.Join(' ', files.Take(8))})");
        }
        return signModels.GetValueOrDefault(token);
    }
    public string? DescriptorPath(Prefab prefab) => PrefabPaths().GetValueOrDefault("prefab." + prefab.Model);
    public PrefabDescriptor? Descriptor(Prefab prefab)
    {
        string key = "prefab." + prefab.Model;
        if (descriptors.TryGetValue(key, out var cached)) return cached;
        PrefabDescriptor? descriptor = null;
        try {if (PrefabPaths().TryGetValue(key, out var path)) descriptor = PrefabDescriptor.Open(path, fs);}
        catch (Exception ex) {MapLog.Error.WriteLine($"{key}: {ex.Message}");}
        return descriptors[key] = descriptor;
    }
    // Height (SCS Y) of the nearest road reference point on the ground plane (--export-lane-graph
    // --from gives x, y only; Locate measures in 3D). Null when no road is indexed near.
    public float? GroundHeight(Vector3 position)
    {
        Require([position], LocateMargin);
        float? best = null;double bestDistance = double.PositiveInfinity;
        foreach (var road in index.Roads(position))
        {
            int n = Math.Max(1, (int)Math.Ceiling(road.Length / 2));
            for (int i = 0; i <= n; ++i)
            {
                var p = road.InterpolateCurve((float)i / n).Position;
                double d = Vector2.Distance(Lane.Flat(p), Lane.Flat(position));
                if (d < bestDistance) {bestDistance = d;best = p.Y;}
            }
        }
        return best;
    }
    // Nearest drivable lane along the truck heading: a road lane, or a prefab navigation
    // curve when the truck is inside a junction, roundabout or other prefab.
    public StartPoint Locate(Vector3 position, Vector3 forward, bool preferOpen = false)
    {
        Require([position], LocateMargin);
        StartPoint? selected = null;
        // Roads within about a cell (64-128 m) of the truck; every road only if none is indexed there.
        var candidates = index.Roads(position).ToList();
        var nearest = (candidates.Count > 0 ? candidates : Map.MapItems.Values.OfType<Road>()).Select(road =>
        {
            int n = Math.Max(1, (int)Math.Ceiling(road.Length / 2));
            float bestT = 0, bestDistance = float.PositiveInfinity;
            for (int i = 0; i <= n; ++i)
            {
                float t = (float)i / n;
                float distance = Vector3.DistanceSquared(road.InterpolateCurve(t).Position, position);
                if (distance < bestDistance) {bestT = t; bestDistance = distance;}
            }
            return (road, t: bestT, distance: Math.Sqrt(bestDistance));
        }).OrderBy(item => item.distance).Take(8).ToArray();
        // A way without a drawn road that leads only into a ferry or a site (Sites.cs): no lane there, the driver
        // drives in the terminal or yard (the fourth drive's lane restarted on the terminal's line into the fence).
        var serviceEntry = DestinationEntry();
        var inside = new Dictionary<(ulong, bool), bool>();
        bool Inside(Road road, bool increasing)
        {
            if (!Invisible(road)) return false;
            if (!inside.TryGetValue((road.Uid, increasing), out var v)) inside[(road.Uid, increasing)] = v = Sites.Into(this, increasing ? road.Node : road.ForwardNode, road) is not null;
            return v;
        }
        foreach (var item in nearest)
        {
            LaneGeometry geometry;
            try {geometry = Geometry(item.road);} catch (InvalidOperationException) {continue;}
            for (int lane = 0; lane < geometry.Centers.Length; ++lane)
            {
                if (!geometry.Drivable[lane]) continue;
                // Refine the projection onto this actual lane curve, rather than
                // starting the controller at the road reference line.
                float low = Math.Max(0, item.t - 4 / item.road.Length), high = Math.Min(1, item.t + 4 / item.road.Length);
                for (int n = 0; n < 20; ++n)
                {
                    float a = low + (high - low) / 3, b = high - (high - low) / 3;
                    if (Vector3.DistanceSquared(Lane.Point(item.road, a, geometry.Centers[lane]), position) < Vector3.DistanceSquared(Lane.Point(item.road, b, geometry.Centers[lane]), position)) high = b; else low = a;
                }
                float t = (low + high) / 2;
                var tangent = Vector3.Transform(-Vector3.UnitZ, item.road.InterpolateCurve(t).Rotation);
                bool increasing = Vector3.Dot(tangent, forward) > 0;
                // Only lanes whose traffic runs along the heading count (a one-way road
                // driven against its direction, or the other carriageway, does not).
                if (geometry.Forward[lane] != increasing) continue;
                if (Inside(item.road, increasing) && serviceEntry?.Follows(item.road.Uid, increasing, Array.IndexOf(geometry.Lanes(increasing), lane)) != true) continue;
                double distance = Vector3.Distance(Lane.Point(item.road, t, geometry.Centers[lane]), position);
                if (selected is null || distance < selected.Distance) selected = new(item.road, null, t, lane, increasing, distance, geometry.Widths[lane]);
            }
        }
        if (serviceEntry is null && selected is not null && selected.Distance <= selected.Width / 2) return selected;
        // Inside a prefab: navigation curves within 45 deg of the heading. Where the curves
        // of several movements still overlap (junction entry), the one leading to the exit
        // closest to the heading wins, so a truck going straight is not put on a turn.
        var heading = Vector2.Normalize(Lane.Flat(forward));
        var curves = new List<(StartPoint start, double turn)>();
        foreach (var prefab in index.Prefabs(position, 400).Where(p => p.Nodes.Any(n => Vector3.Distance(n.Position, position) < 400)))
        {
            var view = PrefabView.Of(this, prefab);
            if (view is null) continue;
            bool invisible = Invisible(prefab);
            for (int c = 0; c < view.D.NavCurves.Count; ++c)
            {
                if (!view.Valid(c)) continue;
                // An /invis/ prefab's curve: from the node nearest its start (as roads above).
                if (invisible && serviceEntry?.Follows(prefab.Uid, c) != true && Sites.Into(this, prefab.Nodes.MinBy(x => Vector3.Distance(x.Position, view.Point(c, 0)))!, prefab) is not null) continue;
                int steps = Math.Max(2, (int)Math.Ceiling(view.D.NavCurves[c].Length));
                StartPoint? best = null;
                for (int i = 0; i <= steps; ++i)
                {
                    float t = (float)i / steps;
                    double distance = Vector3.Distance(view.Point(c, t), position);
                    if (distance >= (best?.Distance ?? double.PositiveInfinity) || Vector2.Dot(view.Direction(c, t), heading) < .7f) continue;
                    best = new(null, prefab, t, c, true, distance, LaneSpacing);
                }
                if (best is not null) curves.Add((best, view.ExitTurn(c, heading)));
            }
        }
        if (curves.Count > 0)
        {
            if (serviceEntry is not null)
            {
                var access = curves.Select(c => c.start).Where(c => c.Distance <= c.Width / 2 &&
                    serviceEntry.Follows(c.Prefab!.Uid, c.Lane)).MinBy(c => c.Distance);
                if (access is not null && Fault(access, position, forward) is null) return access;
                if (selected is not null && selected.Distance <= selected.Width / 2) return selected;
            }
            double closest = curves.Min(c => c.start.Distance);
            if (selected is null || closest < selected.Distance)
            {
                selected = curves.Where(c => c.start.Distance <= closest + .5).MinBy(c => c.turn).start;
                if (preferOpen) selected = Preferred(selected, curves.Select(c => c.start).ToList(), position, forward);
            }
        }
        if (selected is null) throw new NoLaneException("no_lane_near", "No drivable lane along the heading near the current position", null);
        return selected;
    }
    StartPoint Preferred(StartPoint pick, List<StartPoint> curves, Vector3 position, Vector3 forward)
    {
        var chosen = Prefer(pick, curves, c => Fault(c, position, forward), out var why);
        if (chosen != pick) MapLog.Error.WriteLine($"locate: prefab {pick.Prefab!.Model} {pick.Prefab.Uid:x} curve {pick.Lane} {pick.Distance:F2} m from the truck {why}; curve {chosen.Lane} {chosen.Distance:F2} m instead");
        return chosen;
    }
    // pick unless it is at fault; then the nearest other curve without a fault, within half a lane plus WideTurn of
    // the truck when pick runs into a player wall, fails or ends, and within half a lane (where the truck is on that
    // curve as much as on pick: curves fanning out of one entry) when pick only misses the route's exit. A curve one
    // lane over is the lane beside the truck's, not the one it is on.
    public static StartPoint Prefer(StartPoint pick, IEnumerable<StartPoint> curves, Func<StartPoint, (string Why, bool Open)?> fault, out string? why)
    {
        var own = fault(pick);
        why = own?.Why;
        if (own is not {} f) return pick;
        float reach = f.Open ? LaneSpacing / 2 : LaneSpacing / 2 + Lane.WideTurn;
        foreach (var c in curves.Where(c => c != pick && c.Distance <= reach).OrderBy(c => c.Distance))
            if (fault(c) is null) return c with {Allowance = Lane.WideTurn};
        return pick;
    }
    // Why a lane started there does not go on: (why, false) a player wall, a failure or an end; (why, true) open but
    // past an exit that is not the route's.
    (string Why, bool Open)? Fault(StartPoint start, Vector3 position, Vector3 forward)
    {
        var walker = new LaneWalker(this, start, position, forward);
        bool goes;
        try {using (MapLog.Mute()) goes = walker.Step(new List<Vector3>(), new List<(int, string, SemaphoreKey?)>());}
        catch (Exception ex) when (ex is InvalidOperationException or KeyNotFoundException or NullReferenceException or ArgumentException) {return ($"fails ({ex.Message})", false);}
        if (walker.Blocked) return ("runs into a player wall", false);
        if (walker.Piece is {Kind: 'p', OnRoute: false}) return ("misses the route's exit", true);
        if (!goes && walker.EndReason is not ("route_end" or "ferry" or "site_entry")) return ($"ends ({walker.EndReason})", false);
        return null;
    }
}

// Roads (sampled every 16 m along the reference curve) and prefabs (their nodes) by 64 m
// cell, built once per map open.
sealed class ItemIndex
{
    const float Cell = 64;
    public static readonly ItemIndex Empty = new();
    readonly Dictionary<(int, int), List<Road>> roads = new();
    readonly Dictionary<(int, int), List<Prefab>> prefabs = new();
    // Site prefabs by uid (Sites.cs): the company, service or garage item on them (a company wins).
    readonly Dictionary<ulong,List<Service>> services = new();
    public IReadOnlyList<Service> Services(ulong uid) => services.TryGetValue(uid, out var list) ? list : [];
    readonly Dictionary<ulong, (string Kind, string? Name, string? City)> sites = new();
    public (string Kind, string? Name, string? City)? Site(ulong prefab) => sites.TryGetValue(prefab, out var s) ? s : null;
    static (int, int) Key(float x, float z) => ((int)MathF.Floor(x / Cell), (int)MathF.Floor(z / Cell));
    public static ItemIndex Build(Map map)
    {
        var index = new ItemIndex();
        foreach (var item in map.MapItems.Values)
        {
            switch (item)
            {
                case Company c when c.Prefab is not null: index.sites[c.Prefab.Uid] = ("company", c.CompanyName.ToString(), c.CityName.ToString());break;
                case Service s when s.Prefab is not null:
                    index.sites.TryAdd(s.Prefab.Uid, (Sites.ServiceKind(s.ServiceType), null, null));
                    if (!index.services.TryGetValue(s.Prefab.Uid, out var services)) index.services[s.Prefab.Uid] = services = [];
                    services.Add(s);break;
                case Garage g when g.Prefab is not null: index.sites.TryAdd(g.Prefab.Uid, ("garage", null, null));break;
                case FuelPump f when f.Prefab is not null: index.sites.TryAdd(f.Prefab.Uid, ("gas_station", null, null));break;
            }
            if (item is Road road)
            {
                var keys = new HashSet<(int, int)>();
                int n = Math.Max(1, (int)Math.Ceiling(road.Length / 16));
                for (int i = 0; i <= n; ++i) {var p = road.InterpolateCurve((float)i / n).Position;keys.Add(Key(p.X, p.Z));}
                foreach (var k in keys) {if (!index.roads.TryGetValue(k, out var list)) index.roads[k] = list = new();list.Add(road);}
            }
            else if (item is Prefab prefab)
                foreach (var k in prefab.Nodes.Select(n => Key(n.Position.X, n.Position.Z)).Distinct())
                {if (!index.prefabs.TryGetValue(k, out var list)) index.prefabs[k] = list = new();list.Add(prefab);}
        }
        return index;
    }
    // Roads with a sample within one cell of the position (so every road within 64 m).
    public IEnumerable<Road> Roads(Vector3 p)
    {
        var (cx, cz) = Key(p.X, p.Z);var seen = new HashSet<Road>();
        for (int dx = -1; dx <= 1; ++dx) for (int dz = -1; dz <= 1; ++dz)
            if (roads.TryGetValue((cx + dx, cz + dz), out var list)) foreach (var r in list) if (seen.Add(r)) yield return r;
    }
    // Prefabs with a node within radius (and some beyond: whole cells).
    public IEnumerable<Prefab> Prefabs(Vector3 p, float radius)
    {
        var (cx, cz) = Key(p.X, p.Z);int reach = (int)MathF.Ceiling(radius / Cell);var seen = new HashSet<Prefab>();
        for (int dx = -reach; dx <= reach; ++dx) for (int dz = -reach; dz <= reach; ++dz)
            if (prefabs.TryGetValue((cx + dx, cz + dz), out var list)) foreach (var q in list) if (seen.Add(q)) yield return q;
    }
}

static class Lane
{
    public const float JoinTolerance = .5f;   // m between consecutive lane pieces that continue without blending
    public const float MergeLimit = 4.6f;     // m (one lane) from a lane end to the prefab entry curve that continues it, blended
    public const float RankStepLimit = 6f;    // m of lateral step between looks for the lane at the same rank (median width change)
    public const double JoinTurnLimit = 15;   // deg of heading kink allowed at such a join
    public const float WideTurn = 1.5f;       // m a truck swings out of a junction curve the map shares with cars (measured on a game drive)
    public const double HoldTurn = 15;
    public const float OffRoad = 2 * World.LaneSpacing;   // m from the nearest lane: farther than a lane change or a wide turn takes the truck
    public const double HoldSpan = 10;
    public static Vector3 Point(Road road, float t, float x)
    {
        var curve = road.InterpolateCurve(t);
        float from = Roll(road.Node.Rotation), roll = from + MathF.IEEERemainder(Roll(road.ForwardNode.Rotation) - from, MathF.Tau) * t;
        return curve.Position + Vector3.Transform(Vector3.UnitX, curve.Rotation) * x - Vector3.UnitY * (x * MathF.Sin(roll));
    }
    // The bank a road has between the rolls of its two nodes, positive when its right side is lower; TruckLib's curve has none.
    static float Roll(Quaternion q)
    {
        Vector3 f = Vector3.Transform(-Vector3.UnitZ, q), u = Vector3.Transform(Vector3.UnitY, q), r = Vector3.Normalize(new Vector3(-f.Z, 0, f.X));
        return MathF.Atan2(Vector3.Dot(u, r), Vector3.Dot(u, Vector3.Cross(r, f)));
    }
    // ROS world plane [SCS X, -SCS Z].
    public static Vector2 Flat(Vector3 v) => new(v.X, -v.Z);
    public static double Turn(Vector2 a, Vector2 b) => Math.Abs(Math.Atan2(a.X * b.Y - a.Y * b.X, a.X * b.X + a.Y * b.Y)) * 180 / Math.PI;
    // Prefab nav curves are Hermite splines like road curves; tangents scale with the chord.
    public static Vector3 Curve(NavCurve c, float t, bool derivative = false)
    {
        float length = Vector3.Distance(c.StartPosition, c.EndPosition);
        var m0 = Vector3.Transform(new Vector3(0, 0, -length), c.StartRotation);
        var m1 = Vector3.Transform(new Vector3(0, 0, -length), c.EndRotation);
        return derivative ? HermiteSpline.Derivative(c.StartPosition, c.EndPosition, m0, m1, t) : HermiteSpline.Interpolate(c.StartPosition, c.EndPosition, m0, m1, t);
    }
    // Moves the first points of a new piece (sink[from..]) onto the previous end: the
    // offset gap fades out with a smoothstep over 25 m per m of gap (15-150 m, at most
    // the piece). Where the map joins lanes with a lateral step (lane width or median
    // change between looks), the published lane becomes a gentle S instead of a jump.
    public static float Blend(List<Vector3> sink, int from, Vector3 gap)
    {
        float g = gap.Length();
        var s = new float[sink.Count - from];
        for (int i = 1; i < s.Length; ++i) s[i] = s[i - 1] + Vector3.Distance(sink[from + i - 1], sink[from + i]);
        float length = Math.Min(Math.Clamp(25 * g, 15, 150), s[^1]);
        for (int i = 0; i < s.Length; ++i)
        {
            float u = length > 0 ? Math.Min(1, s[i] / length) : 1;
            sink[from + i] += gap * (1 - u * u * (3 - 2 * u));
        }
        return length;
    }
}

// A placed prefab with its descriptor: descriptor (ppd) node and curve space -> world.
sealed class PrefabView
{
    public readonly Prefab Prefab;
    public readonly PrefabDescriptor D;
    readonly ControlNode origin;
    readonly Quaternion rotation;
    public Quaternion Rotation => rotation;
    PrefabView(Prefab prefab, PrefabDescriptor d)
    {
        Prefab = prefab;D = d;
        // The origin node maps onto prefab.Nodes[0].
        origin = d.Nodes[prefab.Origin];
        rotation = Quaternion.Normalize(prefab.Nodes[0].Rotation * Quaternion.Conjugate(MathEx.GetNodeRotation(origin.Direction)));
    }
    // curves: only prefabs with navigation curves (the walker); false also takes the others (scene).
    public static PrefabView? Of(World world, Prefab prefab, bool curves = true)
    {
        var d = world.Descriptor(prefab);
        return d is null || d.Nodes.Count != prefab.Nodes.Count || d.Nodes.Count == 0 || curves && d.NavCurves.Count == 0 ? null : new(prefab, d);
    }
    public int N => Prefab.Nodes.Count;
    public int Ppd(int mapIndex) => (mapIndex + Prefab.Origin) % N;
    public int MapIndex(int k) => ((k - Prefab.Origin) % N + N) % N;
    public Vector3 ToWorld(Vector3 local) => Vector3.Transform(local - origin.Position, rotation) + Prefab.Nodes[0].Position;
    public Vector3 Rotate(Vector3 local) => Vector3.Transform(local, rotation);
    public Vector3 Point(int c, float t) => ToWorld(Lane.Curve(D.NavCurves[c], t));
    public Vector2 Direction(int c, float t) => Vector2.Normalize(Lane.Flat(Vector3.Transform(Lane.Curve(D.NavCurves[c], t, true), rotation)));
    // Smallest heading change from heading to an exit reachable from curve c.
    public double ExitTurn(int c, Vector2 heading)
    {
        var outputs = D.Nodes.SelectMany(n => n.OutputLines).ToHashSet();
        double best = 180;
        var seen = new HashSet<int>();var stack = new Stack<int>([c]);
        while (stack.Count > 0)
        {
            int x = stack.Pop();
            if (!seen.Add(x)) continue;
            if (outputs.Contains(x)) {best = Math.Min(best, Lane.Turn(heading, Direction(x, 1)));continue;}
            foreach (var next in D.NavCurves[x].NextLines.Where(Valid)) stack.Push(next);
        }
        return best;
    }
    // Small-vehicle-only curves (car paths beside truck paths) are not followed.
    public bool Valid(int c) => c >= 0 && c < D.NavCurves.Count && D.NavCurves[c].AllowedVehicles != AllowedVehicles.SmallVehicles;
}

// Follows one lane through connected roads and prefabs, one map item per Step. State is
// kept by UID so the map can be reopened with other sectors.
sealed class LaneWalker
{
    readonly World world;
    public string? EndReason;
    public int PrefabCount, Choices, Blends, RouteTaken;
    public int PathId;
    public (ulong Prefab, uint Arm)? PreferredBooth;
    string PathWords => PathId > 0 ? $", path {PathId}" : "";
    // Route events of the last Step by sink index (--route).
    public readonly List<(int index, RouteGuide.Note note)> RouteEvents = new();
    // Lane notes of the last Step by sink index: the lane's rank and count where a road piece
    // starts ("lanes"), and where the followed lane ends ("lane_end", merge side or null).
    public readonly List<(int index, LaneNote note)> LaneNotes = new();
    // Junction events of the last Step (JunctionEvents.cs) by the sink index of the prefab's first point.
    public readonly List<(int index, JunctionEvent junction)> Junctions = new();
    // Speed notes of the last Step (SpeedLimits.cs): sink index, metres past that point, the note.
    public readonly List<(int Index, double Offset, SpeedNote Note)> SpeedMarks = new();
    // The traffic areas the path is in at the frontier (set from the history at the path start).
    public HashSet<ulong> Areas = new();
    // Stop and give way signs on the lane not yet given to a junction: stop (else give way), metres before the frontier.
    readonly List<(bool Stop, double Behind)> controls = new();
    const double ControlReach = 50;   // m from such a sign to the junction it belongs to
    public double MaxJoin, MaxJoinTurn, MaxBlend;
    // Items passed, in order (--export-lane-graph takes the strip from it): 'r' road, 'p' prefab by
    // its curves (Entry node 0 when the path starts inside it on StartCurve), 'x' prefab crossed
    // without curves; Entry and Exit nodes; At: the lane end after the item (SCS).
    public readonly List<(char Kind, ulong Uid, ulong Entry, ulong Exit, int StartCurve, Vector3 At)> Trace = new();
    public bool Record;   // off by default: a follow path would keep it growing
    public (char Kind, ulong Uid, ulong Exit, bool? OnRoute)? Piece;
    public bool Blocked => pendingEnd == "player_blocked" || EndReason == "player_blocked";
    // Road still to emit, from startT in the travel direction, or a prefab curve to start on.
    ulong roadUid;float startT;bool increasing;int lane;bool roadPending;
    ulong prefabUid;int prefabCurve = -1;
    Vector3 gap; // lateral step at the last join, blended into the next road piece
    // Frontier after the last emitted item: node, the item left behind, end point, heading,
    // road look and the lane's rank among same-direction lanes counted from the left.
    ulong nodeUid, fromUid;Vector3 frontier;Vector2 heading;string roadType = "";int rank;
    // Items passed, with the direction (road) or entry node (prefab): the same item in the
    // same direction again means the rules circle (loop); the other way round is allowed.
    readonly HashSet<(ulong, int)> visited = new();
    readonly Queue<(ulong, int)> visitOrder = new();
    // --route: the look through the route's later prefabs (RouteAhead), and the prefab whose look
    // already loaded sectors once (a second miss counts as nothing ahead).
    readonly RouteAhead ahead;
    ulong aheadLoaded;
    public LaneWalker(World world, LaneWalker src)
    {
        this.world = world;
        // RouteAhead는 매 탐색 직전에 초기화하는 캐시다. 경로 진행 위치는 Walker에 있다.
        ahead = new(world);aheadLoaded = src.aheadLoaded;
        (roadUid, startT, increasing, lane, roadPending) = (src.roadUid, src.startT, src.increasing, src.lane, src.roadPending);
        (prefabUid, prefabCurve, gap) = (src.prefabUid, src.prefabCurve, src.gap);
        (nodeUid, fromUid, frontier, heading, roadType, rank) = (src.nodeUid, src.fromUid, src.frontier, src.heading, src.roadType, src.rank);
        (EndReason, EndSite, pendingEnd, started) = (src.EndReason, src.EndSite, src.pendingEnd, src.started);
        (PathId, Piece, Record) = (src.PathId, src.Piece, src.Record);
        PreferredBooth = src.PreferredBooth;
        (PrefabCount, Choices, Blends, RouteTaken) = (src.PrefabCount, src.Choices, src.Blends, src.RouteTaken);
        (MaxJoin, MaxJoinTurn, MaxBlend) = (src.MaxJoin, src.MaxJoinTurn, src.MaxBlend);
        visited = new(src.visited);visitOrder = new(src.visitOrder);controls = new(src.controls);Areas = new(src.Areas);
        RouteEvents = new(src.RouteEvents);LaneNotes = new(src.LaneNotes);Junctions = new(src.Junctions);
        SpeedMarks = new(src.SpeedMarks);Trace = new(src.Trace);
    }

    public LaneWalker(World world, StartPoint start, Vector3 position, Vector3 forward)
    {
        this.world = world;startT = start.T;lane = start.Lane;increasing = start.Increasing;ahead = new(world);
        if (start.Road is Road road)
        {
            roadUid = road.Uid;roadPending = true;Visit(road.Uid, increasing ? 1 : 0);
            rank = Array.IndexOf(world.Geometry(road).Lanes(increasing), lane);
        }
        else {prefabUid = start.Prefab!.Uid;prefabCurve = start.Lane;frontier = position;heading = Vector2.Normalize(Lane.Flat(forward));}
    }
    bool Visit(ulong uid, int way)
    {
        if (!visited.Add((uid, way))) return false;
        visitOrder.Enqueue((uid, way));
        if (visitOrder.Count > 10000) visited.Remove(visitOrder.Dequeue());
        return true;
    }
    bool End(string reason)
    {
        EndReason = reason;
        MapLog.Error.WriteLine($"end {reason} at node {nodeUid:x} after {fromUid:x}, SCS ({frontier.X:F1}, {frontier.Y:F1}, {frontier.Z:F1})");
        return false;
    }
    // The ferry or site the lane ends at (Sites.cs; the lane file's end_site), null at other ends.
    public SiteInfo? EndSite;
    // The lane ends at the entry of a ferry (ferry), a site where the route ends (route_end: the destination
    // lies in it or at its entry) or another site (site_entry: the lane does not drive into it).
    bool EndAt(SiteInfo site, bool routeEnds, string why)
    {
        EndSite = site;
        MapLog.Error.WriteLine($"{why}: {site.Describe()}; the lane ends at its entry");
        return End(site.Kind is "ferry" or "train" ? "ferry" : routeEnds ? "route_end" : "site_entry");
    }
    // An end decided while emitting a piece (its points kept): the next Step ends with it.
    string? pendingEnd;
    bool started;   // a piece was emitted: frontier is the lane's end so far
    // The lane ends where it crosses a building that closes the road to the player (PlayerLimiters.cs):
    // the piece's points after the crossing go, the crossing becomes its last point, and the lane ends
    // after this piece (player_blocked). after: the lane past the piece's end that the check also
    // covers (PlayerLimiters.After: a wall at or just past the prefab's node; a crossing there ends the
    // lane at the piece's end).
    bool StopAtWall(List<Vector3> sink, int from, IReadOnlyList<Vector3>? after, string where)
    {
        if (sink.Count <= from) return false;
        var line = new List<Vector3>();
        int first = started ? 1 : 0;   // line index of sink[from]
        if (started) line.Add(frontier);
        for (int i = from; i < sink.Count; ++i) line.Add(sink[i]);
        int count = line.Count;
        if (after is not null) line.AddRange(after);
        if (world.Limiters.FirstCrossing(line) is not {} wall) return false;
        if (wall.Index + 1 < count)
        {
            int a = from + wall.Index - first;   // sink index of the crossed segment's start (from - 1: the frontier)
            var cut = Vector3.Lerp(a < from ? frontier : sink[a], sink[a + 1], wall.T);
            sink.RemoveRange(a + 1, sink.Count - (a + 1));
            sink.Add(cut);
        }
        pendingEnd = "player_blocked";
        MapLog.Error.WriteLine($"{where}: closed to the player by {wall.Scheme} {wall.Uid:x} at ({wall.Point.X:F1}, {wall.Point.Y:F1}); the lane ends there");
        return true;
    }
    // The route ends with this item, left by node exit: the lane ends at its point nearest to where
    // the route ends (its polyline's last point; else the goal) when that lies within 20 m of it and
    // past the lane's start (route_end; a path that starts at or past the end goes on by the rules). The SD
    // planner's route ends on the road nearest the goal it reaches, up to 50 m from a --to goal (and further
    // from a depot): measured from the goal, 22.7 m stopped no lane and it went on past the end.
    void EndOfRoute(List<Vector3> sink, int from, ulong uid, ulong exit, string where)
    {
        if (pendingEnd is not null || sink.Count <= from) return;
        if (world.Approach(uid) is {} approach && approach.Trim(sink, from))
        {
            EndSite = approach.Site;pendingEnd = "route_end";
            return;
        }
        if (world.Route?.EndsAt(uid, exit) is not {} ends) return;
        var (goal, end) = ends;
        int best = from;float distance = float.MaxValue;
        for (int i = from; i < sink.Count; ++i) {float d = Vector2.Distance(Lane.Flat(sink[i]), end);if (d < distance) {distance = d;best = i;}}
        double along = 0;
        for (int i = from + 1; i <= best; ++i) along += Vector2.Distance(Lane.Flat(sink[i - 1]), Lane.Flat(sink[i]));
        float toGoal = Vector2.Distance(Lane.Flat(sink[best]), goal);
        if (distance > 20 || !started && along < 1)
        {
            MapLog.Error.WriteLine($"{where}: the route ends here; its end ({end.X:F1}, {end.Y:F1}) is {distance:F1} m from the lane{(distance > 20 ? "" : " at its start")}: the lane goes on");
            return;
        }
        // A GPS route can end at the access node rather than name the service prefab.
        if (world.Map.Nodes.TryGetValue(exit, out var gate) && Other(gate, uid) is Prefab next &&
            Sites.Of(world, next, exit) is {} facility && ServiceStop.Supports(facility.Kind) &&
            (best == sink.Count - 1 || Vector2.Distance(end, Lane.Flat(gate.Position)) <= Lane.JoinTolerance) &&
            PrefabView.Of(world, next) is {} v && next.Nodes.FindIndex(n => n.Uid == exit) is int entry and >= 0 &&
            v.D.Nodes[v.Ppd(entry)].InputLines.Any(v.Valid)) return;
        sink.RemoveRange(best + 1, sink.Count - best - 1);
        pendingEnd = "route_end";
        // The route ends at the entry of a site or ferry (a game route to a company ends at the depot prefab's node).
        if (world.Map.Nodes.TryGetValue(exit, out var at) && Other(at, uid) is Prefab beyond && Sites.Of(world, beyond, exit) is {} site) EndSite = site;
        MapLog.Error.WriteLine($"{where}: the route ends; the lane ends {distance:F1} m from the route's end ({end.X:F1}, {end.Y:F1}), {toGoal:F1} m from its goal ({goal.X:F1}, {goal.Y:F1})"
            + (EndSite is {} s ? $", at the entry of {s.Describe()}" : ""));
    }
    // The speed notes of sink[from..] (SpeedLimits.cs): traffic areas entered and left, and the piece's own
    // notes. A failure only loses notes (logged); the lane goes on.
    List<(int, double, SpeedNote)> Speed(List<Vector3> sink, int from, Action<List<(int, double, SpeedNote)>> piece)
    {
        var notes = new List<(int, double, SpeedNote)>();
        try {SpeedNotes.Areas(world, sink, from, Areas, notes);piece(notes);}
        catch (Exception ex) when (ex is InvalidOperationException or KeyNotFoundException or NullReferenceException or ArgumentException) {MapLog.Error.WriteLine($"speed notes: {ex.Message}");}
        foreach (var (index, offset, note) in notes) SpeedMarks.Add((index, offset, note));
        return notes;
    }
    // Stop and give way signs (README "제한속도와 정지 표지판"): a junction (a prefab with a non-zero path
    // priority or a conflict) takes those on the lane within ControlReach before it and those on its path curves
    // before its first conflict (its end when none); the others wait for the next junction.
    void Controls(List<Vector3> sink, int from, List<(int, double, SpeedNote)> notes, JunctionEvent? junction, (bool Stop, bool GiveWay) approach = default)
    {
        var arc = new double[Math.Max(1, sink.Count - from)];
        for (int i = 1; i < arc.Length; ++i) arc[i] = arc[i - 1] + Vector2.Distance(Lane.Flat(sink[from + i - 1]), Lane.Flat(sink[from + i]));
        double end = arc[^1], before = junction is null ? -1 : junction.Conflicts.Count > 0 ? junction.Conflicts.Min(c => c.S) : junction.SEnd;
        var here = notes.Where(n => n.Item3 is {Kind: "sign", Effect: {} e} && (e.Stop || e.GiveWay) && n.Item1 >= from)
            .Select(n => (Stop: n.Item3.Effect!.Stop, Along: arc[Math.Min(n.Item1 - from, arc.Length - 1)] + n.Item2)).ToList();
        if (junction is not null && (junction.Priority != 0 || junction.Conflicts.Count > 0))
        {
            var taken = controls.Where(c => c.Behind <= ControlReach).Select(c => c.Stop).Concat(here.Where(h => h.Along <= before).Select(h => h.Stop)).ToList();
            junction.StopSign = taken.Contains(true) || approach.Stop;junction.GiveWaySign = taken.Contains(false) || approach.GiveWay;
            controls.Clear();
            here.RemoveAll(h => h.Along <= before);
        }
        for (int i = 0; i < controls.Count; ++i) controls[i] = (controls[i].Stop, controls[i].Behind + end);
        foreach (var h in here) controls.Add((h.Stop, end - h.Along));
        controls.RemoveAll(c => c.Behind > ControlReach);
    }
    // Appends the next item's lane points (SCS world) and events (sink index, type). False once the lane ends.
    public bool Step(List<Vector3> sink, List<(int index, string type, SemaphoreKey? key)> events)
    {
        if (pendingEnd is {} pending && EndReason is null) {pendingEnd = null;return End(pending);}
        Piece = null;
        for (int attempt = 0; EndReason is null; ++attempt)
        {
            if (attempt == 4) return End("map_unresolved");
            bool? done;
            if (prefabCurve >= 0)
            {
                if (!world.Map.MapItems.TryGetValue(prefabUid, out var item) || item is not Prefab prefab) done = world.Require([frontier]) ? null : End("map_unresolved");
                else done = CrossPrefab(prefab, null, sink, events);
            }
            else done = roadPending ? EmitRoad(sink) : Advance(sink, events);
            if (done is not null) return done.Value;
        }
        return false;
    }
    bool? EmitRoad(List<Vector3> sink)
    {
        if (!world.Map.MapItems.TryGetValue(roadUid, out var item) || item is not Road road)
            return world.Require([frontier], Map.SectorSize / 2) ? null : End("map_unresolved");
        var geometry = world.Geometry(road);
        float end = increasing ? 1 : 0;
        int steps = Math.Max(1, (int)Math.Ceiling(Math.Abs(end - startT) * road.Length / 1.5));
        int from = sink.Count;
        // The lane's rank from the left and the lane count of this direction, where this piece starts.
        var ranks = geometry.Lanes(increasing);
        LaneNotes.Add((from, new("lanes", Array.IndexOf(ranks, lane), ranks.Length, null)));
        for (int i = 0; i <= steps; ++i) sink.Add(Lane.Point(road, startT + (end - startT) * i / steps, geometry.Centers[lane]));
        if (gap != Vector3.Zero) {Lane.Blend(sink, from, gap);gap = Vector3.Zero;}
        StopAtWall(sink, from, null, $"road {road.Uid:x} {road.RoadType}");
        // Speed notes: the road's country and lane class, the signs on this lane (those before a path start
        // mid-road are the history's), traffic areas; stop and give way signs wait for the next junction.
        bool whole = startT == (increasing ? 0 : 1);
        var notes = Speed(sink, from, list => SpeedNotes.Road(world, road, lane, increasing, sink, from, whole, true, list));
        Controls(sink, from, notes, null);
        var tangent = Vector3.Transform(-Vector3.UnitZ, road.InterpolateCurve(end).Rotation);
        nodeUid = (increasing ? road.ForwardNode : road.Node).Uid;fromUid = road.Uid;roadType = road.RoadType.ToString();
        EndOfRoute(sink, from, road.Uid, nodeUid, $"road {road.Uid:x} {road.RoadType}");
        frontier = sink[^1];heading = Vector2.Normalize(Lane.Flat(increasing ? tangent : -tangent));roadPending = false;started = true;
        if (Record) Trace.Add(('r', road.Uid, (increasing ? road.Node : road.ForwardNode).Uid, nodeUid, -1, frontier));
        Piece = ('r', road.Uid, nodeUid, null);
        return true;
    }
    static IMapObject? Other(INode node, ulong from) =>
        node.ForwardItem?.Uid == from ? node.BackwardItem : node.BackwardItem?.Uid == from ? node.ForwardItem : null;
    static double Left(Vector2 p, Vector2 o, Vector2 dir) => Vector2.Dot(p - o, new Vector2(-dir.Y, dir.X));
    // The side of the lane end a point lies on (the lane a lane that ends merges into).
    string Side(Vector2 target) => Left(target, Lane.Flat(frontier), heading) > 0 ? "left" : "right";
    // Two lanes go on as one: the one farther from it ends; at equal distance (0.1 m) the right one.
    bool Ends(double own, double other, Vector2 otherLane) => other < own - .1 || Math.Abs(other - own) <= .1 && Left(otherLane, Lane.Flat(frontier), heading) > 0;
    // The ends (ROS plane) and ranks from the left of the same-direction lanes that arrive at the
    // node from the item left behind: the road's lanes, or the prefab's exit curves (1 m apart).
    List<(Vector2 p, int rank)> Arriving(INode node)
    {
        var result = new List<(Vector2, int)>();
        if (!world.Map.MapItems.TryGetValue(fromUid, out var item)) return result;
        if (item is Road road)
        {
            bool inc = road.ForwardNode.Uid == node.Uid;
            LaneGeometry g;
            try {g = world.Geometry(road);} catch (InvalidOperationException) {return result;}
            var lanes = g.Lanes(inc);
            for (int r = 0; r < lanes.Length; ++r) result.Add((Lane.Flat(Lane.Point(road, inc ? 1 : 0, g.Centers[lanes[r]])), r));
        }
        else if (item is Prefab prefab && PrefabView.Of(world, prefab) is PrefabView view)
        {
            int index = prefab.Nodes.FindIndex(x => x.Uid == node.Uid);
            if (index < 0) return result;
            var ends = view.D.Nodes[view.Ppd(index)].OutputLines.Where(view.Valid).Distinct().Select(c => Lane.Flat(view.Point(c, 1))).ToList();
            var o = Lane.Flat(frontier);
            var lefts = new List<(Vector2 p, double left)>();
            foreach (var p in ends.OrderByDescending(p => Left(p, o, heading)))
                if (lefts.Count == 0 || lefts[^1].left - Left(p, o, heading) > 1) lefts.Add((p, Left(p, o, heading)));
            for (int r = 0; r < lefts.Count; ++r) result.Add((lefts[r].p, r));
        }
        return result;
    }
    bool LeadsToEntry(IMapObject next, INode node)
    {
        if (world.DestinationEntry() is not {} entry) return false;
        if (next is Road road) return entry.Follows(road.Uid, road.Node.Uid == node.Uid, rank);
        if (next is not Prefab p || PrefabView.Of(world, p) is not {} view) return false;
        int k = p.Nodes.FindIndex(n => n.Uid == node.Uid);
        return k >= 0 && view.D.Nodes[view.Ppd(k)].InputLines.Any(c => entry.Follows(p.Uid, c));
    }

    bool? Advance(List<Vector3> sink, List<(int, string, SemaphoreKey?)> events)
    {
        if (!world.Map.Nodes.TryGetValue(nodeUid, out var node)) return world.Require([frontier]) ? null : End("map_unresolved");
        if (node.ForwardItem?.Uid != fromUid && node.BackwardItem?.Uid != fromUid) return End("ambiguous");
        var next = Other(node, fromUid);
        if (next is null) return End("road_end");
        // Unresolved reference: the item lies in a sector that is not loaded yet.
        if (next is not MapItem) return world.Require([node.Position]) ? null : End("map_unresolved");
        // A way the game draws no road for (GPS lines across a terminal or yard) that leads only into a ferry
        // or a site: the lane ends where it begins (once inside one, it goes on).
        if (world.Invisible(next) && !(world.Map.MapItems.TryGetValue(fromUid, out var behind) && world.Invisible(behind)) && Sites.Into(world, node, next) is {} into && !LeadsToEntry(next, node))
            return EndAt(into.Site, into.RouteEnds, $"{(next is Road r ? $"road {r.Uid:x} {r.RoadType}" : $"prefab {((Prefab)next).Model} {next.Uid:x}")} (no road drawn) leads into");
        if (next is Road road) return EnterRoad(road, node, sink);
        if (next is Prefab prefab) return CrossPrefab(prefab, node, sink, events);
        return End("unsupported_item");
    }
    // The same join is required when choosing a service spot and when driving out of it.
    (string? Error, (LaneGeometry, bool, float, int[], double[], int, double) Connection)
        RoadConnection(Road road, INode node, Vector3 position, Vector2 direction, int laneRank)
    {
        bool nextIncreasing = road.Node.Uid == node.Uid;
        if (!nextIncreasing && road.ForwardNode.Uid != node.Uid) return ("ambiguous", default);
        LaneGeometry geometry;
        try {geometry = world.Geometry(road);} catch (InvalidOperationException) {return ("unsupported_road", default);}
        float t = nextIncreasing ? 0 : 1;
        var lanes = geometry.Lanes(nextIncreasing);
        if (lanes.Length == 0) return ("direction_change", default);
        var distances = lanes.Select(i => (double)Vector2.Distance(Lane.Flat(Lane.Point(road, t, geometry.Centers[i])), Lane.Flat(position))).ToArray();
        int pick = Array.IndexOf(distances, distances.Min());
        if (distances[pick] > Lane.JoinTolerance)
        {
            pick = Math.Clamp(laneRank, 0, lanes.Length - 1);
            if (distances[pick] > Lane.RankStepLimit)
            {
                MapLog.Error.WriteLine($"{road.RoadType}: lane at rank {pick} {distances[pick]:F2} m from the lane end [{geometry.Describe()}]");
                return ("lane_ends", default);
            }
        }
        var tangent = Vector3.Transform(-Vector3.UnitZ, road.InterpolateCurve(t).Rotation);
        double turn = Lane.Turn(direction, Lane.Flat(nextIncreasing ? tangent : -tangent));
        if (turn > Lane.JoinTurnLimit) return ("lane_ends", default);
        return (null, (geometry, nextIncreasing, t, lanes, distances, pick, turn));
    }
    // The lane continues on the next road's same-direction lane that starts at this lane's
    // end. Where lane offsets or the median change between looks, no lane starts within
    // 0.5 m: the lane at the same rank from the left continues, and the step (up to 6 m)
    // is blended. A lane change never happens here.
    bool? EnterRoad(Road road, INode node, List<Vector3> sink)
    {
        var (error, connection) = RoadConnection(road, node, frontier, heading, rank);
        if (error is not null) return End(error);
        var (geometry, nextIncreasing, t, lanes, distances, pick, turn) = connection;
        if (!Visit(road.Uid, nextIncreasing ? 1 : 0)) return End("loop");
        var start = Lane.Point(road, t, geometry.Centers[lanes[pick]]);
        if (distances[pick] > Lane.JoinTolerance) {gap = frontier - start;++Blends;MaxBlend = Math.Max(MaxBlend, distances[pick]);MapLog.Error.WriteLine($"{roadType}->{road.RoadType}: lane step {distances[pick]:F2} m blended, rank {rank}");}
        else MaxJoin = Math.Max(MaxJoin, distances[pick]);
        MaxJoinTurn = Math.Max(MaxJoinTurn, turn);
        // This lane ends here when another lane arriving at the node continues on the same lane
        // of this road and lies closer to it (a lane drop between two roads); it merges towards it.
        {
            var target = Lane.Flat(start);
            double own = distances[pick];
            foreach (var (p, r) in Arriving(node))
            {
                if (Vector2.Distance(p, Lane.Flat(frontier)) < .5f) continue;   // this lane
                var d = lanes.Select(i => (double)Vector2.Distance(Lane.Flat(Lane.Point(road, t, geometry.Centers[i])), p)).ToArray();
                int other = Array.IndexOf(d, d.Min());
                if (d[other] > Lane.JoinTolerance) {other = Math.Clamp(r, 0, lanes.Length - 1);if (d[other] > Lane.RankStepLimit) continue;}
                if (other != pick || !Ends(own, d[other], p)) continue;
                LaneNotes.Add((sink.Count, LaneNote.End(Side(target))));
                MapLog.Error.WriteLine($"{roadType}->{road.RoadType}: lane at rank {rank} ends, merges {Side(target)} into rank {pick} ({own:F2} m against {d[other]:F2} m)");
                break;
            }
        }
        roadUid = road.Uid;startT = t;lane = lanes[pick];increasing = nextIncreasing;roadPending = true;rank = pick;
        return EmitRoad(sink);
    }
    // Continues along the prefab's navigation curves. The through exit is, among the exits
    // within 30 deg of the heading, the one with most lanes leaving it, then the same road
    // look as the road before, then the smallest heading change; exits within 2 deg of it
    // with equal lanes and look are a split. When this lane reaches the through exit (or a
    // split branch), the branch keeping the lane's rank from the left wins. Otherwise
    // (junction without a straight-on carriageway, exit-only lane, curve inside the prefab
    // the truck started on) the lane follows its exit with the smallest heading change.
    // Traffic lights and toll gates on the chosen curves are reported as events.
    enum Access {Blocked, Restricted, Through, Stop}
    Access access;

    // The exporter has already loaded every sector. Use the same through paths as a destination route.
    public static bool NeedsApproach(World world, Prefab prefab, PrefabView view, string kind)
    {
        if (prefab.Ferry is not null || prefab.IsFerryEntrance) return false;
        var goals = world.Services(prefab).Where(s => Sites.ServiceKind(s.ServiceType) == kind).ToList();
        if (goals.Count == 0) return false;
        bool through = false, connected = false;
        for (int k = 0; k < view.N; ++k)
            foreach (int curve in view.D.Nodes[k].InputLines.Where(view.Valid).Distinct())
            {
                var entry = prefab.Nodes[view.MapIndex(k)];
                if (Other(entry, prefab.Uid) is not (Road or Prefab)) continue;
                connected = true;
                var at = view.Point(curve, 0);var dir = view.Direction(curve, 0);
                var walker = new LaneWalker(world, new(null, prefab, 0, curve, true, 0, World.LaneSpacing), at, new(dir.X, 0, -dir.Y));
                var goal = goals.MinBy(s => Vector3.Distance(s.Node.Position, at))!.Node.Position;
                walker.CrossPrefab(prefab, entry, [], [], Lane.Flat(goal));
                if (walker.access is Access.Stop or Access.Restricted) return false;
                through |= walker.access == Access.Through;
            }
        return !connected || through;
    }

    bool? CrossPrefab(Prefab prefab, INode? node, List<Vector3> sink, List<(int index, string type, SemaphoreKey? key)> events, Vector2? destination = null)
    {
        if (prefab.Ferry is not null || prefab.IsFerryEntrance) return EndAt(Sites.Of(world, prefab, node?.Uid ?? 0)!, false, $"prefab {prefab.Model} {prefab.Uid:x} is a ferry entrance");
        if (destination is null && world.Require(prefab.Nodes.Select(n => n.Position))) return null;
        // Restored when the route lookahead loads sectors and the step starts over.
        int startCurve = prefabCurve;var startHeading = heading;
        var view = PrefabView.Of(world, prefab);
        var site = Sites.Of(world, prefab, node?.Uid ?? 0);
        bool routeEnds = destination is not null || world.Route is {Last: {} last} && (last.Uid == prefab.Uid || last.Exit == node?.Uid);
        bool service = routeEnds && site is not null && ServiceStop.Supports(site.Kind);
        if (node is not null && site is not null)
        {
            int at = prefab.Nodes.FindIndex(x => x.Uid == node.Uid);
            bool truckWay = view is not null && at >= 0 && view.D.Nodes[view.Ppd(at)].InputLines.Any(view.Valid);
            if (!truckWay || routeEnds && !service) return EndAt(site, routeEnds, $"prefab {prefab.Model} {prefab.Uid:x}");
        }
        if (view is null)
        {
            var desc = world.Descriptor(prefab);
            MapLog.Error.WriteLine($"prefab {prefab.Model} {prefab.Uid:x}: {(desc is null ? "no descriptor" : $"descriptor with {desc.Nodes.Count} nodes / {desc.NavCurves.Count} curves for {prefab.Nodes.Count} map nodes")}");
            // A piece without navigation curves (crossing, bridge, decoration or minor
            // junction inserted into a road) is crossed at the same lateral offset.
            return node is not null ? PassThrough(prefab, node, sink) : End("prefab_unsupported");
        }
        var d = view.D;
        int n = view.N, kIn = -1, start;
        float fromT = 0;
        double join = 0, joinTurn = 0;
        int[] inputs;
        var entryPoint = Lane.Flat(frontier);
        if (node is not null)
        {
            int entry = prefab.Nodes.FindIndex(x => x.Uid == node.Uid);
            if (entry < 0) return End("ambiguous");
            kIn = view.Ppd(entry);
            inputs = d.Nodes[kIn].InputLines.Where(view.Valid).Distinct().ToArray();
            if (inputs.Length == 0) return End("prefab_no_lane");
            start = -1;
        }
        else
        {
            // Path start inside this prefab: on curve prefabCurve at startT.
            start = prefabCurve;fromT = startT;inputs = [start];prefabCurve = -1;
            heading = view.Direction(start, fromT);
        }
        var exitOf = new Dictionary<int, int>();
        for (int k = 0; k < n; ++k) foreach (var c in d.Nodes[k].OutputLines.Where(view.Valid)) exitOf.TryAdd(c, k);
        var paths = new List<(int start, List<int> curves, int exit, float length)>();
        void Walk(List<int> path)
        {
            if (paths.Count > 4096 || path.Count > 48) return;
            int last = path[^1];
            if (exitOf.TryGetValue(last, out var k)) {if (k != kIn) paths.Add((path[0], path, k, path.Sum(c => d.NavCurves[c].Length)));return;}
            foreach (var next in d.NavCurves[last].NextLines.Where(view.Valid).Distinct()) if (!path.Contains(next)) Walk([..path, next]);
        }
        foreach (var c in inputs) Walk([c]);
        if (node is not null)
        {
            // This lane's entry curve starts where the road lane ended. Where the prefab has
            // no curve for it (the lane ends at the prefab) or its curve leads nowhere, the
            // nearest entry curve that reaches an exit, up to one lane away, takes over (merge).
            var reachable = paths.Select(p => p.start).ToHashSet();
            var ranked = inputs.OrderBy(c => Vector2.Distance(Lane.Flat(view.Point(c, 0)), entryPoint)).ToList();
            start = ranked.Where(reachable.Contains).DefaultIfEmpty(ranked[0]).First();
            join = Vector2.Distance(Lane.Flat(view.Point(start, 0)), entryPoint);
            joinTurn = Lane.Turn(heading, view.Direction(start, 0));
            if (join > Lane.MergeLimit || joinTurn > Lane.JoinTurnLimit)
            {
                MapLog.Error.WriteLine($"prefab {prefab.Model} {prefab.Uid:x}: entry curve {start} {join:F2} m, {joinTurn:F1} deg from the lane end ({inputs.Length} entry curves)");
                return End("prefab_lane_mismatch");
            }
        }
        // Lateral position, left of the travel direction positive; lanes closer than 1 m count once.
        static double Left(Vector2 p, Vector2 o, Vector2 dir) => Vector2.Dot(p - o, new Vector2(-dir.Y, dir.X));
        static int Rank(double value, IEnumerable<double> all) => Lanes(all.Where(v => v > value + 1));
        static int Lanes(IEnumerable<double> all) {int count = 0;double last = double.NegativeInfinity;foreach (var v in all.Order()) {if (v > last + 1) ++count;last = v;}return count;}
        var entryHeading = heading;
        var exits = paths.GroupBy(p => p.exit).Select(g =>
        {
            // Lanes and ranks count the whole carriageway leaving this node, also lanes
            // joining from other entries (an on-ramp merging into the motorway).
            var dir = view.Direction(g.First().curves[^1], 1);
            var o = Lane.Flat(view.ToWorld(d.Nodes[g.Key].Position));
            var offsets = d.Nodes[g.Key].OutputLines.Where(view.Valid).Distinct().ToDictionary(c => c, c => Left(Lane.Flat(view.Point(c, 1)), o, dir));
            var item = Other(prefab.Nodes[view.MapIndex(g.Key)], prefab.Uid);
            bool sameLook = item is Road r && r.RoadType.ToString() == roadType;
            return (k: g.Key, lanes: Lanes(offsets.Values), sameLook, turn: Lane.Turn(entryHeading, dir), offsets, item);
        }).OrderByDescending(e => e.lanes).ThenByDescending(e => e.sameLook).ThenBy(e => e.turn).ToList();
        string Describe() => string.Join(' ', exits.Select(e => $"{e.k}:{e.lanes}:{(e.item as Road)?.RoadType.ToString() ?? e.item?.GetType().Name ?? "none"}:{e.turn:F1}"));
        var entryOffsets = inputs.Select(c => Left(Lane.Flat(view.Point(c, 0)), entryPoint, heading)).ToArray();
        int entryRank = node is null ? 0 : Rank(Left(Lane.Flat(view.Point(start, 0)), entryPoint, heading), entryOffsets);
        var options = exits.SelectMany(e => paths.Where(p => p.start == start && p.exit == e.k)
            .Select(p => (exit: e, path: p, shift: node is null ? 0 : Math.Abs(Rank(e.offsets[p.curves[^1]], e.offsets.Values) - entryRank)))).ToList();
        if (options.Count == 0 && service && node is not null) return EndAt(site!, true, "no exit from");
        if (options.Count == 0) {MapLog.Error.WriteLine($"prefab {prefab.Model} {prefab.Uid:x}: curve {start} reaches no exit [{Describe()}]");return End("prefab_no_exit");}
        // Paths the game closes to the player (PlayerLimiters.cs): a limiter building across the
        // path or across the lane it leads into within 15 m past the exit node (walls stand at the
        // prefab's node). The rules below choose among the open paths; when every path is closed they
        // choose as before and the lane ends at the wall (player_blocked).
        var closedPaths = new Dictionary<string, (int Index, float T, Vector2 Point, ulong Uid, string Scheme)?>();
        (int Index, float T, Vector2 Point, ulong Uid, string Scheme)? Closed(List<int> curves, int exit)
        {
            string key = string.Join(',', curves) + ">" + exit;
            if (closedPaths.TryGetValue(key, out var known)) return known;
            var line = PlayerLimiters.PathLine(view, curves, fromT, node is not null ? frontier : null);
            line.AddRange(PlayerLimiters.After(world, prefab, view, exit, line[^1], view.Direction(curves[^1], 1)));
            return closedPaths[key] = world.Limiters.FirstCrossing(line);
        }
        foreach (var g in options.GroupBy(o => o.exit.k))
            if (g.All(o => Closed(o.path.curves, o.exit.k) is not null) && Closed(g.First().path.curves, g.Key) is {} wall)
                MapLog.Error.WriteLine($"prefab {prefab.Model} {prefab.Uid:x}: exit {g.Key} closed to the player by {wall.Scheme} {wall.Uid:x} at ({wall.Point.X:F1}, {wall.Point.Y:F1})");
        var open = options.Where(o => Closed(o.path.curves, o.exit.k) is null).ToList();
        // Of those, the paths without a curve traffic rule that bars trucks (toll_small, no_trucks,
        // escort_only, buses_only, rail_tram: the toll booths' rule): the road is open
        // but not to a truck. Only when some path is left.
        bool Barred(List<int> curves) => curves.Any(c => TruckBarred(d.NavCurves[c].TrafficRule.ToString()));
        var legal = open.Where(o => !Barred(o.path.curves)).ToList();
        foreach (var g in open.GroupBy(o => o.exit.k))
            if (legal.Count > 0 && g.All(o => Barred(o.path.curves)))
                MapLog.Error.WriteLine($"prefab {prefab.Model} {prefab.Uid:x}: exit {g.Key} barred to trucks by the rule {string.Join(',', g.First().path.curves.Select(c => d.NavCurves[c].TrafficRule.ToString()).Where(TruckBarred).Distinct())}");
        var usable = legal.Count > 0 ? legal : open.Count > 0 ? open : options;
        int through = exits.FindIndex(e => e.turn <= 30);
        bool Main((int k, int lanes, bool sameLook, double turn, Dictionary<int, double> offsets, IMapObject? item) e) =>
            through >= 0 && e.lanes == exits[through].lanes && e.sameLook == exits[through].sameLook && e.turn - exits[through].turn < 2;
        var main = usable.Where(o => Main(o.exit)).ToList();
        // No straight-on carriageway for this lane: follow its smallest heading change.
        var best = main.Count > 0 ? main.OrderBy(o => o.shift).ThenBy(o => o.exit.turn).ThenBy(o => o.path.length).First()
            : usable.OrderBy(o => o.exit.turn).ThenBy(o => o.shift).ThenBy(o => o.path.length).First();
        string rule = main.Count > 0 ? (main.Select(o => o.exit.k).Distinct().Count() > 1 ? "split" : "through") : options.Any(o => Main(o.exit)) ? "through_closed" : through < 0 ? "smallest_turn" : "lane_leaves_through";
        // --route: the route's exit when this lane's curves reach it (route_turn when it is not the
        // exit chosen above); otherwise the choice above and route_lane_mismatch with the entry
        // lanes, ranked from the left like entryRank, whose curves reach the route's exit.
        // The route's later prefabs (RouteAhead): of the paths to the route's exit, the one
        // leaving into the lane that follows the route farthest without a lane change wins when this
        // lane's usual path (the order above) falls short of it (the lane added beside this one when
        // only it leads to the next exit). When every path of this lane falls short of another entry
        // lane's, route_lane_mismatch names the entry lanes that get farthest here, before the lane
        // added here is the only way. A mismatch's lanes_ok keep, of the lanes reaching the route's
        // exit, those that get farthest (all of them when they get equally far).
        RouteGuide.Note? note = null, early = null;
        string? mergeAtEntry = null;
        string? steered = null;
        ulong? routeWants = null;
        // A path starting inside the prefab takes the route's pass of it whose exit its curve reaches
        // (a route back through a roundabout passes the prefabs before it twice).
        bool Reaches(ulong exitNode) => options.Any(o => prefab.Nodes[view.MapIndex(o.exit.k)].Uid == exitNode);
        ServiceStop? stop = null;
        if (service && (destination ?? world.Route?.Goal) is Vector2 goal)
        {
            var throughPaths = legal.Where(o =>
            {
                int lastCurve = o.path.curves[^1];
                var exit = prefab.Nodes[view.MapIndex(o.exit.k)];
                int exitLane = Rank(o.exit.offsets[lastCurve], o.exit.offsets.Values);
                return o.exit.item is Prefab || o.exit.item is Road road &&
                    RoadConnection(road, exit, view.Point(lastCurve, 1), view.Direction(lastCurve, 1), exitLane).Error is null;
            }).OrderBy(o => o.shift).ThenBy(o => o.path.length).ToList();
            stop = ServiceStop.Choose(view, world.Services(prefab), goal, throughPaths.Select(o => o.path.curves).ToList(), fromT, out int which);
            if (destination is not null)
            {
                access = stop is not null ? Access.Stop : open.Count < options.Count ? Access.Restricted : throughPaths.Count > 0 ? Access.Through : Access.Blocked;
                return true;
            }
            if (stop is not null) best = throughPaths[which];
            else if (world.Approach(prefab.Uid) is {} mapped && throughPaths.Count > 0)
            {
                int index = throughPaths.FindIndex(o =>
                {
                    var points = new List<Vector3>();
                    for (int i = 0; i < o.path.curves.Count; ++i)
                        ServiceStop.Append(points, view, o.path.curves[i], i == 0 ? fromT : 0, i == 0);
                    return mapped.Trim(points, 0);
                });
                if (index >= 0) best = throughPaths[index];
                else if (node is not null) return EndAt(site!, true, "no lane to the mapped entry in");
            }
            else if (node is not null) return EndAt(site!, true, "no truck path through a service spot in");
        }
        if (stop is null && world.DestinationEntry() is {} incoming && world.Route?.Exit(prefab.Uid, node?.Uid, node is null ? Reaches : null) is null)
        {
            var access = legal.OrderByDescending(o => o.path.curves.Count(c => incoming.Follows(prefab.Uid, c))).FirstOrDefault();
            if (access.path.curves is {} route && route.Any(c => incoming.Follows(prefab.Uid, c))) best = access;
        }
        if (stop is null && world.Route?.Exit(prefab.Uid, node?.Uid, node is null ? Reaches : null) is ulong routeNode && prefab.Nodes.FindIndex(x => x.Uid == routeNode) is int routeIndex and >= 0)
        {
            routeWants = routeNode;
            int routeExit = view.Ppd(routeIndex);
            var onRoute = options.Where(o => o.exit.k == routeExit).OrderBy(o => o.shift).ThenBy(o => o.path.length).ToList();
            // no ordinary path of this lane reaches the route's exit. The route turns back through
            // the prefab (its exit is the entry node), or only small-vehicle curves lead there (the
            // game's GPS routes the player's truck along them): those paths, fewest such curves first.
            var fallback = onRoute.Count == 0 ? LaneGraph.RouteFallback(view, start, kIn, routeExit) : [];
            // The route's exit as an entry of exits, its lanes counted with the small-vehicle curves these paths end on.
            (int k, int lanes, bool sameLook, double turn, Dictionary<int, double> offsets, IMapObject? item) RouteExitEntry(List<(int start, List<int> curves, int exit, float length)> to)
            {
                var exitDir = view.Direction(to[0].curves[^1], 1);
                var exitAt = Lane.Flat(view.ToWorld(d.Nodes[routeExit].Position));
                var ends = to.Select(p => p.curves[^1]).ToHashSet();
                var exitOffsets = d.Nodes[routeExit].OutputLines.Where(c => view.Valid(c) || ends.Contains(c)).Distinct().ToDictionary(c => c, c => Left(Lane.Flat(view.Point(c, 1)), exitAt, exitDir));
                var exitItem = Other(prefab.Nodes[routeIndex], prefab.Uid);
                return (routeExit, Lanes(exitOffsets.Values), exitItem is Road exitRoad && exitRoad.RoadType.ToString() == roadType, Lane.Turn(entryHeading, exitDir), exitOffsets, exitItem);
            }
            if (fallback.Count > 0)
            {
                var exitEntry = RouteExitEntry(fallback);
                onRoute = fallback.Select(p => (exit: exitEntry, path: p, shift: node is null ? 0 : Math.Abs(Rank(exitEntry.offsets[p.curves[^1]], exitEntry.offsets.Values) - entryRank)))
                    .OrderBy(x => x.path.curves.Count(c => !view.Valid(c))).ThenBy(x => x.shift).ThenBy(x => x.path.length).ToList();
                MapLog.Error.WriteLine($"prefab {prefab.Model} {prefab.Uid:x}: route exit {routeExit} only {(routeExit == kIn ? "back through the entry node" : "along small-vehicle curves")}: curves [{string.Join(',', onRoute[0].path.curves)}]");
            }
            // Open paths first (a closed one only when the route leaves no other; the lane then ends at the wall).
            if (onRoute.Any(x => Closed(x.path.curves, routeExit) is null)) onRoute = onRoute.Where(x => Closed(x.path.curves, routeExit) is null).ToList();
            else if (onRoute.Count > 0) MapLog.Error.WriteLine($"prefab {prefab.Model} {prefab.Uid:x}: the route's exit {routeExit} is closed to the player");
            if (onRoute.Any(x => !Barred(x.path.curves))) onRoute = onRoute.Where(x => !Barred(x.path.curves)).ToList();
            // Every entry lane's paths to the route's exit; an entry lane no ordinary path takes there, its fallback.
            var routePaths = paths.Where(p => p.exit == routeExit).Concat(fallback).ToList();
            foreach (int c in inputs)
                if (c != start && !routePaths.Any(p => p.start == c)) routePaths.AddRange(LaneGraph.RouteFallback(view, c, kIn, routeExit));
            var directPaths = node is null ? routePaths : LaneGraph.DirectRoutePaths(world, view, kIn, routeExit, routePaths);
            bool needsCircuit = false;
            if (directPaths.Count != routePaths.Count && onRoute.Count > 0)
            {
                var directOptions = onRoute.Where(o => directPaths.Any(p => p.curves.SequenceEqual(o.path.curves))).ToList();
                needsCircuit = directOptions.Count == 0;
                if (!needsCircuit) onRoute = directOptions;
            }
            var lanesOk = directPaths.Select(p => node is null ? 0 : Rank(Left(Lane.Flat(view.Point(p.start, 0)), entryPoint, heading), entryOffsets)).Distinct().Order().ToArray();
            var routeOffsets = RouteAhead.ExitOffsets(view, routePaths, routeExit);
            ahead.Reset();
            bool exitLoaded = world.Map.Nodes.TryGetValue(prefab.Nodes[routeIndex].Uid, out var routeExitNode);
            if (!exitLoaded) ahead.Missing.Add(prefab.Nodes[routeIndex].Position);
            // Every lane leaving the route's exit: its rank there and how far it follows the route.
            var exitLanes = routeOffsets.ToDictionary(x => x.Key, x => (rank: RouteAhead.Rank(x.Value, routeOffsets.Values), reach: !exitLoaded ? RouteAhead.Clear
                : ahead.Reach(routeExitNode!, prefab.Uid, Lane.Flat(view.Point(x.Key, 1)), RouteAhead.Rank(x.Value, routeOffsets.Values), view.Direction(x.Key, 1))));
            int Reach(List<int> curves) => exitLanes[curves[^1]].reach;
            // A lane leaving the route's exit next to the end of curves that gets as far as farthest: one lane change
            // past this prefab still reaches it, and the later prefab where this lane parts from the route says so.
            bool NeighbourReaches(List<int> curves, int farthest) =>
                exitLanes.Values.Any(x => Math.Abs(x.rank - exitLanes[curves[^1]].rank) == 1 && x.reach >= farthest);
            var reach = onRoute.Select(o => Reach(o.path.curves)).ToList();
            // Per entry curve reaching the route's exit, the farthest any of its paths gets.
            var startReach = directPaths.GroupBy(p => p.start).ToDictionary(g => g.Key, g => g.Max(p => Reach(p.curves)));
            // Items ahead in sectors not loaded yet: load them once for this prefab and do it again.
            if (ahead.Missing.Count > 0 && aheadLoaded != prefab.Uid)
            {
                aheadLoaded = prefab.Uid;
                if (world.Require(ahead.Missing, (float)RouteAhead.Horizon)) {prefabCurve = startCurve;heading = startHeading;return null;}
            }
            int farthest = startReach.Values.DefaultIfEmpty(RouteAhead.Clear).Max();
            var lanesAhead = node is null ? [] : startReach.Where(x => x.Value == farthest).Select(x => Rank(Left(Lane.Flat(view.Point(x.Key, 0)), entryPoint, heading), entryOffsets)).Distinct().Order().ToArray();
            string Blocker(int r) => ahead.Blockers.TryGetValue(r, out var b) ? $"prefab {b.Prefab:x} {b.Along:F0} m on" : "a later prefab";
            if (needsCircuit)
            {
                // Keep a connected path if the truck enters on this lane, and tell the planner
                // where it could still move over to take the first connection to the GPS exit.
                best = onRoute[0];rule = "route";++RouteTaken;
                note = new("route_lane_mismatch", prefab.Uid, routeNode, lanesAhead, entryRank)
                    {Leave = Parting(best.path.curves, directPaths.Select(p => p.curves).ToList()), Reason = "route_circuit"};
                steered = $"lane rank {entryRank} has to circle the prefab to take exit {routeExit}, lanes [{string.Join(',', lanesAhead)}] do not";
            }
            else if (onRoute.Count > 0)
            {
                if (best.exit.k != routeExit) note = new("route_turn", prefab.Uid, routeNode, lanesOk, entryRank);
                best = onRoute[0];rule = "route";++RouteTaken;
                int mine = reach.Max();
                if (reach[0] < mine)
                {
                    int i = reach.IndexOf(mine);
                    steered = $"curves [{string.Join(',', onRoute[0].path.curves)}] lead into a lane that misses the route's exit at {Blocker(reach[0])}: curves [{string.Join(',', onRoute[i].path.curves)}] instead"
                        + (mine == RouteAhead.Clear ? "" : $" (they miss it at {Blocker(mine)})");
                    best = onRoute[i];rule = "route_ahead";
                }
                else if (mine < farthest && node is not null && NeighbourReaches(onRoute[0].path.curves, farthest))
                    MapLog.Error.WriteLine($"prefab {prefab.Model} {prefab.Uid:x}: route ahead: lane rank {entryRank} misses the route's exit at {Blocker(mine)}, the lane beside it past the route's exit {routeExit} gets as far as lanes [{string.Join(',', lanesAhead)}]{PathWords}");
                else if (mine < farthest && node is not null)
                {
                    early = new("route_lane_mismatch", prefab.Uid, routeNode, lanesAhead, entryRank);
                    steered = $"lane rank {entryRank} misses the route's exit at {Blocker(mine)}, lanes [{string.Join(',', lanesAhead)}] get farther";
                }
            }
            else if (node is null && lanesAhead.Length == 0 && lanesOk.Length == 0 && InsideEntry(routeExit) is {} inside)
            {
                // A path that starts inside the prefab (a lane change or reset there) has no entry lanes of its own, so
                // lanes_ok was empty ("no lane gets there"): the entry lanes of the node its curve
                // comes from that reach the route's exit, and the one it came from, as if it had come in there.
                note = new("route_lane_mismatch", prefab.Uid, routeNode, inside.ok, inside.lane);
                MapLog.Error.WriteLine($"prefab {prefab.Model} {prefab.Uid:x}: path inside the prefab misses the route's exit {routeExit}: entry lanes [{string.Join(',', inside.ok)}] reach it, lane {inside.lane}");
            }
            else note = new("route_lane_mismatch", prefab.Uid, routeNode, lanesAhead.Length > 0 ? lanesAhead : lanesOk, entryRank)
                {Leave = node is null ? null : Parting(best.path.curves, directPaths.Select(p => p.curves).ToList())};
            // Every path of this lane closed to the player while an open path of another entry lane, one lane away, takes the
            // route on: this lane ends at the entry and merges into that one, instead of running to the wall.
            if (onRoute.Count == 0 && node is not null && open.Count == 0)
            {
                var merges = routePaths.Where(p => p.start != start && Closed(p.curves, routeExit) is null)
                    .Select(p => (path: p, gap: Vector2.Distance(Lane.Flat(view.Point(p.start, 0)), entryPoint)))
                    .Where(x => x.gap <= Lane.MergeLimit && Lane.Turn(entryHeading, view.Direction(x.path.start, 0)) <= Lane.JoinTurnLimit)
                    .OrderBy(x => Barred(x.path.curves)).ThenBy(x => x.gap).ThenBy(x => x.path.curves.Count(c => !view.Valid(c))).ThenBy(x => x.path.length).ToList();
                if (merges.Count > 0)
                {
                    var into = merges[0].path;
                    var exitEntry = RouteExitEntry(routePaths.Where(p => p.exit == routeExit).ToList());
                    best = (exitEntry, into, Math.Abs(Rank(exitEntry.offsets[into.curves[^1]], exitEntry.offsets.Values) - entryRank));
                    string side = Left(Lane.Flat(view.Point(into.start, 0)), entryPoint, entryHeading) > 0 ? "left" : "right";
                    MapLog.Error.WriteLine($"prefab {prefab.Model} {prefab.Uid:x}: every path of lane rank {entryRank} is closed to the player: it merges {side} into entry curve {into.start} {merges[0].gap:F2} m away, curves [{string.Join(',', into.curves)}] to the route's exit {routeExit}");
                    start = into.start;join = merges[0].gap;joinTurn = Lane.Turn(entryHeading, view.Direction(start, 0));
                    mergeAtEntry = side;rule = "route_merge";++RouteTaken;
                }
            }
        }
        // Metres along this lane's path from the prefab's entry to where it is half a lane farther from every path to
        // the route's exit than at the entry (past there no lane change reaches them); null: it never gets so far.
        double? Parting(List<int> mine, List<List<int>> route)
        {
            List<(double Along, Vector2 At)> Samples(List<int> curves)
            {
                var list = new List<(double, Vector2)>();
                double along = 0;
                foreach (int c in curves)
                {
                    float length = d.NavCurves[c].Length;
                    int steps = Math.Max(1, (int)Math.Ceiling(length));
                    for (int i = 0; i < steps; ++i) list.Add((along + length * i / steps, Lane.Flat(view.Point(c, (float)i / steps))));
                    along += length;
                }
                return list;
            }
            var theirs = route.SelectMany(Samples).Select(x => x.At).ToList();
            if (theirs.Count == 0) return null;
            double Gap(Vector2 p) => theirs.Min(q => Vector2.Distance(p, q));
            var own = Samples(mine);
            double atEntry = Gap(own[0].At);
            foreach (var (along, at) in own) if (Gap(at) > atEntry + World.LaneSpacing / 2) return along;
            return null;
        }
        // For a path starting inside the prefab on curve start: the entry node one of whose entry curves reaches start, its
        // entry curves (1 m apart count once, ranked from the left like entryRank) that reach exit k, and the rank of the one
        // reaching start that does not reach k (the lane the truck is in). Null when there is none, or none reaches k.
        (int[] ok, int lane)? InsideEntry(int k)
        {
            bool Exists(int c) => c >= 0 && c < d.NavCurves.Count;
            HashSet<int> Reach(int c0, Func<int, bool> follow)
            {
                var seen = new HashSet<int>();var stack = new Stack<int>([c0]);
                while (stack.Count > 0) {int x = stack.Pop();if (!seen.Add(x)) continue;foreach (var y in d.NavCurves[x].NextLines.Where(follow)) stack.Push(y);}
                return seen;
            }
            var outs = d.Nodes[k].OutputLines.Where(view.Valid).ToHashSet();
            var smallOuts = d.Nodes[k].OutputLines.Where(Exists).ToHashSet();
            for (int kk = 0; kk < n; ++kk)
            {
                var ins = d.Nodes[kk].InputLines.Where(view.Valid).Distinct().ToArray();
                var reach = ins.ToDictionary(c => c, c => Reach(c, view.Valid));
                int from = Array.FindIndex(ins, c => reach[c].Contains(start) && !reach[c].Overlaps(outs));
                if (from < 0) continue;
                var o = Lane.Flat(view.Point(ins[from], 0));var h = view.Direction(ins[from], 0);
                var offsets = ins.Select(c => Left(Lane.Flat(view.Point(c, 0)), o, h)).ToArray();
                // The walker's fallback: an entry lane reaching k only along small-vehicle curves reaches it too.
                var ok = ins.Where(c => reach[c].Overlaps(outs) || Reach(c, Exists).Overlaps(smallOuts)).Select(c => Rank(Left(Lane.Flat(view.Point(c, 0)), o, h), offsets)).Distinct().Order().ToArray();
                return ok.Length == 0 ? null : (ok, Rank(0, offsets));
            }
            return null;
        }
        // Prefer a reachable truck booth to a bypass. Once inside, keep the current
        // entry and consider only continuations available from this curve.
        RouteGuide.Note? boothNote = null;
        if (stop is null && TollPlaza(world, d))
        {
            int plazaIn = kIn >= 0 ? kIn : Enumerable.Range(0, n).FirstOrDefault(k => LaneGraph.Paths(view, d.Nodes[k].InputLines.Where(view.Valid).Distinct(), k, exitOf).Any(p => p.curves.Contains(start)), -1);
            int LaneOf(int c) => Rank(Left(Lane.Flat(view.Point(c, 0)), entryPoint, entryHeading), entryOffsets);
            var usableBooths = plazaIn < 0 ? [] : PlazaBooths(world, view, plazaIn, best.exit.k, LaneOf).Where(b => Usable(world, b)).ToList();
            var boothCurves = usableBooths.SelectMany(b => b.Curves).ToHashSet();
            bool Free(List<int> curves) => !Barred(curves) && curves.All(c => world.CurveSemaphore(d, d.NavCurves[c].SemaphoreId) is not {} s || !World.IsBarrier(world.Resolve(s)));
            bool Booth(List<int> curves) => !Barred(curves) && curves.Any(boothCurves.Contains);
            var reachable = paths.Where(p => p.exit == best.exit.k && Closed(p.curves, p.exit) is null).ToList();
            var continuations = options.Where(o => o.exit.k == best.exit.k && Closed(o.path.curves, o.exit.k) is null).ToList();
            // Rewalking the approach must not swap an already selected arm
            // just because the new origin changes the shortest continuation.
            // Revalidate truck access, direction, closures and the GPS exit.
            if (PreferredBooth is {} target && target.Prefab == prefab.Uid)
            {
                PreferredBooth = null;
                var arm = usableBooths.Find(b => b.Semaphore.SemaphoreId == target.Arm);
                if (arm is not null)
                {
                    var same = continuations.Where(o => !Barred(o.path.curves) && o.path.curves.Any(arm.Curves.Contains))
                        .OrderBy(o => o.shift).ThenBy(o => o.path.length).ToList();
                    if (same.Count != 0) best = same[0];
                }
            }
            bool preferBooth = continuations.Any(o => Booth(o.path.curves)) || (node is not null && reachable.Any(p => Booth(p.curves)));
            bool Passable(List<int> curves) => preferBooth ? Booth(curves) : Free(curves);
            if (!Passable(best.path.curves))
            {
                var via = continuations.Where(o => Passable(o.path.curves)).OrderBy(o => o.shift).ThenBy(o => o.path.length).ToList();
                var lanes = reachable.Where(p => Passable(p.curves)).Select(p => LaneOf(p.start)).Distinct().Order().ToArray();
                if (via.Count > 0)
                {
                    MapLog.Error.WriteLine($"prefab {prefab.Model} {prefab.Uid:x}: toll booth: curves [{string.Join(',', best.path.curves)}] reach no booth the truck can use, curves [{string.Join(',', via[0].path.curves)}] do");
                    best = via[0];
                }
                else if (lanes.Length > 0 && node is not null && note?.Type != "route_lane_mismatch" && early is null)
                {
                    boothNote = new("route_lane_mismatch", prefab.Uid, prefab.Nodes[view.MapIndex(best.exit.k)].Uid, lanes, entryRank) {Reason = "toll_booth"};
                    MapLog.Error.WriteLine($"prefab {prefab.Model} {prefab.Uid:x}: toll booth: lane rank {entryRank} reaches no booth the truck can use, lanes [{string.Join(',', lanes)}] reach booths [{string.Join(',', usableBooths.Select(b => b.Semaphore.SemaphoreId))}]{(preferBooth ? "" : " (bypass)")}");
                }
            }
        }
        var (chosenExit, chosen, _) = best;
        if (options.Select(o => o.exit.k).Distinct().Count() > 1) ++Choices;
        int exitRank = Rank(chosenExit.offsets[chosen.curves[^1]], chosenExit.offsets.Values);
        if (!Visit(prefab.Uid, kIn)) return End("loop");
        int from = sink.Count;
        if (note is not null) RouteEvents.Add((from, note));
        if (early is not null) RouteEvents.Add((from, early));
        if (boothNote is not null) RouteEvents.Add((from, boothNote));
        if (steered is not null) MapLog.Error.WriteLine($"prefab {prefab.Model} {prefab.Uid:x}: route ahead: {steered}{PathWords}");
        var curveFirst = new int[chosen.curves.Count];
        for (int i = 0; i < chosen.curves.Count; ++i)
        {
            var curve = d.NavCurves[chosen.curves[i]];
            float t0 = i == 0 ? fromT : 0;
            curveFirst[i] = i == 0 ? from : sink.Count - 1;
            // A traffic light or barrier on this curve: one event per prefab and SemaphoreId, where
            // the first curve with it begins (stop line). The path itself continues. The key
            // (prefab, SemaphoreId) is the one the game's semaphores in memory carry (README).
            int id = curve.SemaphoreId;
            var semaphore = world.CurveSemaphore(d, id);
            // A UseProfile semaphore takes its profile slot's type (what the game's semaphore
            // holds); an unresolved slot stays UseProfile and counts as a traffic light.
            var resolved = semaphore is null ? default : world.Resolve(semaphore);
            if (semaphore is not null && resolved is not (SemaphoreType.ModelOnly or SemaphoreType.TrafficLightVirtual))
            {
                string type = World.IsBarrier(resolved) ? "toll_gate" : "traffic_light";
                if (!events.Any(e => e.index >= from && e.key?.SemaphoreId == semaphore.SemaphoreId))
                {
                    // The locators of this SemaphoreId (a level crossing has two barriers; opposite
                    // approaches of a junction share a light phase): position and -Z axis (a light's
                    // controlled travel direction). s_locator takes the one nearest the path (below).
                    var locators = d.Semaphores.Where(s => s.SemaphoreId == semaphore.SemaphoreId).Select(s => (view.ToWorld(s.Position), Lane.Flat(view.Rotate(Vector3.Transform(-Vector3.UnitZ, s.Rotation))))).ToArray();
                    events.Add((Math.Max(from, sink.Count - 1), type, new(prefab.Uid, semaphore.SemaphoreId, resolved.ToString(), semaphore.Type.ToString(), semaphore.Profile.ToString()) {Locators = locators}));
                }
            }
            ServiceStop.Append(sink, view, chosen.curves[i], t0, i == 0);
        }
        // Lane notes: where the path starts inside the prefab, the rank and count of the exit (no
        // road before); and whether the followed lane ends in this prefab (LaneEndIn).
        if (node is null) LaneNotes.Add((from, new("lanes", exitRank, chosenExit.lanes, null)));
        if (mergeAtEntry is not null) LaneNotes.Add((from, LaneNote.End(mergeAtEntry)));
        else if (LaneEndIn(view, node, kIn, start, chosen.curves, chosenExit.k, exitOf, paths, sink, from, entryPoint, entryOffsets, e => Rank(chosenExit.offsets[e], chosenExit.offsets.Values)) is {} end)
        {
            LaneNotes.Add((end.index, LaneNote.End(end.merge)));
            MapLog.Error.WriteLine($"prefab {prefab.Model} {prefab.Uid:x}: lane at rank {entryRank} ends {end.why}, merges {end.merge}");
        }
        if (node is not null && join > .1)
        {
            float length = Lane.Blend(sink, from, frontier - sink[from]);
            ++Blends;MaxBlend = Math.Max(MaxBlend, join);
            MapLog.Error.WriteLine($"prefab {prefab.Model} {prefab.Uid:x}: entry step {join:F2} m blended over {length:F0} m");
        }
        else MaxJoin = Math.Max(MaxJoin, join);
        // Speed notes on the final (blended) points: each path curve's rule where it starts, the signs on the
        // path's curves (before a start inside the prefab: the history's), traffic areas.
        var speedNotes = Speed(sink, from, list => SpeedNotes.Curves(world, view, chosen.curves, curveFirst, sink, node is not null || fromT == 0, true, false, list));
        // The junction and conflict events of this prefab on the final (blended) points.
        JunctionEvent? junction = null;
        try {junction = JunctionEvents.Build(world, view, kIn, start, fromT, chosen.curves, sink, from, curveFirst);Junctions.Add((from, junction));}
        catch (Exception ex) {MapLog.Error.WriteLine($"prefab {prefab.Model} {prefab.Uid:x}: junction events failed: {ex.Message}");}
        (bool, bool) approach = default;
        try {approach = SpeedNotes.Approach(world, view, kIn, start);}
        catch (Exception ex) when (ex is InvalidOperationException or KeyNotFoundException or NullReferenceException or ArgumentException) {MapLog.Error.WriteLine($"prefab {prefab.Model} {prefab.Uid:x}: approach signs: {ex.Message}");}
        Controls(sink, from, speedNotes, junction, approach);
        // s_locator: where each new event's semaphore locator (the barrier or light itself)
        // projects onto this prefab's part of the path (before its first point: onto the first
        // segment's extension), as an arc length offset from the event. Of several locators the
        // one nearest the path wins; a traffic light counts only where its -Z axis is within 60
        // deg of the path direction (the other approach's light of a shared phase does not).
        for (int e = 0; e < events.Count; ++e)
        {
            var (index, type, key) = events[e];
            if (index < from || key?.Locators is not {Length: > 0} locators || key.LocatorOffset is not null) continue;
            var arc = new double[sink.Count - from];
            for (int i = 1; i < arc.Length; ++i) arc[i] = arc[i - 1] + Vector2.Distance(Lane.Flat(sink[from + i - 1]), Lane.Flat(sink[from + i]));
            (double along, double lateral) near = (0, double.PositiveInfinity);
            for (int pass = 0; pass < 2 && double.IsInfinity(near.lateral); ++pass)
            foreach (var (locator, axis) in locators)
            {
                var p = Lane.Flat(locator);
                for (int i = 0; i + 1 < arc.Length; ++i)
                {
                    var a = Lane.Flat(sink[from + i]);var ab = Lane.Flat(sink[from + i + 1]) - a;
                    float length2 = ab.LengthSquared();
                    if (length2 <= 0) continue;
                    if (pass == 0 && type == "traffic_light" && Vector2.Dot(Vector2.Normalize(ab), axis.LengthSquared() > 1e-6f ? Vector2.Normalize(axis) : Vector2.Zero) < .5f) continue;
                    float t = Math.Clamp(Vector2.Dot(p - a, ab) / length2, i == 0 ? float.NegativeInfinity : 0, 1);
                    double lateral = Vector2.Distance(p, a + t * ab);
                    if (lateral < near.lateral) near = (arc[i] + t * (arc[i + 1] - arc[i]), lateral);
                }
            }
            if (double.IsInfinity(near.lateral)) continue;
            events[e] = (index, type, key with {LocatorOffset = near.along - arc[index - from], LocatorLateral = near.lateral});
            MapLog.Error.WriteLine($"prefab {prefab.Model} {prefab.Uid:x}: {type} semaphore {key.SemaphoreId} locator {near.along - arc[index - from]:F2} m after the event, {near.lateral:F2} m beside the path");
        }
        // A toll plaza (toll barrier event): the booths the approach's lanes reach towards the chosen exit.
        for (int e = 0; e < events.Count; ++e)
        {
            var (index, type, key) = events[e];
            if (index < from || key is null || key.Booths is not null || key.Type is not (nameof(SemaphoreType.BarrierAutomatic) or nameof(SemaphoreType.BarrierManualTimed))) continue;
            var booths = Booths(view, kIn, start, entryPoint, entryHeading, entryOffsets, chosenExit.k, chosen.curves, exitOf, sink, from, index);
            events[e] = (index, type, key with {Booths = (entryRank, booths)});
            MapLog.Error.WriteLine($"prefab {prefab.Model} {prefab.Uid:x}: toll plaza, lane {entryRank}, booths {string.Join(' ', booths.Select(b => $"{b.Semaphore}:{b.Type}:{(b.Trucks ? "trucks" : "small")}:[{string.Join(',', b.Lanes)}]:{b.Lateral:F1}{(b.Taken ? ":taken" : "")}{(b.Usable ? ":usable" : "")}"))}");
        }
        MapLog.Error.WriteLine($"prefab {prefab.Model} {prefab.Uid:x} at ({entryPoint.X:F1}, {entryPoint.Y:F1}): exits [{Describe()}] {rule} {chosenExit.k}, lane rank {entryRank}->{exitRank}, curves [{string.Join(',', chosen.curves)}], join {join:F3} m {joinTurn:F2} deg{PathWords}");
        // Every path closed (or the route's): the lane ends at the wall.
        if (Closed(chosen.curves, chosenExit.k) is not null)
            StopAtWall(sink, from, PlayerLimiters.After(world, prefab, view, chosenExit.k, sink[^1], view.Direction(chosen.curves[^1], 1)), $"prefab {prefab.Model} {prefab.Uid:x} curves [{string.Join(',', chosen.curves)}]");
        MaxJoinTurn = Math.Max(MaxJoinTurn, joinTurn);++PrefabCount;aheadLoaded = 0;
        nodeUid = prefab.Nodes[view.MapIndex(chosenExit.k)].Uid;fromUid = prefab.Uid;
        if (stop is not null && pendingEnd is null)
        {
            int cut = from + stop.Segment;
            sink.RemoveRange(cut, sink.Count - cut);
            sink.Add(stop.Point);
            EndSite = site! with {Kind = stop.Kind, Stop = stop};
            pendingEnd = "route_end";
        }
        else EndOfRoute(sink, from, prefab.Uid, nodeUid, $"prefab {prefab.Model} {prefab.Uid:x}");
        if (site is not null && ServiceStop.Supports(site.Kind)) world.Clearance.Add(prefab.Uid, sink, from, LaneNotes);
        frontier = sink[^1];heading = view.Direction(chosen.curves[^1], 1);rank = exitRank;started = true;
        if (Record) Trace.Add(('p', prefab.Uid, node?.Uid ?? 0, nodeUid, node is null ? chosen.curves[0] : -1, frontier));
        Piece = ('p', prefab.Uid, nodeUid, routeWants is ulong want ? want == nodeUid : null);
        return true;
    }
    // Whether the followed lane ends in this prefab, and where (sink index) and towards which side
    // it merges. Two lanes going on as one, the one that ends is:
    // - at the entry: a lane of the item before whose entry curve (the walker's rule: the nearest
    //   entry curve, one that reaches an exit first, within 4.6 m) is also another arriving lane's,
    //   and lies farther from it (at equal distance the right one); or whose own entry curve (within
    //   1 m) reaches no exit. The lane ends where its geometry ends, at the prefab's entry.
    // - inside: the chosen path ends within 1 m of another lane's path to the same exit (that lane's
    //   own choice: the exit rank nearest its entry rank, then the shortest) after they started
    //   more than 1 m apart: a lane of the same entry node, or of another node when both paths turn
    //   at most 30 deg (an on-ramp beside the carriageway, not a junction turn). Of the two ends:
    //   the one with the lower PriorityModifier where a merge record of the descriptor pairs their
    //   curves; else the one whose own curves carry a turn blinker; else the one that turns more on
    //   its way there (sum of heading changes; an S into the other lane), within 3 deg the right
    //   one. It ends where it comes within 0.5 m of the other path for good.
    (int index, string merge, string why)? LaneEndIn(PrefabView view, INode? node, int kIn, int start, List<int> curves, int exit, Dictionary<int, int> exitOf,
        List<(int start, List<int> curves, int exit, float length)> paths, List<Vector3> sink, int from, Vector2 entryPoint, double[] entryOffsets, Func<int, int> exitRankOf)
    {
        static int RankAmong(double value, IEnumerable<double> all) {int count = 0;double last = double.NegativeInfinity;foreach (var v in all.Where(v => v > value + 1).Order()) {if (v > last + 1) ++count;last = v;}return count;}
        int EntryRank(int c) => RankAmong(Left(Lane.Flat(view.Point(c, 0)), entryPoint, heading), entryOffsets);
        if (node is not null)
        {
            var inputs = view.D.Nodes[kIn].InputLines.Where(view.Valid).Distinct().ToArray();
            var reachable = paths.Select(p => p.start).ToHashSet();
            var startPoint = Lane.Flat(view.Point(start, 0));
            double own = Vector2.Distance(startPoint, entryPoint);
            int nearest = inputs.MinBy(c => Vector2.Distance(Lane.Flat(view.Point(c, 0)), entryPoint));
            if (Vector2.Distance(Lane.Flat(view.Point(nearest, 0)), entryPoint) <= 1 && !reachable.Contains(nearest)) return (from, Side(startPoint), "at the entry (its curve reaches no exit)");
            foreach (var (q, _) in Arriving(node))
            {
                if (Vector2.Distance(q, entryPoint) < .5f) continue;   // this lane
                var ranked = inputs.OrderBy(c => Vector2.Distance(Lane.Flat(view.Point(c, 0)), q)).ToList();
                int its = ranked.Where(reachable.Contains).DefaultIfEmpty(ranked[0]).First();
                double d = Vector2.Distance(Lane.Flat(view.Point(its, 0)), q);
                if (its == start && d <= Lane.MergeLimit && Ends(own, d, q)) return (from, Side(startPoint), $"at the entry ({own:F2} m against {d:F2} m from curve {start})");
            }
        }
        List<Vector2> Sample(IEnumerable<int> cs) => cs.SelectMany((c, i) =>
        {
            int steps = Math.Max(1, (int)Math.Ceiling(view.D.NavCurves[c].Length));
            return Enumerable.Range(i == 0 ? 0 : 1, steps + (i == 0 ? 1 : 0)).Select(j => Lane.Flat(view.Point(c, (float)j / steps)));
        }).ToList();
        static double Near(Vector2 p, List<Vector2> line)
        {
            double best = double.PositiveInfinity;
            for (int i = 0; i + 1 < line.Count; ++i)
            {
                var ab = line[i + 1] - line[i];float l2 = ab.LengthSquared();
                float t = l2 > 0 ? Math.Clamp(Vector2.Dot(p - line[i], ab) / l2, 0, 1) : 0;
                best = Math.Min(best, Vector2.Distance(p, line[i] + t * ab));
            }
            return best;
        }
        static double Turning(List<Vector2> line, int upTo)
        {
            double sum = 0;
            for (int i = 1; i + 1 <= upTo && i + 1 < line.Count; ++i) sum += Lane.Turn(line[i] - line[i - 1], line[i + 1] - line[i]);
            return sum;
        }
        var own2 = sink.Skip(from).Select(Lane.Flat).ToList();
        if (own2.Count < 3) return null;
        var p0 = own2[0];var dir0 = Vector2.Normalize(own2[1] - own2[0]);
        var exitDir = view.Direction(curves[^1], 1);
        var others = new List<List<int>>();
        foreach (var g in paths.Where(p => p.exit == exit && p.start != start).GroupBy(p => p.start))
        {
            if (Vector2.Distance(Lane.Flat(view.Point(g.Key, 0)), Lane.Flat(view.Point(start, 0))) < 1) continue;   // the same lane
            int r = node is null ? 0 : EntryRank(g.Key);
            others.Add(g.OrderBy(p => Math.Abs(exitRankOf(p.curves[^1]) - r)).ThenBy(p => p.length).First().curves);
        }
        if (Lane.Turn(dir0, exitDir) <= 30)
            for (int k = 0; k < view.N; ++k)
            {
                if (k == kIn || k == exit) continue;
                var ins = view.D.Nodes[k].InputLines.Where(view.Valid).Distinct();
                foreach (var g in LaneGraph.Paths(view, ins, k, exitOf).Where(p => p.exit == exit).GroupBy(p => p.start))
                {
                    var q = g.MinBy(p => p.length).curves;
                    if (Lane.Turn(view.Direction(q[0], 0), exitDir) <= 30) others.Add(q);
                }
            }
        (int index, string merge, string why)? found = null;
        foreach (var q in others)
        {
            var line = Sample(q);
            if (Vector2.Distance(line[^1], own2[^1]) > 1 || Vector2.Distance(line[0], p0) < 1) continue;
            int i = own2.Count - 1;
            while (i > 0 && Near(own2[i - 1], line) < .5) --i;
            if (i == 0) continue;
            int qi = Enumerable.Range(0, line.Count).MinBy(j => Vector2.DistanceSquared(line[j], own2[i]));
            bool otherLeft = Left(line[0], p0, dir0) > 0;
            // Which of the two ends: the map's merge record of the two lanes' curves (the lower
            // PriorityModifier gives way), else the one whose own curves carry a blinker, else geometry.
            var ownCurves = curves.Where(c => !q.Contains(c)).ToList();var theirCurves = q.Where(c => !curves.Contains(c)).ToList();
            string why;bool ends;
            if (MergeRecord(view.D, ownCurves, theirCurves) is (int a, int b) && view.D.NavCurves[a].PriorityModifier != view.D.NavCurves[b].PriorityModifier)
            {
                ends = (byte)view.D.NavCurves[a].PriorityModifier < (byte)view.D.NavCurves[b].PriorityModifier;
                why = $"merge record: curve {a} priority {(byte)view.D.NavCurves[a].PriorityModifier} against curve {b} priority {(byte)view.D.NavCurves[b].PriorityModifier}";
            }
            else if (Blinks(ownCurves) != Blinks(theirCurves)) {ends = Blinks(ownCurves);why = $"blinker on {(ends ? "this" : "the other")} lane's curves";}
            else
            {
                double mine = Turning(own2, i), theirs = Turning(line, qi);
                ends = mine > theirs + 3 || Math.Abs(mine - theirs) <= 3 && otherLeft;
                why = $"{mine:F1} deg of turning against {theirs:F1}";
            }
            if (!ends) continue;
            if (found is null || from + i < found.Value.index)
                found = (from + i, otherLeft ? "left" : "right", $"inside, joining curves [{string.Join(',', q)}] ({why})");
        }
        return found;
        bool Blinks(List<int> cs) => cs.Any(c => view.D.NavCurves[c].Blinker is TruckLib.Models.Ppd.BlinkerType.LeftBlinker or TruckLib.Models.Ppd.BlinkerType.RightBlinker);
    }
    // A merge record (intersection group of kind 2: flags bits 16-18 = 2, group size in bits 4-7, the
    // other records of the group follow with flags 0; README "교차로 우선권 자료") pairing a curve of
    // each list: (curve of a, curve of b), or null.
    static (int, int)? MergeRecord(PrefabDescriptor d, List<int> a, List<int> b)
    {
        for (int i = 0; i < d.Intersections.Count; )
        {
            uint bits = d.Intersections[i].Flags.Bits;int n = (int)((bits >> 4) & 15);
            if (n == 0) {++i;continue;}
            var group = d.Intersections.Skip(i).Take(n).Select(x => (int)x.CurveId).ToList();
            i += n;
            if (bits >> 16 != 2) continue;
            int x = group.FirstOrDefault(a.Contains, -1), y = group.FirstOrDefault(b.Contains, -1);
            if (x >= 0 && y >= 0) return (x, y);
        }
        return null;
    }
    // A toll plaza's booths towards the chosen exit: every path from the approach node's entry curves
    // (small-vehicle-only ones too) to that exit, by the first curve carrying a semaphore (not
    // model-only or virtual) on it. Booth curves starting within 1 m are one booth. Per booth: its
    // SemaphoreId and resolved type (UseProfile when the profile has no slot for it), whether a
    // path without small-vehicle-only curves and without a traffic rule that bars trucks (toll_small,
    // no_trucks, escort_only, buses_only, rail_tram: /def/world/traffic_rules.sii) reaches it (trucks),
    // the traffic rule tokens on the paths to it, the entry lanes reaching it
    // (rank from the left, as lanes_ok), where its curve start projects onto the path (arc length
    // from the event's point, left offset +), and whether the path takes it. Ordered left to right.
    BoothInfo[] Booths(PrefabView view, int kIn, int start, Vector2 entryPoint, Vector2 entryHeading, double[] entryOffsets, int exit, List<int> curves, Dictionary<int, int> exitOf,
        List<Vector3> sink, int from, int eventIndex)
    {
        var d = view.D;
        // The path started inside the prefab: the node whose curves lead to the start curve.
        if (kIn < 0) kIn = Enumerable.Range(0, view.N).FirstOrDefault(k => LaneGraph.Paths(view, d.Nodes[k].InputLines.Where(view.Valid).Distinct(), k, exitOf).Any(p => p.curves.Contains(start)), -1);
        if (kIn < 0) return [];
        var booths = PlazaBooths(world, view, kIn, exit, c => RankAmong(Left(Lane.Flat(view.Point(c, 0)), entryPoint, entryHeading), entryOffsets));
        var arc = new double[sink.Count - from];
        for (int i = 1; i < arc.Length; ++i) arc[i] = arc[i - 1] + Vector2.Distance(Lane.Flat(sink[from + i - 1]), Lane.Flat(sink[from + i]));
        return booths.Select(x => (at: x.At, semaphore: x.Semaphore, trucks: x.Trucks, lanes: x.Lanes, taken: curves.Any(x.Curves.Contains), rules: x.Rules, usable: Usable(world, x))).Select(b =>
        {
            (double along, double lateral, double distance) near = (0, 0, double.PositiveInfinity);
            for (int i = 0; i + 1 < arc.Length; ++i)
            {
                var a = Lane.Flat(sink[from + i]);var ab = Lane.Flat(sink[from + i + 1]) - a;
                float l2 = ab.LengthSquared();
                if (l2 <= 0) continue;
                float t = Math.Clamp(Vector2.Dot(b.at - a, ab) / l2, 0, 1);
                double distance = Vector2.Distance(b.at, a + t * ab);
                if (distance < near.distance) near = (arc[i] + t * (arc[i + 1] - arc[i]), Left(b.at, a + t * ab, Vector2.Normalize(ab)), distance);
            }
            return new BoothInfo(b.semaphore.SemaphoreId, world.Resolve(b.semaphore).ToString(), b.trucks, b.lanes.Order().ToArray(), near.along - arc[eventIndex - from], near.lateral, b.taken, b.rules.Order().ToArray(), b.usable);
        }).OrderByDescending(b => b.Lateral).ToArray();
    }
    static int RankAmong(double value, IEnumerable<double> all) {int count = 0;double last = double.NegativeInfinity;foreach (var v in all.Where(v => v > value + 1).Order()) {if (v > last + 1) ++count;last = v;}return count;}
    // A booth of a toll plaza: its semaphore (World.CurveSemaphore), the booth curves (starting within 1 m
    // of At), whether trucks reach it (see Booths), the entry lanes reaching it and the rules on the way.
    public sealed record PlazaBooth(TruckLib.Models.Ppd.Semaphore Semaphore, int Curve, HashSet<int> Curves, Vector2 At, bool Trucks, HashSet<int> Lanes, HashSet<string> Rules);
    // The booths entry node kIn's curves (small-vehicle-only ones too) reach on their paths to exit
    // (any other node for -1): on each path the first curve with a semaphore that is not model-only or
    // virtual. laneOf ranks an entry curve from the left; null: by its start among the node's truck entry curves.
    public static List<PlazaBooth> PlazaBooths(World world, PrefabView view, int kIn, int exit, Func<int, int>? laneOf = null)
    {
        var d = view.D;
        bool Any(int c) => c >= 0 && c < d.NavCurves.Count;
        var exits = new Dictionary<int, int>();
        for (int k = 0; k < view.N; ++k) foreach (var c in d.Nodes[k].OutputLines.Where(Any)) exits.TryAdd(c, k);
        var found = new List<List<int>>();
        void Walk(List<int> path)
        {
            if (found.Count > 4096 || path.Count > 48) return;
            if (exits.TryGetValue(path[^1], out var k)) {if (exit >= 0 ? k == exit : k != kIn) found.Add(path);return;}
            foreach (var next in d.NavCurves[path[^1]].NextLines.Where(Any).Distinct()) if (!path.Contains(next)) Walk([..path, next]);
        }
        var entries = d.Nodes[kIn].InputLines.Where(Any).Distinct().ToArray();
        foreach (var c in entries) Walk([c]);
        if (laneOf is null)
        {
            var truck = entries.Where(view.Valid).DefaultIfEmpty(entries.FirstOrDefault(-1)).Where(c => c >= 0).ToArray();
            if (truck.Length == 0) return [];
            var o = Lane.Flat(view.Point(truck[0], 0));var h = view.Direction(truck[0], 0);
            double Side(int c) => Vector2.Dot(Lane.Flat(view.Point(c, 0)) - o, new Vector2(-h.Y, h.X));
            var offsets = truck.Select(Side).ToArray();
            laneOf = c => RankAmong(Side(c), offsets);
        }
        var booths = new List<PlazaBooth>();
        foreach (var path in found)
        {
            int at = path.FindIndex(c => world.CurveSemaphore(d, d.NavCurves[c].SemaphoreId) is {} s && world.Resolve(s) is not (SemaphoreType.ModelOnly or SemaphoreType.TrafficLightVirtual));
            if (at < 0) continue;
            int curve = path[at];
            var semaphore = world.CurveSemaphore(d, d.NavCurves[curve].SemaphoreId)!;
            var point = Lane.Flat(view.Point(curve, 0));
            bool trucks = path.All(c => d.NavCurves[c].AllowedVehicles != AllowedVehicles.SmallVehicles && !TruckBarred(d.NavCurves[c].TrafficRule.ToString()));
            var rules = path.Select(c => d.NavCurves[c].TrafficRule.ToString()).Where(r => r.Length > 0).ToHashSet();
            int lane = laneOf(path[0]);
            int same = booths.FindIndex(b => Vector2.Distance(b.At, point) < 1);
            if (same < 0) booths.Add(new(semaphore, curve, [curve], point, trucks, [lane], rules));
            else
            {
                var b = booths[same];b.Lanes.Add(lane);b.Rules.UnionWith(rules);b.Curves.Add(curve);
                if (trucks && !b.Trucks) booths[same] = b with {Trucks = true};
            }
        }
        return booths;
    }
    // A booth the player's truck can use: trucks reach it and its barrier is a manual or automatic toll barrier.
    public static bool Usable(World world, PlazaBooth b) => b.Trucks && world.Resolve(b.Semaphore) is SemaphoreType.BarrierManualTimed or SemaphoreType.BarrierAutomatic;
    // Whether the prefab has a toll barrier on a curve (before listing its booths).
    static bool TollPlaza(World world, PrefabDescriptor d) =>
        d.NavCurves.Any(c => world.CurveSemaphore(d, c.SemaphoreId) is {} s && world.Resolve(s) is SemaphoreType.BarrierManualTimed or SemaphoreType.BarrierAutomatic);
    // Curve traffic rules that keep trucks off a curve (their /def/world/traffic_rules.sii access lists).
    public static bool TruckBarred(string rule) => rule is "toll_small" or "no_trucks" or "escort_only" or "buses_only" or "rail_tram";
    bool? PassThrough(Prefab prefab, INode node, List<Vector3> sink)
    {
        // Travel direction and its right side in SCS (forward -Z, right +X).
        var f0 = new Vector3(heading.X, 0, -heading.Y);
        float lateral = Vector3.Dot(frontier - node.Position, new Vector3(-f0.Z, 0, f0.X));
        // Exit direction pointing away from the entry; with several nodes, the straightest.
        Vector3 Out(INode x) {var f = Vector3.Transform(-Vector3.UnitZ, x.Rotation);f = Vector3.Normalize(new Vector3(f.X, 0, f.Z));return Vector3.Dot(f, x.Position - node.Position) < 0 ? -f : f;}
        // Only a node with an item beyond the prefab: a garage, agency or yard prefab without curves
        // whose other nodes lead nowhere is the end of the road, not a piece to cross (the lane went 18-35 m
        // through the building and ended there, road_end; first drive 661bc910f5040001, third dlc_balt_225).
        var exit = prefab.Nodes.Where(x => x.Uid != node.Uid && Other(x, prefab.Uid) is not null).MinBy(x => Lane.Turn(heading, Lane.Flat(Out(x))));
        if (exit is null) return End(prefab.Nodes.Any(x => x.Uid != node.Uid && Other(x, prefab.Uid) is null) ? "road_end" : "prefab_unsupported");
        var f1 = Out(exit);
        var end = exit.Position + new Vector3(-f1.Z, 0, f1.X) * lateral;
        float length = Vector3.Distance(frontier, end);
        double turn = Lane.Turn(heading, Lane.Flat(f1));
        // The exit node must also lie ahead: a yard's two gates side by side on the street face the same
        // way, so their node directions alone can look straight (SdMap does the same, format 8).
        double ahead = Lane.Turn(heading, Vector2.Normalize(Lane.Flat(exit.Position - node.Position)));
        if (length < .01f || length > 200 || turn > 60 || ahead > 60) return End("prefab_unsupported");
        if (!Visit(prefab.Uid, prefab.Nodes.FindIndex(x => x.Uid == node.Uid))) return End("loop");
        int steps = Math.Max(1, (int)Math.Ceiling(length / 1.5));
        int first = sink.Count;
        for (int j = 1; j <= steps; ++j) sink.Add(HermiteSpline.Interpolate(frontier, end, f0 * length, f1 * length, (float)j / steps));
        StopAtWall(sink, first, null, $"prefab {prefab.Model} {prefab.Uid:x} (no curves)");
        Controls(sink, Math.Max(0, first - 1), Speed(sink, first, _ => {}), null);
        MapLog.Error.WriteLine($"prefab {prefab.Model} {prefab.Uid:x}: crossed without curves, {length:F1} m at lateral {lateral:F2} m, turn {turn:F1} deg");
        ++PrefabCount;
        nodeUid = exit.Uid;fromUid = prefab.Uid;
        EndOfRoute(sink, first, prefab.Uid, exit.Uid, $"prefab {prefab.Model} {prefab.Uid:x}");
        frontier = sink.Count > first ? sink[^1] : end;heading = Vector2.Normalize(Lane.Flat(f1));started = true;
        if (Record) Trace.Add(('x', prefab.Uid, node.Uid, exit.Uid, -1, frontier));
        Piece = ('x', prefab.Uid, exit.Uid, null);
        return true;
    }
}

// The lane beside the followed one (side -1 left, +1 right of travel): started one lane
// width across from the followed lane's centre at the truck, rolled with it, and started
// again after the followed lane resets, when it no longer runs beside the truck (a lane
// drop or a new lane) or when it ended. With no lane on that side it looks again every 2 s
// or every 10 m of the truck along the followed lane, whichever comes first. clockS: the pose's
// time (the snapshot's t_s: the simulator's or the recording's clock; the wall clock without one).
sealed class Neighbour(int side, string file, Action<string, object?>? publish = null)
{
    public RollingLane? Lane;
    int revision;
    double retryAfterS = double.NegativeInfinity;
    double triedAtS = double.NaN;
    bool unwritten;
    string? failure;
    public Neighbour Fork(World view, Action<string, object?> send) => new(side, file, send)
    {
        Lane = Lane?.Fork(view), revision = revision, retryAfterS = retryAfterS,
        triedAtS = triedAtS, unwritten = unwritten, failure = failure
    };

    public void Update(World world, RollingLane main, double truckS, float height, double x, double y, bool mainUpdated, bool reset, double distance, double keepBehind, double clockS, ref int pathId, RollingLane? former = null)
    {
        Decide(world, main, truckS, height, mainUpdated, reset, distance, keepBehind, clockS, ref pathId, former);
        Flush();
    }
    public void Clear()
    {
        if (Lane is not null || (publish is null && File.Exists(file))) {Lane = null;unwritten = true;}
        Flush();
    }
    // The lane went on as the main lane: this side has none until the next start.
    public void Release(RollingLane lane)
    {
        if (ReferenceEquals(Lane, lane)) {Lane = null;unwritten = true;}
    }
    // A replace or delete the reader's open handle refused is made again next cycle, with the same revision.
    void Flush()
    {
        if (!unwritten) return;
        try
        {
            if (Lane is not null) Lane.Write(file, revision, publish: publish);
            else if (publish is not null) publish(file, null);
            else if (File.Exists(file)) File.Delete(file);
            unwritten = false;failure = null;
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
        {
            if (ex.Message != failure) MapLog.Error.WriteLine($"side lane file: {ex.Message}");
            failure = ex.Message;
        }
    }
    void Decide(World world, RollingLane main, double truckS, float height, bool mainUpdated, bool reset, double distance, double keepBehind, double clockS, ref int pathId, RollingLane? former)
    {
        var (cx, cy) = main.At(truckS);
        var (hx, hy) = main.Direction(truckS);
        // ROS world: left of the heading is (-hy, hx).
        double sx = cx + side * hy * main.Width, sy = cy - side * hx * main.Width;
        bool beside = false;
        if (Lane is not null && !reset)
        {
            var p = Lane.Project(sx, sy, (hx, hy));
            beside = p.distance <= Lane.Width / 2 && Lane.EndS - p.s > 50;
            if (beside && mainUpdated && Lane.Extendable) {Lane.Fill(p.s + distance);Lane.Trim(p.s - keepBehind);++revision;unwritten = true;}
        }
        if (beside) return;
        // The distance too: at 25 m/s 2 s is 50 m of a short added lane (an exit lane of 80-100 m).
        if (Lane is null && !reset && clockS < retryAfterS && !(Math.Abs(truckS - triedAtS) >= 10)) return;
        retryAfterS = clockS + 2;triedAtS = truckS;
        RollingLane? next = null;
        try
        {
            var candidate = RollingLane.Start(world, new Vector3((float)sx, height, -(float)sy), new Vector3((float)hx, 0, -(float)hy), pathId + 1, main.SpeedStateAt(truckS));
            candidate.Fill(distance);
            // Not the followed lane again (no lane on this side) and beside it here.
            var p = candidate.Project(sx, sy, (hx, hy));
            // Points first: a side lane cut at a wall right at its start has one point, and At needs two (the cycle
            // failed with "Index was out of range", a follow replay r040).
            if (candidate.Points.Count >= 2 && main.Project(candidate.At(p.s).x, candidate.At(p.s).y).distance > main.Width / 2 && p.distance <= candidate.Width / 2)
            {
                // Rebuilding from the tractor loses the part of the old lane under the trailer.
                // Reuse only a confirmed neighbour with the same forward geometry and route events.
                if (former is not null && RollingLane.SideTaken([former], candidate, sx, sy) is {} same)
                    next = same;
                else {next = candidate;++pathId;}
            }
        }
        catch (InvalidOperationException) {}
        if (next is not null) ++revision;
        if (next is not null || Lane is not null || File.Exists(file)) unwritten = true;
        Lane = next;
    }
}

// The map around the truck for Foxglove (<out>.scene.json, follow mode): within the radius
// (ground plane) the lane boundaries of every road piece in both directions from the lane
// model, the navigation curves of prefabs (junctions) and their traffic lights. Geometry is
// cached per map item; the file is replaced when the truck moved more than a tenth of the
// radius or the items in range changed (a map reopen, a look or prefab read for the first time).
// A junction line also names its prefab (uid, hex as the lane file's junction events) and its
// navigation curve (the descriptor's index, as C1's j:<uid>:<curve> lanes), after the other fields.
sealed class Scene(string file, double radius, Action<string, object?>? publish = null)
{
    public const float Step = 2;   // m between samples along a line
    const float MergeGap = .75f;   // m: edges of adjacent lanes closer than this are one boundary
    sealed record Line(string Kind, Vector3[] Points, float[] S, ulong? Prefab = null, int? Curve = null);
    // Position on the ground (SCS), the highest light above it and the heading of the
    // traffic it controls (the light faces the other way).
    sealed record Signal(Vector3 Position, float Height, double? Heading, string Type);
    // Lines and signals of one map item; Centre/Reach (ROS plane) bound all of them.
    sealed record Shape(Vector2 Centre, float Reach, List<Line> Lines, List<Signal> Signals);
    readonly Dictionary<ulong, Shape> shapes = new();
    // Loose bounds of every road and prefab of the open map, rebuilt when the map reopens.
    List<(ulong Uid, Vector2 Centre, float Reach)> index = new();
    Map? indexed;
    Vector2 last = new(float.NaN);
    long signature;
    int revision;
    public string? LastError;
    public void CopyFrom(Scene src)
    {
        // 만들어진 도로 형상과 색인은 읽기 전용이다. 캐시 항목의 추가·제거는 분리한다.
        foreach (var entry in src.shapes) shapes.Add(entry.Key, entry.Value);
        index = src.index;indexed = src.indexed;
        (last, signature, revision, LastError) = (src.last, src.signature, src.revision, src.LastError);
    }

    public (bool written, double ms, int items) Update(World world, Vector3 position)
    {
        long started = Stopwatch.GetTimestamp();
        world.Require([position], (float)radius + 100);
        double indexMs = 0, shapeMs = 0;int built = 0;
        if (!ReferenceEquals(world.Map, indexed)) {Index(world.Map);indexMs = Stopwatch.GetElapsedTime(started).TotalMilliseconds;}
        var here = Lane.Flat(position);
        var near = new List<(ulong uid, Shape shape)>();
        foreach (var (uid, centre, reach) in index)
        {
            if (Vector2.Distance(centre, here) > radius + reach) continue;
            if (!shapes.TryGetValue(uid, out var shape))
            {
                long t0 = Stopwatch.GetTimestamp();++built;
                try {shape = world.Map.MapItems[uid] switch {Road r => RoadShape(world, r), Prefab p => PrefabShape(world, p), _ => null};}
                catch (Exception ex) when (ex is InvalidOperationException or KeyNotFoundException or NullReferenceException or IOException) {shape = null;}
                shapes[uid] = shape ??= new(centre, 0, [], []);
                shapeMs += Stopwatch.GetElapsedTime(t0).TotalMilliseconds;
            }
            if ((shape.Lines.Count > 0 || shape.Signals.Count > 0) && Vector2.Distance(shape.Centre, here) <= radius + shape.Reach) near.Add((uid, shape));
        }
        long sig = near.Count;
        foreach (var (uid, _) in near.OrderBy(n => n.uid)) sig = unchecked(sig * 1000003 + (long)uid);
        if (!float.IsNaN(last.X) && Vector2.Distance(last, here) <= radius / 10 && sig == signature) return (false, Stopwatch.GetElapsedTime(started).TotalMilliseconds, near.Count);
        double r2 = radius * radius;
        bool In(Vector3 p) {double dx = p.X - here.X, dy = -p.Z - here.Y;return dx * dx + dy * dy <= r2;}
        static double R(double v) => Math.Round(v, 2);
        static double[] Xyz(Vector3 p) => [R(p.X), R(-p.Z), R(p.Y)];
        var lines = new List<object>();
        foreach (var (_, shape) in near)
        foreach (var line in shape.Lines)
            for (int i = 0; i < line.Points.Length; )
            {
                // Runs of consecutive samples inside the radius.
                if (!In(line.Points[i])) {++i;continue;}
                int j = i;
                while (j + 1 < line.Points.Length && In(line.Points[j + 1])) ++j;
                if (j > i) lines.Add(line.Prefab is ulong prefab
                    ? (object)new {kind = line.Kind, s0 = R(line.S[i]), points = line.Points[i..(j + 1)].Select(Xyz), prefab = prefab.ToString("x"), curve = line.Curve}
                    : new {kind = line.Kind, s0 = R(line.S[i]), points = line.Points[i..(j + 1)].Select(Xyz)});
                i = j + 1;
            }
        var signals = near.SelectMany(n => n.shape.Signals).Where(s => In(s.Position))
            .Select(s => new {type = s.Type, position = Xyz(s.Position), height_m = R(s.Height), heading = s.Heading is double h ? R(h) : (double?)null});
        var data = new {frame_id = "world", revision = ++revision, center = Xyz(position), radius_m = radius, lines, signals};
        if (publish is not null) publish(file, data);
        else RollingLane.Replace(file, JsonSerializer.Serialize(data));
        last = here;signature = sig;
        double ms = Stopwatch.GetElapsedTime(started).TotalMilliseconds;
        if (ms > 30) MapLog.Error.WriteLine($"scene: {ms:F0} ms (index {indexMs:F0} ms of {index.Count} items, {built} new items {shapeMs:F0} ms)");
        return (true, ms, near.Count);
    }
    void Index(Map map)
    {
        index = new();
        foreach (var item in map.MapItems.Values)
            try
            {
                if (item is Road road)
                {
                    var a = Lane.Flat(road.Node.Position);var b = Lane.Flat(road.ForwardNode.Position);
                    // The curve stays within half its length of the chord's middle; lanes reach 30 m aside.
                    index.Add((road.Uid, (a + b) / 2, road.Length / 2 + 30));
                }
                else if (item is Prefab prefab && prefab.Nodes.Count > 0)
                {
                    var centre = prefab.Nodes.Aggregate(Vector2.Zero, (s, n) => s + Lane.Flat(n.Position)) / prefab.Nodes.Count;
                    index.Add((prefab.Uid, centre, prefab.Nodes.Max(n => Vector2.Distance(Lane.Flat(n.Position), centre)) + 100));
                }
            }
            catch (Exception ex) when (ex is NullReferenceException or InvalidOperationException) {} // node in a sector not loaded
        var live = index.Select(e => e.Uid).ToHashSet();
        foreach (var uid in shapes.Keys.Where(k => !live.Contains(k)).ToList()) shapes.Remove(uid);
        indexed = map;
    }
    static Shape Bound(List<Line> lines, List<Signal> signals)
    {
        var all = lines.SelectMany(l => l.Points).Concat(signals.Select(s => s.Position)).Select(Lane.Flat).ToList();
        if (all.Count == 0) return new(Vector2.Zero, 0, lines, signals);
        var centre = all.Aggregate(Vector2.Zero, (s, p) => s + p) / all.Count;
        return new(centre, all.Max(p => Vector2.Distance(p, centre)), lines, signals);
    }
    static float[] Lengths(Vector3[] points)
    {
        var s = new float[points.Length];
        for (int i = 1; i < points.Length; ++i) s[i] = s[i - 1] + Vector2.Distance(Lane.Flat(points[i - 1]), Lane.Flat(points[i]));
        return s;
    }
    // Lateral boundaries (road frame, right +) of the drivable lanes: edges at centre ± width/2;
    // facing edges of neighbouring lanes within MergeGap are one boundary, "lane" between lanes
    // of one direction, "centre" between the directions; the others are road edges ("edge":
    // the outer edges and both sides of a median).
    public static List<(float X, string Kind)> Boundaries(LaneGeometry g)
    {
        var lanes = Enumerable.Range(0, g.Centers.Length).Where(i => g.Drivable[i]).OrderBy(i => g.Centers[i]).ToList();
        var result = new List<(float, string)>();
        for (int k = 0; k < lanes.Count; ++k)
        {
            int i = lanes[k];
            float left = g.Centers[i] - g.Widths[i] / 2;
            if (k == 0) result.Add((left, "edge"));
            else
            {
                int j = lanes[k - 1];
                float right = g.Centers[j] + g.Widths[j] / 2;
                if (Math.Abs(left - right) <= MergeGap) result.Add(((left + right) / 2, g.Forward[i] == g.Forward[j] ? "lane" : "centre"));
                else {result.Add((right, "edge"));result.Add((left, "edge"));}
            }
            if (k == lanes.Count - 1) result.Add((g.Centers[i] + g.Widths[i] / 2, "edge"));
        }
        return result;
    }
    static Shape? RoadShape(World world, Road road)
    {
        LaneGeometry g;
        try {g = world.Geometry(road);} catch (InvalidOperationException) {return null;} // sidewalk, rail
        var bounds = Boundaries(g);
        int n = Math.Max(1, (int)Math.Ceiling(road.Length / Step));
        var points = bounds.Select(_ => new Vector3[n + 1]).ToArray();
        for (int i = 0; i <= n; ++i)
        {
            for (int b = 0; b < bounds.Count; ++b) points[b][i] = Lane.Point(road, (float)i / n, bounds[b].X);
        }
        return Bound(bounds.Select((b, k) => new Line(b.Kind, points[k], Lengths(points[k]))).ToList(), []);
    }
    static Shape? PrefabShape(World world, Prefab prefab)
    {
        var view = PrefabView.Of(world, prefab, curves: false);
        if (view is null) return null;
        var lines = new List<Line>();
        for (int c = 0; c < view.D.NavCurves.Count; ++c)
        {
            if (!view.Valid(c)) continue;
            int n = Math.Max(1, (int)Math.Ceiling(view.D.NavCurves[c].Length / Step));
            var points = Enumerable.Range(0, n + 1).Select(i => view.Point(c, (float)i / n)).ToArray();
            lines.Add(new("junction", points, Lengths(points), prefab.Uid, c));
        }
        // Traffic lights (the game reports no state). Each locator by its own type (World.Resolve):
        // an explicit traffic light type, or a UseProfile one whose profile slot for its
        // SemaphoreId is a traffic light type. Light heads without logic count too: a UseProfile
        // locator whose SemaphoreId has no slot, or an explicit ModelOnly one, when its profile
        // has a traffic light slot (the extra pole and gantry heads of a signalled junction; the
        // game holds no semaphore for them). Barriers (toll, yard, gas station, level crossing),
        // model_only slots, logic-only (virtual) signals and slot-less locators of profiles
        // without lights (toll booths) are not drawn. Locators within 1 m on the ground plane
        // are one light (pole base and its heads); the ground is the nearest navigation curve point.
        // Heading: the locator's -Z axis, the direction of the traffic it controls.
        var signals = new List<Signal>();
        var ground = lines.SelectMany(l => l.Points).ToList();
        if (ground.Count == 0) ground = prefab.Nodes.Select(n => n.Position).ToList();
        foreach (var s in view.D.Semaphores)
        {
            var type = world.Resolve(s);
            bool head = type is SemaphoreType.ModelOnly && s.Type is SemaphoreType.ModelOnly || type is SemaphoreType.UseProfile;
            if (!World.IsTrafficLight(type) && !(head && world.TrafficLightProfile(s.Profile.ToString()) == true)) continue;
            var p = view.ToWorld(s.Position);
            var f = view.Rotate(Vector3.Transform(-Vector3.UnitZ, s.Rotation));
            double? heading = Math.Abs(f.X) + Math.Abs(f.Z) > 1e-3 ? Math.Atan2(-f.Z, f.X) : null;
            float floor = ground.MinBy(g => Vector2.DistanceSquared(Lane.Flat(g), Lane.Flat(p))).Y;
            int same = signals.FindIndex(o => Vector2.Distance(Lane.Flat(o.Position), Lane.Flat(p)) < 1);
            var signal = new Signal(new(p.X, Math.Min(floor, p.Y), p.Z), Math.Max(0, p.Y - floor), heading, "traffic_light");
            if (same < 0) signals.Add(signal);
            else signals[same] = signals[same] with {Height = Math.Max(signals[same].Height, signal.Height), Heading = signals[same].Heading ?? heading};
        }
        return Bound(lines, signals);
    }
}

// The published lane polyline (ROS world, arc length s from the path start) and the
// walker that extends it. Points are only appended at the end and dropped at the start.
sealed class RollingLane
{
    const double MinSpacing = .5; // joins of map pieces repeat a point within a few cm
    public readonly List<(double X, double Y, double S)> Points = new();
    public readonly List<(string Type, double S, SemaphoreKey? Key)> Events = new();
    public readonly List<(RouteGuide.Note Note, double S)> RouteEvents = new();
    // Lane rank and count from s on (the first one at or before StartS is the top-level value),
    // and the followed lane's ends (merge side or null).
    readonly List<(double S, ServiceClearance.Span Edges)> serviceEdges = new();
    public readonly List<(double S, int Rank, int Count)> LaneRanks = new();
    public readonly List<(double S, string? Merge)> LaneEnds = new();
    // Junction events with their conflicts, by the path's s.
    public readonly List<JunctionEvent> Junctions = new();
    // Speed limit changes (README "제한속도와 정지 표지판"), the limit at points[0] (km/h, 0 none, null unknown) and
    // the state behind the latest point.
    public readonly List<SpeedEvent> SpeedEvents = new();
    public double? SpeedStartKmh;
    public string SpeedHistoryNote = "";
    SpeedState speed = new();
    double? speedKmh;
    // The road's lane speed class and urban flag at points[0] and where they change (the file's road_class, urban
    // and "road" events); null without speed rules.
    public readonly List<RoadEvent> RoadEvents = new();
    public (string Class, bool Urban)? RoadStart;
    (string Class, bool Urban)? road;
    readonly SpeedRules? speedRules;
    // The state after each note group from s on (the first one: at the start), for a lane change in follow mode.
    readonly List<(double S, SpeedState State)> speedStates = new();
    public SpeedState? SpeedStateAt(double s) => speedStates.LastOrDefault(x => x.S <= s).State ?? speedStates.FirstOrDefault().State;
    readonly Queue<(Vector3 point, (string type, SemaphoreKey? key)? mark, RouteGuide.Note[]? notes, LaneNote[]? lanes, JunctionEvent? junction, (double Offset, SpeedNote Note)[]? speeds, (char Kind, ulong Uid, ulong Exit, bool? OnRoute)? piece)> pending = new();
    public readonly List<(double S, char Kind, ulong Uid, ulong Exit, bool? OnRoute)> Pieces = new();
    public readonly LaneWalker Walker;
    public readonly StartPoint Origin;
    // Policy geometry behind a fresh path, independent of its distance
    // origin, speed rules and events. Never guess a predecessor at a fork.
    readonly double[][] rearPoints;
    public readonly float Width;
    public readonly int PathId;
    public string EndReason = "distance_limit";
    public SiteInfo? EndSite;   // the ferry or site at the lane's end (the file's end_site)
    public double StartS => Points[0].S;
    public double EndS => Points.Count == 0 ? 0 : Points[^1].S;
    public bool Extendable => EndReason == "distance_limit";
    RollingLane(LaneWalker walker, StartPoint origin, int pathId, SpeedRules? rules, double[][] behind)
    {
        Walker = walker;walker.PathId = pathId;Origin = origin;Width = origin.Width;
        PathId = pathId;speedRules = rules;rearPoints = behind;
    }
    static double[][] Behind(World world, StartPoint origin)
    {
        if (origin.Road is not {Length: > 0} road) return [];
        // Same road and lane centre as EmitRoad, up to the rear of the
        // policy's 30 m observation grid. Stop at the beginning of the item.
        var fraction = Math.Min(30.0 / road.Length, origin.Increasing ? origin.T : 1.0 - origin.T);
        if (fraction <= 0) return [];
        var center = world.Geometry(road).Centers[origin.Lane];
        int count = (int)Math.Ceiling(fraction * road.Length / 1.5);
        var points = new double[count][];
        for (int i = 0; i < count; ++i)
        {
            double offset = fraction * (count - i) / count;
            var p = Lane.Point(road, (float)(origin.T + (origin.Increasing ? -offset : offset)), center);
            points[i] = [p.X, -p.Z];
        }
        return points;
    }
    public RollingLane Fork(World view)
    {
        var copy = new RollingLane(new LaneWalker(view, Walker), Origin, PathId, speedRules, rearPoints)
        {
            SpeedStartKmh = SpeedStartKmh, SpeedHistoryNote = SpeedHistoryNote, speed = speed.Clone(), speedKmh = speedKmh,
            RoadStart = RoadStart, road = road, EndReason = EndReason, EndSite = EndSite
        };
        copy.Points.AddRange(Points);copy.Events.AddRange(Events);copy.RouteEvents.AddRange(RouteEvents);
        copy.serviceEdges.AddRange(serviceEdges);
        copy.LaneRanks.AddRange(LaneRanks);copy.LaneEnds.AddRange(LaneEnds);copy.Junctions.AddRange(Junctions);
        copy.SpeedEvents.AddRange(SpeedEvents);copy.RoadEvents.AddRange(RoadEvents);copy.Pieces.AddRange(Pieces);
        copy.speedStates.AddRange(speedStates);
        foreach (var next in pending) copy.pending.Enqueue(next);
        return copy;
    }

    // Only the selected truck arm ahead is a hint for the next walk.
    public (ulong Prefab, uint Arm)? BoothAhead(double truckS)
    {
        foreach (var e in Events)
            if (e.Key is {Booths: {} row} key && e.S + (key.LocatorOffset ?? 0) >= truckS &&
                row.List.Any(b => b.Taken && b.Semaphore == key.SemaphoreId && b.Usable && b.Trucks))
                return (key.Prefab, key.SemaphoreId);
        return null;
    }

    // seed: the speed state of the lane the truck left at a lane change (follow mode), instead of the history.
    public static RollingLane Start(World world, Vector3 position, Vector3 forward, int pathId, SpeedState? seed = null,
                                    (ulong Prefab, uint Arm)? preferredBooth = null)
    {
        var choice = world.Locate(position, forward, preferOpen: true);
        if (choice.Distance > choice.Width / 2 + choice.Allowance) throw new NoLaneException("off_lane", $"Current vehicle is outside the nearest mapped lane (distance {choice.Distance:F3}m)", choice.Distance);
        SpeedRules? rules = null;
        try {rules = world.SpeedRules;} catch (Exception ex) {MapLog.Error.WriteLine($"speed rules: {ex.Message}");}
        var lane = new RollingLane(new LaneWalker(world, choice, position, forward) {PreferredBooth = preferredBooth},
                                   choice, pathId, rules, Behind(world, choice));
        // The speed state at the start from the lane behind it (the posted limit, urban, traffic areas).
        if (rules is not null)
        {
            if (seed is not null)
            {
                lane.speed = seed.Clone();lane.Walker.Areas = seed.Areas.Keys.ToHashSet();
                lane.SpeedHistoryNote = $"from the lane left: {seed.Describe(rules)}";
            }
            else
                try
                {
                    var (state, areas, pieces, length) = SpeedHistory.Before(world, choice);
                    lane.speed = state;lane.Walker.Areas = areas;
                    lane.SpeedHistoryNote = $"{pieces} pieces, {length:F0} m: {state.Describe(rules)}";
                }
                catch (Exception ex) when (ex is InvalidOperationException or KeyNotFoundException or NullReferenceException or ArgumentException) {lane.SpeedHistoryNote = $"history failed: {ex.Message}";MapLog.Error.WriteLine($"speed history: {ex.Message}");}
            lane.SpeedStartKmh = lane.speedKmh = lane.speed.Value(rules).Truck;
            lane.RoadStart = lane.road = (lane.speed.Class, lane.speed.Urban);
            lane.speedStates.Add((double.NegativeInfinity, lane.speed.Clone()));
        }
        return lane;
    }
    // A speed note group (notes within 0.5 m on one point): applied together, then a change becomes an event at
    // the group's first note (the start value when it lies on the path's first point).
    void ApplySpeed((double Offset, SpeedNote Note)[] notes)
    {
        if (speedRules is null) return;
        for (int i = 0; i < notes.Length; )
        {
            int j = i;
            while (j + 1 < notes.Length && notes[j + 1].Offset - notes[i].Offset <= .5) ++j;
            SpeedNote? cause = null;
            for (int k = i; k <= j; ++k) {speed.Apply(notes[k].Note);if (notes[k].Note.Kind != "road" || cause is null) cause = notes[k].Note;}
            var (truck, car, source, _) = speed.Value(speedRules);
            double s = EndS + notes[i].Offset;
            if (truck != speedKmh)
            {
                if (Points.Count == 1 && s <= 1e-6 && SpeedEvents.Count == 0) SpeedStartKmh = truck;
                else SpeedEvents.Add(new(s, truck, source, truck is not null && truck != car, cause?.Kind == "road" ? null : cause?.Token));
                speedKmh = truck;
            }
            if ((speed.Class, speed.Urban) != road)
            {
                if (Points.Count == 1 && s <= 1e-6 && RoadEvents.Count == 0) RoadStart = (speed.Class, speed.Urban);
                else RoadEvents.Add(new(s, speed.Class, speed.Urban));
                road = (speed.Class, speed.Urban);
            }
            speedStates.Add((s, speed.Clone()));
            i = j + 1;
        }
    }
    // Appends lane points until the path reaches arc length target or the lane ends.
    public void Fill(double target)
    {
        var buffer = new List<Vector3>();
        var marks = new List<(int index, string type, SemaphoreKey? key)>();
        while (true)
        {
            if (pending.Count == 0)
            {
                buffer.Clear();marks.Clear();Walker.RouteEvents.Clear();Walker.LaneNotes.Clear();Walker.Junctions.Clear();Walker.SpeedMarks.Clear();
                if (!Walker.Step(buffer, marks))
                {
                    EndReason = Walker.EndReason!;EndSite = Walker.EndSite;
                    // No lane goes on at the next road (rank step over 6 m or a kink): the lane ends here.
                    if (EndReason == "lane_ends" && Points.Count > 0 && !LaneEnds.Any(e => e.S >= EndS)) LaneEnds.Add((EndS, null));
                    return;
                }
                // Route notes: a route_turn and the route_lane_mismatch of a later prefab (RouteAhead) can share a point.
                var speeds = Walker.SpeedMarks.GroupBy(m => m.Index).ToDictionary(g => g.Key, g => g.OrderBy(m => m.Offset).Select(m => (m.Offset, m.Note)).ToArray());
                for (int i = 0; i < buffer.Count; ++i) pending.Enqueue((buffer[i], marks.FirstOrDefault(m => m.index == i) is {type: not null} found ? ((string, SemaphoreKey?)?)(found.type, found.key) : null,
                    Walker.RouteEvents.Any(m => m.index == i) ? Walker.RouteEvents.Where(m => m.index == i).Select(m => m.note).ToArray() : null,
                    Walker.LaneNotes.Any(m => m.index == i) ? Walker.LaneNotes.Where(m => m.index == i).Select(m => m.note).ToArray() : null, Walker.Junctions.FirstOrDefault(m => m.index == i).junction,
                    speeds.GetValueOrDefault(i), i == 0 ? Walker.Piece : null));
                continue;
            }
            var (q, mark, notes, lanes, junction, speedNotes, piece) = pending.Peek();
            double x = q.X, y = -q.Z;
            if (Points.Count == 0) Points.Add((x, y, 0));
            else
            {
                double step = Math.Sqrt((x - Points[^1].X) * (x - Points[^1].X) + (y - Points[^1].Y) * (y - Points[^1].Y));
                if (step >= MinSpacing)
                {
                    if (EndS + step > target) {EndReason = "distance_limit";return;}
                    Points.Add((x, y, EndS + step));
                }
            }
            if (mark is {} m) Events.Add((m.type, EndS, m.key));
            if (piece is {} item) Pieces.Add((EndS, item.Kind, item.Uid, item.Exit, item.OnRoute));
            foreach (var note in notes ?? []) RouteEvents.Add((note, EndS));
            if (junction is not null) Junctions.Add(junction.Placed(EndS));
            foreach (var n in lanes ?? [])
                if (n.Edges is {} edge) serviceEdges.Add((EndS, edge));
                else if (n.Type == "lane_end") LaneEnds.Add((EndS, n.Merge));
                else if (LaneRanks.Count == 0 || LaneRanks[^1].Rank != n.Rank || LaneRanks[^1].Count != n.Count) LaneRanks.Add((EndS, n.Rank, n.Count));
            if (speedNotes is not null) ApplySpeed(speedNotes);
            pending.Dequeue();
        }
    }
    public void Trim(double before)
    {
        int keep = Points.FindIndex(p => p.S >= before) - 1;
        if (keep > 0) Points.RemoveRange(0, Math.Min(keep, Points.Count - 2));
        Events.RemoveAll(e => e.S < StartS);
        RouteEvents.RemoveAll(e => e.S < StartS);
        int item = Pieces.FindLastIndex(e => e.S <= StartS);
        if (item > 0) Pieces.RemoveRange(0, item);
        serviceEdges.RemoveAll(e => e.S + e.Edges.Length < StartS);
        LaneEnds.RemoveAll(e => e.S < StartS);
        // A junction the path is inside keeps its events until its end is behind.
        Junctions.RemoveAll(j => j.SEnd < StartS);
        // The lane rank and count at the first point stay as the top-level value.
        int current = LaneRanks.FindLastIndex(e => e.S <= StartS);
        if (current > 0) LaneRanks.RemoveRange(0, current);
        // The last speed limit change behind the first point becomes the top-level value.
        int passed = SpeedEvents.FindLastIndex(e => e.S < StartS);
        if (passed >= 0) {SpeedStartKmh = SpeedEvents[passed].Kmh;SpeedEvents.RemoveRange(0, passed + 1);}
        int roadPassed = RoadEvents.FindLastIndex(e => e.S < StartS);
        if (roadPassed >= 0) {RoadStart = (RoadEvents[roadPassed].Class, RoadEvents[roadPassed].Urban);RoadEvents.RemoveRange(0, roadPassed + 1);}
        int state = speedStates.FindLastIndex(x => x.S < StartS);
        if (state > 0) speedStates.RemoveRange(0, state);
    }
    // Rank and count at points[0].
    (int Rank, int Count)? LanesAtStart => LaneRanks.LastOrDefault(e => e.S <= StartS + 1e-9) is {Count: > 0} r ? (r.Rank, r.Count) : LaneRanks.Count > 0 ? (LaneRanks[0].Rank, LaneRanks[0].Count) : null;
    // Point and unit direction at arc length s (clamped to the polyline).
    public (double x, double y) At(double s)
    {
        int i = Points.FindIndex(p => p.S >= s);i = i < 0 ? Points.Count - 1 : Math.Max(i, 1);
        var (ax, ay, aS) = Points[i - 1];var (bx, by, bS) = Points[i];
        double t = bS > aS ? Math.Clamp((s - aS) / (bS - aS), 0, 1) : 0;
        return (ax + t * (bx - ax), ay + t * (by - ay));
    }
    public (double x, double y) Direction(double s)
    {
        int i = Points.FindIndex(p => p.S >= s);i = i < 0 ? Points.Count - 1 : Math.Max(i, 1);
        var (ax, ay, _) = Points[i - 1];var (bx, by, _) = Points[i];
        double n = Math.Sqrt((bx - ax) * (bx - ax) + (by - ay) * (by - ay));
        return n > 0 ? ((bx - ax) / n, (by - ay) / n) : (1, 0);
    }
    public bool Holds((double s, double distance) p) =>
        p.distance <= Math.Max(Width * .75, Width / 2 + Origin.Allowance) || p.distance <= Width * .75 + Lane.WideTurn && TurnAt(p.s) is not null;
    public (ulong Prefab, double Turn)? TurnAt(double s)
    {
        int at = Pieces.FindLastIndex(e => e.S <= s);
        while (at >= 0 && Pieces[at].Kind != 'p' && Pieces[at].S > s - Lane.HoldSpan) --at;
        if (at < 0 || Pieces[at].Kind != 'p' || at + 1 < Pieces.Count && Pieces[at + 1].S < s - Lane.HoldSpan) return null;
        var (ax, ay) = Direction(s - Lane.HoldSpan);var (bx, by) = Direction(s + Lane.HoldSpan);
        double turn = Lane.Turn(new Vector2((float)ax, (float)ay), new Vector2((float)bx, (float)by));
        return turn >= Lane.HoldTurn ? (Pieces[at].Uid, turn) : null;
    }
    // At a crossing the later stretch can be closer in XY. Prefer the
    // stretch along the truck only when it actually contains the truck.
    // A jump here could trim the current road before the next publication.
    public (double s, double distance) Project(double x, double y, (double X, double Y) forward = default)
    {
        (double s, double distance) best = (0, double.PositiveInfinity);
        var aligned = best;
        for (int i = 0; i + 1 < Points.Count; ++i)
        {
            var (ax, ay, aS) = Points[i];var (bx, by, bS) = Points[i + 1];
            double dx = bx - ax, dy = by - ay, length2 = dx * dx + dy * dy;
            double t = Math.Clamp(((x - ax) * dx + (y - ay) * dy) / length2, 0, 1);
            double distance = Math.Sqrt(Math.Pow(x - ax - t * dx, 2) + Math.Pow(y - ay - t * dy, 2));
            if (distance < best.distance) best = (aS + t * (bS - aS), distance);
            if (distance < aligned.distance && dx * forward.X + dy * forward.Y > Math.Abs(dx * forward.Y - dy * forward.X))
                aligned = (aS + t * (bS - aS), distance);
        }
        return aligned.distance <= Width / 2 ? aligned : best;
    }
    // How candidate, a lane started at this lane's point truckS or beside it, compares with this lane ahead. Begins:
    // its first 20 m stay within 0.5 m of this lane (Detail: where it leaves otherwise). Change: null when it stays
    // within 1 m of this lane, ends alike (both go on, or the same end within 2 m) and has the same route events
    // (route_turn, route_lane_mismatch: the lane changes the planner needs) on the common part, past the prefab the
    // truck is in (a path started inside it notes that one at its start).
    public (bool Begins, string Detail, string? Change) Compare(double truckS, RollingLane candidate)
    {
        double ahead = EndS - truckS, length = candidate.EndS - candidate.StartS;
        (double s, double off) worst = (0, 0);
        foreach (var p in candidate.Points)
        {
            double s = p.S - candidate.StartS;
            if (s > ahead) break;
            double off = Project(p.X, p.Y).distance;
            if (s <= 20 && off > .5) return (false, $"{off:F2} m at {s:F1} m from the truck", null);
            if (off > worst.off) worst = (s, off);
        }
        bool ends = (!Extendable || !candidate.Extendable) && (EndReason != candidate.EndReason || EndSite?.Stop?.Kind != candidate.EndSite?.Stop?.Kind || Math.Abs(length - ahead) > 2);
        static string Notes(IEnumerable<RouteGuide.Note> notes) => string.Join(';', notes.Select(n => $"{n.Type}:{n.Prefab:x}:{n.Exit:x}:{string.Join(',', n.LanesOk)}:{n.Lane}"));
        double common = Math.Min(ahead, length);
        string before = Notes(RouteEvents.Where(e => e.S - truckS > 1 && e.S - truckS <= common).Select(e => e.Note));
        string after = Notes(candidate.RouteEvents.Where(e => e.S - candidate.StartS > 1 && e.S - candidate.StartS <= common).Select(e => e.Note));
        if (worst.off <= 1 && !ends && before == after) return (true, "", null);
        return (true, "", $"{(worst.off > 1 ? $"{worst.off:F1} m off at {worst.s:F0} m from the truck" : before != after ? "route events" : "same way")}; {EndReason} {ahead:F0} m -> {candidate.EndReason} {length:F0} m");
    }
    // A new route revision (follow): the lane walked again with the new route from the lane the truck is on. That is
    // the published lane from the truck's point on it, except where the truck is past the lane's half width and the
    // lane runs straight there (mid lane change, pushed onto the next lane): then the lane started at the truck, when
    // it is another lane. Returned (as path pathId) when it is that other lane or when Compare finds a change; null
    // when the way ahead stays the same, and also when the walk from the published lane does not begin on it
    // (another curve picked inside a junction), when the published lane is kept. The reason goes to stderr.
    public static RollingLane? RouteRewalk(World world, RollingLane rolling, (double s, double distance) truck, Vector3 position, Vector3 forward, int pathId, double distance)
    {
        int revision = world.Route!.Revision;
        if (truck.distance > rolling.Width / 2 && rolling.TurnAt(truck.s) is null)
        {
            RollingLane? own = null;
            try {own = Start(world, position, forward, pathId, rolling.SpeedStateAt(truck.s), rolling.BoothAhead(truck.s));own.Fill(distance);}
            catch (InvalidOperationException) {own = null;}
            if (own is {Points.Count: >= 2} && rolling.Compare(truck.s, own) is {Begins: false} other)
            {
                MapLog.Error.WriteLine($"route revision {revision}: the truck is {truck.distance:F2} m off the published lane, on another lane ({other.Detail}): path {pathId}");
                return own;
            }
        }
        var (cx, cy) = rolling.At(truck.s);var (hx, hy) = rolling.Direction(truck.s);
        RollingLane candidate;
        try
        {
            candidate = Start(world, new Vector3((float)cx, position.Y, -(float)cy), new Vector3((float)hx, 0, -(float)hy), pathId, rolling.SpeedStateAt(truck.s), rolling.BoothAhead(truck.s));
            candidate.Fill(distance);
        }
        catch (InvalidOperationException ex) {MapLog.Error.WriteLine($"route revision {revision}: no lane from the truck ({ex.Message}); the lane stays");return null;}
        if (candidate.Points.Count < 2) {MapLog.Error.WriteLine($"route revision {revision}: the lane walked again ends at once ({candidate.EndReason}); the lane stays");return null;}
        var (begins, where, change) = rolling.Compare(truck.s, candidate);
        if (!begins) {MapLog.Error.WriteLine($"route revision {revision}: the lane walked again leaves the published lane {where}; the lane stays");return null;}
        if (change is null) {MapLog.Error.WriteLine($"route revision {revision}: the lane ahead stays ({rolling.EndS - truck.s:F0} m, {rolling.EndReason})");return null;}
        MapLog.Error.WriteLine($"route revision {revision}: the lane ahead changes ({change}): path {pathId}");
        return candidate;
    }
    // The side lane (follow) the truck is on (within its half width) that next, the lane started at the truck,
    // begins on and goes along the same way (Compare); null when there is none.
    public static RollingLane? SideTaken(IEnumerable<RollingLane?> sides, RollingLane next, double x, double y)
    {
        foreach (var side in sides)
        {
            if (side is not {Points.Count: >= 2}) continue;
            var at = side.Project(x, y, next.Direction(next.StartS));
            if (at.distance <= side.Width / 2 && side.Compare(at.s, next) is {Begins: true, Change: null}) return side;
        }
        return null;
    }
    // lost: the lane_lost field (LaneLoss), only on the published lane kept while no lane starts at the truck.
    public void Write(string output, int revision, object? lost = null, Action<string, object?>? publish = null)
    {
        if (Points.Count < 2) throw new InvalidOperationException("No forward lane segment remains");
        // Events by s (a stable sort: the semaphore, route and lane events keep their order at one s).
        var lanes = LanesAtStart;
        var events = Events.Select(e => (e.S, Event(e))).Concat(RouteEvents.Select(e => (e.S, RouteGuide.Event(e.Note, e.S))))
            .Concat(serviceEdges.Select(e => (e.S, (object)new {type = "service_edges", s = e.S, end_s = e.S + e.Edges.Length, left_m = e.Edges.Left, right_m = e.Edges.Right})))
            .Concat(LaneRanks.Where(e => e.S > StartS + 1e-9).Select(e => (e.S, (object)new {type = "lanes", s = e.S, rank = e.Rank, count = e.Count})))
            .Concat(LaneEnds.Select(e => (e.S, (object)new {type = "lane_end", s = e.S, merge = e.Merge})))
            // Conflicts past the last point (the path ends inside the prefab) come with the extension.
            .Concat(Junctions.SelectMany(j => j.Conflicts.Where(c => c.S <= EndS + .01).Select(c => (c.S, c.Json(j.Prefab))).Prepend((j.S, j.Json()))))
            // Speed limit changes up to the last point (a sign's change can lie up to one point step beyond it).
            .Concat(SpeedEvents.Where(e => e.S <= EndS + .01).Select(e => (e.S, e.Json())))
            .Concat(RoadEvents.Where(e => e.S <= EndS + .01).Select(e => (e.S, e.Json()))).OrderBy(e => e.S).Select(e => e.Item2);
        if (!Extendable && EndSite?.Stop is {} stop)
            events = events.Append(new {type = "service_stop", s = EndS, kind = stop.Kind, x = stop.Position.X, y = -stop.Position.Z});
        if (EndReason == "route_end" && EndSite is {Stop: null} siteEntry && siteEntry.Kind != "company")
            events = events.Append(new {type = "service_entry", s = EndS, prefab = siteEntry.Prefab.ToString("x16")});
        var data = new {frame_id = "world", lane_width_m = Width, points = Points.Select(p => new[] {p.X, p.Y}),
            rear_points = StartS == 0 ? rearPoints : Array.Empty<double[]>(),
            end_reason = EndReason, revision, path_id = PathId, start_s = StartS, events, lane_rank = lanes?.Rank, lane_count = lanes?.Count,
            speed_limit_mps = SpeedStartKmh is double k ? Math.Round(k / 3.6, 2) : (double?)null, road_class = RoadStart?.Class, urban = RoadStart?.Urban};
        if (publish is not null)
        {
            publish(output, data);
            if (!Extendable && EndSite is {} end) publish(output + ".end_site", end.Json());
            if (lost is not null) publish(output + ".lane_lost", lost);
            return;
        }
        var text = JsonSerializer.Serialize(data);
        // end_site: only at an end at a ferry or site, so other files stay as they were.
        if (!Extendable && EndSite is {} site) text = text[..^1] + ",\"end_site\":" + JsonSerializer.Serialize(site.Json()) + "}";
        if (lost is not null) text = text[..^1] + ",\"lane_lost\":" + JsonSerializer.Serialize(lost) + "}";
        Replace(output, text);
    }
    // A traffic light or toll gate event: type and s as before, then the semaphore key. The
    // game's semaphores in memory carry (prefab uid, number) and the number is the descriptor's
    // SemaphoreId (✔ 2026-11-30, 5 prefabs, 18 semaphores; README), so semaphore = SemaphoreId.
    static object Event((string Type, double S, SemaphoreKey? Key) e)
    {
        if (e.Key is not {} k) return new {type = e.Type, s = e.S};
        if (k.Booths is not {} b)
            return k.LocatorOffset is not double offset ? new {type = e.Type, s = e.S, prefab = k.Prefab.ToString("x"), semaphore = k.SemaphoreId, semaphore_type = k.Type, descriptor_type = k.DescriptorType, profile = k.Profile}
                : new {type = e.Type, s = e.S, prefab = k.Prefab.ToString("x"), semaphore = k.SemaphoreId, semaphore_type = k.Type, descriptor_type = k.DescriptorType, profile = k.Profile, s_locator = e.S + offset};
        // A toll plaza: the fields above, then the entry lane rank and the booths.
        var o = new Dictionary<string, object?> {["type"] = e.Type, ["s"] = e.S, ["prefab"] = k.Prefab.ToString("x"), ["semaphore"] = k.SemaphoreId, ["semaphore_type"] = k.Type, ["descriptor_type"] = k.DescriptorType, ["profile"] = k.Profile};
        if (k.LocatorOffset is double so) o["s_locator"] = e.S + so;
        o["lane"] = b.Lane;
        o["booths"] = b.List.Select(x => new {semaphore = x.Semaphore, semaphore_type = x.Type, trucks = x.Trucks, rules = x.Rules, lanes = x.Lanes, s = Math.Round(e.S + x.Along, 2), offset_m = Math.Round(x.Lateral, 2), taken = x.Taken, usable = x.Usable});
        return o;
    }
    // The no-lane file (no points, no lane_width_m); why: LaneLoss's state.
    public static void WriteNone(string output, int revision, object why, Action<string, object?>? publish = null)
    {
        var data = new {frame_id = "world", points = Array.Empty<double[]>(), end_reason = "no_lane", revision, path_id = (int?)null, start_s = (double?)null, events = Array.Empty<object>(),
            no_lane = why};
        if (publish is not null) publish(output, data);
        else Replace(output, JsonSerializer.Serialize(data));
    }
    // Atomic replace. A reader holding the file open makes the replace fail on Windows; retry briefly.
    public static void Replace(string output, string text)
    {
        string staging = output + "." + Guid.NewGuid().ToString("N") + ".tmp";
        try
        {
            File.WriteAllText(staging, text);
            for (int attempt = 0; ; ++attempt)
            {
                try {File.Move(staging, output, overwrite: true);break;}
                catch (IOException) when (attempt < 40) {Thread.Sleep(25);}
                catch (UnauthorizedAccessException) when (attempt < 40) {Thread.Sleep(25);}
            }
        }
        finally {if (File.Exists(staging)) File.Delete(staging);}
    }
}

// --audit-looks <csv>: checks the lane model of every road look used on the installed map
// against the prefab navigation curves joined to its roads (the game's own lane ends).
static class Audit
{
    sealed class Stats {public int roads, samples, matched;public double km, maxError;public List<double> errors = new();public string model = "";}
    public static void Run(World world, string output)
    {
        world.RequireAll();
        var roads = world.Map.MapItems.Values.OfType<Road>().ToList();
        var stats = new Dictionary<string, Stats>();
        string Key(Road r) => r.RoadType + (r.LeftHandTraffic ? ":lht" : "");
        foreach (var r in roads)
        {
            var key = Key(r);
            if (!stats.TryGetValue(key, out var s))
            {
                string model;
                try {model = world.Geometry(r).Describe();} catch (InvalidOperationException ex) {model = "unsupported: " + ex.Message;}
                stats[key] = s = new Stats {model = model};
            }
            s.roads++;s.km += r.Length / 1000;
        }
        var noCurves = new Dictionary<string, int>();
        foreach (var prefab in world.Map.MapItems.Values.OfType<Prefab>())
        {
            var view = PrefabView.Of(world, prefab);
            if (view is null)
            {
                // Prefabs on roads that the walker cannot follow by navigation curves.
                if (prefab.Nodes.Any(n => n.ForwardItem is Road || n.BackwardItem is Road))
                {
                    string why = $"{prefab.Nodes.Count} nodes, {(world.Descriptor(prefab) is null ? "no descriptor" : "no curves")}";
                    noCurves[why] = noCurves.GetValueOrDefault(why) + 1;
                }
                continue;
            }
            for (int i = 0; i < view.N; ++i)
            {
                var node = prefab.Nodes[i];
                var other = node.ForwardItem?.Uid == prefab.Uid ? node.BackwardItem : node.BackwardItem?.Uid == prefab.Uid ? node.ForwardItem : null;
                if (other is not Road road) continue;
                bool atEnd = road.ForwardNode.Uid == node.Uid;
                if (!atEnd && road.Node.Uid != node.Uid) continue;
                LaneGeometry g;
                try {g = world.Geometry(road);} catch (InvalidOperationException) {g = null!;}
                var c = road.InterpolateCurve(atEnd ? 1 : 0);
                var right = Vector3.Transform(Vector3.UnitX, c.Rotation);var along = Vector3.Transform(-Vector3.UnitZ, c.Rotation);
                int k = view.Ppd(i);
                foreach (var (lines, into) in new[] {(view.D.Nodes[k].InputLines, true), (view.D.Nodes[k].OutputLines, false)})
                foreach (var ci in lines.Where(view.Valid).Distinct())
                {
                    var p = view.Point(ci, into ? 0 : 1) - c.Position;
                    if (Math.Abs(Vector3.Dot(p, along)) > .3f) continue;
                    // A curve entering the prefab at the road's end node carries traffic along the road.
                    bool forward = into == atEnd;
                    float x = Vector3.Dot(p, right);
                    var s = stats[Key(road)];
                    s.samples++;
                    if (g is not null)
                    {
                        double error = Enumerable.Range(0, g.Centers.Length).Where(l => g.Forward[l] == forward).Select(l => (double)Math.Abs(g.Centers[l] - x)).DefaultIfEmpty(double.PositiveInfinity).Min();
                        if (error <= .3) {s.matched++;s.maxError = Math.Max(s.maxError, error);s.errors.Add(error);}
                    }
                }
            }
        }
        using var csv = new StreamWriter(output);
        csv.WriteLine("look,roads,length_km,samples,matched,matched_share,max_matched_error_m,median_error_m,model");
        foreach (var (key, s) in stats.OrderByDescending(x => x.Value.km))
        {
            s.errors.Sort();
            csv.WriteLine(string.Join(',', key, s.roads, s.km.ToString("F1", CultureInfo.InvariantCulture), s.samples, s.matched,
                (s.samples == 0 ? double.NaN : (double)s.matched / s.samples).ToString("F3", CultureInfo.InvariantCulture), s.maxError.ToString("F3", CultureInfo.InvariantCulture),
                (s.errors.Count == 0 ? double.NaN : s.errors[s.errors.Count / 2]).ToString("F3", CultureInfo.InvariantCulture), "\"" + s.model.Replace("\"", "'") + "\""));
        }
        var supported = stats.Values.Where(s => !s.model.StartsWith("unsupported")).ToList();
        Console.WriteLine(JsonSerializer.Serialize(new {output, looks = stats.Count, roads = roads.Count, length_km = Math.Round(roads.Sum(r => r.Length) / 1000, 1),
            supported_km = Math.Round(supported.Sum(s => s.km), 1), unsupported_km = Math.Round(stats.Values.Sum(s => s.km) - supported.Sum(s => s.km), 1),
            samples = supported.Sum(s => s.samples), matched = supported.Sum(s => s.matched), max_matched_error_m = supported.Max(s => s.maxError),
            road_prefabs_without_curves = noCurves,
            looks_below_90pct = stats.Where(x => x.Value.samples >= 20 && !x.Value.model.StartsWith("unsupported") && x.Value.matched < .9 * x.Value.samples).Select(x => $"{x.Key} {x.Value.matched}/{x.Value.samples}"),
            unsupported = stats.Where(x => x.Value.model.StartsWith("unsupported")).OrderByDescending(x => x.Value.km).Select(x => $"{x.Key} {x.Value.km:F1} km: {x.Value.model}")}));
    }
}

// The map key of a traffic light or barrier event: prefab uid, descriptor SemaphoreId (the
// number the game's semaphore in memory carries), its type (a UseProfile semaphore's profile
// slot type, otherwise the descriptor type), the descriptor type and the semaphore profile.
// Locators: the semaphore's locators (SCS world position, -Z axis on the ROS plane); LocatorOffset/LocatorLateral:
// where the nearest one projects onto the path, along it from the event and beside it (m).
// A toll booth (LaneWalker.Booths): Along is the arc length from the event's point, Lateral left +.
sealed record BoothInfo(uint Semaphore, string Type, bool Trucks, int[] Lanes, double Along, double Lateral, bool Taken, string[] Rules, bool Usable);

// A lane note of the walker: "lanes" (rank from the left, lane count of the direction) or
// "lane_end" (Merge: "left", "right", or null for a lane that ends without one to merge into).
sealed record LaneNote(string Type, int Rank, int Count, string? Merge)
{
    public ServiceClearance.Span? Edges {get; init;}
    public static LaneNote End(string? merge) => new("lane_end", 0, 0, merge);
}

sealed record SemaphoreKey(ulong Prefab, uint SemaphoreId, string Type, string DescriptorType, string Profile)
{
    // A toll plaza's booths (BarrierAutomatic / BarrierManualTimed event) and the path's entry lane rank: see LaneWalker.Booths.
    public (int Lane, BoothInfo[] List)? Booths {get;init;}
    public (Vector3 Position, Vector2 Axis)[]? Locators {get;init;}
    public double? LocatorOffset {get;init;}
    public double? LocatorLateral {get;init;}
}

// Python 호스트는 실행 중에 표준 오류 핸들을 바꿀 수 있다. DLL에서는 진단 출력을
// 생략하고 호출 실패는 콜백으로 알린다. 다른 슬롯과 파일 모드의 출력은 건드리지 않는다.
// 지도를 미리 읽는 작업에도 같은 설정을 전파한다.
sealed class MapLog : IDisposable
{
    static readonly AsyncLocal<bool> silent = new();
    public static TextWriter Error => silent.Value ? TextWriter.Null : Console.Error;
    readonly bool previous = silent.Value;
    MapLog() => silent.Value = true;
    public static MapLog Mute() => new();
    public void Dispose() => silent.Value = previous;
}
