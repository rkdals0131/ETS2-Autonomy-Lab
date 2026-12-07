using System.Diagnostics;
using System.Numerics;
using System.Runtime.InteropServices;
using System.Text;
using System.Text.Json;

// The route the game's GPS shows, read from the running game with PROCESS_VM_READ only (no
// injection, no writes): the static base_ctrl pointer (ETS2LA's pattern in the installed
// executable) holds the game_ctrl unit; its gps_manager (member offset from ETS2LA's second
// pattern) has a simple route source whose route task lists the route in order as nodes, with
// the prefabs between them (research/sources/ETS2LA_plugin-3b01d90b5be2 src/prism/navigation,
// checked on 1.61.1.1 and 1.61.1.9; the entry size grew from 0x30 to 0x38 in 1.62.3.3 and is
// detected, see ParseRoute). Consecutive nodes share the road or prefab between them
// (node_item_t backward/forward item), which gives the item chain without the map. Written to
// <out>.route.json in the route file format (README) when the game's route task changes.
sealed class GameRoute : IDisposable
{
    readonly string file;
    // Every file written, one JSON line each (the route file itself is replaced): the file's object with the
    // local time first. Started anew by the provider.
    readonly string? history;
    public GameRoute(string file, string? history = null)
    {
        this.file = file;this.history = history;
        if (history is not null)
            try {File.WriteAllText(history, "");}
            catch (Exception ex) when (ex is IOException or UnauthorizedAccessException) {Console.Error.WriteLine($"game route: history {history} not started: {ex.Message}");this.history = null;}
    }
    const uint VmRead = 0x10, QueryLimited = 0x1000;
    [DllImport("kernel32", SetLastError = true)] static extern nint OpenProcess(uint access, bool inherit, int pid);
    [DllImport("kernel32", SetLastError = true)] static extern bool ReadProcessMemory(nint process, nint address, byte[] buffer, nint size, out nint read);
    [DllImport("kernel32")] static extern bool CloseHandle(nint handle);

    nint process;
    int pid;
    long baseAddress, ctrlRva, gpsOffset;
    // Set when the executable's patterns do not give one address: the route file then says so
    // ("pattern not found" / "pattern ambiguous") instead of "not driving".
    (string reason, string detail)? scanFailure;
    (long task, long data, long size) seen;
    int revision;
    string? cleared;
    public string? LastError;

    // One read: the bytes or an exception (a freed or moved route task reads as an error or as
    // data that fails the checks below; the next cycle reads again).
    byte[] Read(long address, int size)
    {
        if (address == 0) throw new InvalidOperationException("null game pointer");
        var buffer = new byte[size];
        if (!ReadProcessMemory(process, (nint)address, buffer, size, out var read) || read != size)
            throw new InvalidOperationException($"game memory at {address:x} unreadable");
        return buffer;
    }
    long Pointer(long address) => BitConverter.ToInt64(Read(address, 8));

    void Attach()
    {
        var found = Process.GetProcessesByName("eurotrucks2").FirstOrDefault() ?? throw new InvalidOperationException("game not running");
        if (process != 0 && found.Id == pid) return;
        Detach();
        process = OpenProcess(VmRead | QueryLimited, false, found.Id);
        if (process == 0) throw new InvalidOperationException($"OpenProcess failed ({Marshal.GetLastWin32Error()})");
        pid = found.Id;baseAddress = found.MainModule!.BaseAddress;
        if (ctrlRva == 0 && scanFailure is null) Scan(found.MainModule.FileName); // once: the scan reads the whole executable
        seen = default;
    }
    void Detach() {if (process != 0) CloseHandle(process);process = 0;pid = 0;}
    public void Dispose() => Detach();

    // base_ctrl: mov rax,[rip+disp32] (instance pointer); gps_manager: lea rcx,[rax+disp32] (member offset).
    // Each pattern matches more than once (twice in 1.61.1.9 and 1.62.3.3): every match is
    // decoded, and the scan accepts only when all of them give the same value.
    void Scan(string exe)
    {
        var image = File.ReadAllBytes(exe);
        int pe = BitConverter.ToInt32(image, 0x3C), sections = BitConverter.ToUInt16(image, pe + 6), table = pe + 24 + BitConverter.ToUInt16(image, pe + 20);
        for (int i = 0; i < sections; ++i)
        {
            int at = table + 40 * i;
            if (Encoding.ASCII.GetString(image, at, 8).TrimEnd('\0') != ".text") continue;
            int va = BitConverter.ToInt32(image, at + 12), size = BitConverter.ToInt32(image, at + 16), raw = BitConverter.ToInt32(image, at + 20);
            var code = image.AsSpan(raw, size);
            var ctrls = new SortedSet<long>();
            foreach (int match in FindAll(code, "48 8b ? ? ? ? ? 48 8b ? 48 8b ? 48 8b 80")) ctrls.Add(va + match + 7 + BitConverter.ToInt32(code.Slice(match + 3, 4)));
            var gpss = new SortedSet<long>();
            foreach (int match in FindAll(code, "48 8d 88 ? ? ? ? 48 85 c9 74 ? 48 8b 01 48 8d 54")) gpss.Add(BitConverter.ToUInt32(code.Slice(match + 3, 4)));
            scanFailure = Unique("base_ctrl", ctrls) ?? Unique("gps_manager", gpss);
            if (scanFailure is {} failure) {Console.Error.WriteLine($"game route: {failure.reason}: {failure.detail}");return;}
            ctrlRva = ctrls.Min;gpsOffset = gpss.Min;
            Console.Error.WriteLine($"game route: base_ctrl pointer rva {ctrlRva:x}, gps_manager +{gpsOffset:x}");
            return;
        }
        scanFailure = ("pattern not found", "no .text section in the game executable");
        Console.Error.WriteLine($"game route: {scanFailure.Value.reason}: {scanFailure.Value.detail}");
    }
    static (string, string)? Unique(string name, SortedSet<long> values) => values.Count switch
    {
        0 => ("pattern not found", $"{name} pattern has no match in the game executable (game update?)"),
        1 => null,
        _ => ("pattern ambiguous", $"{name} pattern matches decode to {string.Join(", ", values.Select(v => v.ToString("x")))}"),
    };
    static List<int> FindAll(ReadOnlySpan<byte> code, string pattern)
    {
        var parts = pattern.Split(' ');
        var bytes = parts.Select(p => p == "?" ? -1 : Convert.ToInt32(p, 16)).ToArray();
        var found = new List<int>();
        for (int i = 0; i + bytes.Length <= code.Length; ++i)
        {
            int k = 0;
            while (k < bytes.Length && (bytes[k] < 0 || code[i + k] == bytes[k])) ++k;
            if (k == bytes.Length) found.Add(i);
        }
        return found;
    }

    // The unit's class name from its descriptor getter (vtable slot 5: lea rax,[rip+disp32]; ret), never called.
    string UnitName(long unit)
    {
        long getter = Pointer(Pointer(unit) + 5 * 8);
        var code = Read(getter, 8);
        if (code[0] != 0x48 || code[1] != 0x8D || code[2] != 0x05 || code[7] != 0xC3) throw new InvalidOperationException("unexpected unit descriptor getter");
        long descriptor = getter + 7 + BitConverter.ToInt32(code, 3);
        var name = Read(Pointer(Pointer(descriptor)), 32);
        return Encoding.ASCII.GetString(name, 0, Math.Max(0, Array.IndexOf(name, (byte)0)));
    }

    // Remaining: the game's distance and time to the destination from this node (map scale: about
    // 19x the world outside cities, 3x inside, as the GPS shows it). Via: the prefab of the route's
    // prefab entry right after this node (kind 4), none when the next entry is a node.
    internal sealed record Node(ulong Uid, Vector3 Position, (byte Kind, ulong Uid) Back, (byte Kind, ulong Uid) Forward, float Remaining, float RemainingTime)
    {
        public (byte Kind, ulong Uid) Via {get; init;}
    }

    // (written, items): reads the route task's header every call, the route only when it changed.
    public (bool written, int items) Update()
    {
        Attach();
        if (scanFailure is {} failure) return Clear(failure.reason, failure.detail);
        long ctrl = Pointer(baseAddress + ctrlRva);
        if (ctrl == 0) return Clear("not driving", "base_ctrl empty");
        // Another unit is the menu or a loading screen; after a game update it can also be a
        // pointer that the pattern no longer finds right (the detail names the unit).
        if (UnitName(ctrl) is var unit && unit != "game_ctrl") return Clear("not driving", $"base_ctrl holds {unit}");
        long gps = ctrl + gpsOffset, task = Pointer(gps + 8 + 0x20);
        if (task == 0) return Clear("no route");
        // route_items: dynamic array {vptr, data, size, capacity, allocator}; the entry size is found by ParseRoute.
        var header = Read(task + 0x78, 32);
        long data = BitConverter.ToInt64(header, 8), size = BitConverter.ToInt64(header, 16), capacity = BitConverter.ToInt64(header, 24);
        if (size <= 0 || size > capacity || size > 200_000 || data == 0) throw new InvalidOperationException($"inconsistent route items ({size}/{capacity})");
        if (seen == (task, data, size)) return (false, (int)size);
        var nodes = ParseRoute(data, size, Read, ref entrySize);
        // The task may have been replaced while reading: keep the result only if its header still holds.
        if (Pointer(gps + 8 + 0x20) != task || BitConverter.ToInt64(Read(task + 0x78 + 8, 8)) != data) throw new InvalidOperationException("route changed while reading");
        if (nodes.Count < 2) return Clear("no route", $"{nodes.Count} route node");
        Write(nodes);
        seen = (task, data, size);
        return (true, nodes.Count);
    }

    // Reads game memory: the bytes, or an exception when the range is unreadable.
    internal delegate byte[] MemoryReader(long address, int size);

    // The route item entry size for this process (0: not found yet); ParseRoute re-detects it
    // when a read with it fails the checks.
    static int entrySize;
    static int reportedSize;
    // Known entry sizes are hints, tried in this order: 0x30 (1.61), 0x38 (1.62.3.3), then 0x40, 0x28.
    // Every layout keeps u32 kind at +0, the node or prefab pointer at +8, remaining distance at
    // +0x24 and remaining time at +0x28 (1.62.3.3 adds a second distance/time pair and a fraction after them).
    static readonly int[] EntrySizes = [0x30, 0x38, 0x40, 0x28];

    // The route's nodes from the route items array (data, size): with the remembered entry size
    // if it still passes, otherwise with every candidate. A candidate passes when every entry has
    // kind 0 (node) or 1 (prefab), every node entry points at a readable node with a nonzero uid
    // and a plausible position, and there are at least 2 nodes; among several, the one with the
    // most consecutive node pairs sharing an item wins (the first in the hint order on a tie).
    // With none, the nodes of a size whose entries all read but hold fewer than 2 nodes (after a delivery
    // the game keeps the destination's node alone): no route to the caller.
    internal static List<Node> ParseRoute(long data, long size, MemoryReader read, ref int known)
    {
        if (known != 0 && TryEntries(data, size, known, read, out var cached, out _) && cached.Count >= 2) return cached;
        var failures = new List<string>();
        (int size, List<Node> nodes, int pairs)? best = null;
        List<Node>? few = null;
        foreach (int candidate in EntrySizes)
        {
            if (!TryEntries(data, size, candidate, read, out var nodes, out var why)) {failures.Add($"{candidate:x}: {why}");continue;}
            if (nodes.Count < 2) {failures.Add($"{candidate:x}: {nodes.Count} nodes");few ??= nodes;continue;}
            int pairs = SharedPairs(nodes);
            if (best is null || pairs > best.Value.pairs) best = (candidate, nodes, pairs);
        }
        if (best is null && few is not null) return few;
        if (best is not {} found) throw new InvalidOperationException($"route nodes unreadable: no route item size passes (tried {string.Join("; ", failures)})");
        known = found.size;
        if (reportedSize != found.size) {Console.Error.WriteLine($"game route: route item size {found.size:x}");reportedSize = found.size;}
        return found.nodes;
    }
    static int SharedPairs(List<Node> nodes)
    {
        int pairs = 0;
        for (int i = 0; i + 1 < nodes.Count; ++i)
        {
            var (a, b) = (nodes[i], nodes[i + 1]);
            if (new[] {a.Forward, a.Back}.Any(x => x.Uid != 0 && (x == b.Back || x == b.Forward))) ++pairs;
        }
        return pairs;
    }
    static bool TryEntries(long data, long size, int stride, MemoryReader read, out List<Node> nodes, out string why)
    {
        nodes = [];
        try
        {
            var raw = read(data, checked((int)size * stride));
            for (int i = 0; i < size; ++i)
            {
                int at = i * stride;
                uint kind = BitConverter.ToUInt32(raw, at);
                if (kind == 1)
                {
                    // A prefab entry (its pointer: the prefab item, ETS2LA route_item_t): the nodes around
                    // it share that prefab. Kept for the node before it: where the route turns back through
                    // a roundabout prefab both nodes are the same and only this entry names the prefab.
                    // An unreadable one is left out; it does not fail the entry size.
                    long item = BitConverter.ToInt64(raw, at + 8);
                    if (nodes.Count > 0 && item != 0)
                        try {var via = Item(read, item);if (via.Item1 == 4 && via.Item2 != 0) nodes[^1] = nodes[^1] with {Via = via};}
                        catch (Exception ex) when (ex is InvalidOperationException or ArgumentException) {}
                    continue;
                }
                if (kind != 0) {why = $"entry {i} kind {kind}";return false;}
                long pointer = BitConverter.ToInt64(raw, at + 8);
                if (pointer == 0) {why = $"entry {i} null node";return false;}
                var node = read(pointer, 0x38);
                var p = new Vector3(BitConverter.ToInt32(node, 0), BitConverter.ToInt32(node, 4), BitConverter.ToInt32(node, 8)) / 256;
                ulong uid = BitConverter.ToUInt64(node, 0x30);
                if (uid == 0) {why = $"entry {i} node uid 0";return false;}
                if (!float.IsFinite(p.X) || !float.IsFinite(p.Y) || !float.IsFinite(p.Z) || Math.Abs(p.X) >= 500_000 || Math.Abs(p.Z) >= 500_000 || Math.Abs(p.Y) >= 5_000)
                {why = $"entry {i} node position {p}";return false;}
                nodes.Add(new(uid, p, Item(read, BitConverter.ToInt64(node, 0x20)), Item(read, BitConverter.ToInt64(node, 0x28)),
                    BitConverter.ToSingle(raw, at + 0x24), BitConverter.ToSingle(raw, at + 0x28)));
            }
        }
        catch (Exception ex) when (ex is InvalidOperationException or ArgumentException or OverflowException) {why = ex.Message;return false;}
        why = "";
        return true;
    }
    static (byte, ulong) Item(MemoryReader read, long address)
    {
        if (address == 0) return (0, 0);
        var item = read(address, 0x48);
        return (item[0xA], BitConverter.ToUInt64(item, 0x40));
    }

    // --game-route-selftest: ParseRoute on synthetic memory images, no game access. For entry
    // sizes 0x30 and 0x38: four nodes, a prefab entry between the second and third, consecutive
    // nodes sharing a road or the prefab. Then a broken image no size passes.
    public static int SelfTest()
    {
        int failed = 0;
        void Check(string name, bool ok, string detail = "")
        {
            Console.WriteLine($"{(ok ? "pass" : "FAIL")} {name}{(detail.Length > 0 ? ": " + detail : "")}");
            if (!ok) ++failed;
        }
        int known = 0;
        foreach (int stride in new[] {0x30, 0x38, 0x30})
        {
            var (image, data, size) = SyntheticRoute(stride, broken: false);
            try
            {
                var nodes = ParseRoute(data, size, image.Read, ref known);
                Check($"entry size {stride:x}: size detected", known == stride, $"got {known:x}");
                Check($"entry size {stride:x}: 4 nodes in order", nodes.Select(n => n.Uid).SequenceEqual(new ulong[] {0x101, 0x102, 0x103, 0x104}), string.Join(",", nodes.Select(n => n.Uid.ToString("x"))));
                Check($"entry size {stride:x}: 3 shared items", SharedPairs(nodes) == 3, $"{SharedPairs(nodes)}");
                Check($"entry size {stride:x}: remaining distance and time", nodes[0].Remaining == 3000 && nodes[0].RemainingTime == 300 && nodes[^1].Remaining == 0,
                    $"{nodes[0].Remaining}/{nodes[0].RemainingTime} .. {nodes[^1].Remaining}");
                Check($"entry size {stride:x}: positions", nodes[1].Position == new Vector3(1100, 10, -2000), $"{nodes[1].Position}");
                Check($"entry size {stride:x}: the prefab entry names the prefab between nodes 2 and 3", nodes[1].Via == (4, 0x202) && Shared(nodes[1], nodes[2]) == (4, 0x202) && nodes[0].Via == default,
                    $"{nodes[1].Via} {Shared(nodes[1], nodes[2])}");
            }
            catch (Exception ex) {Check($"entry size {stride:x}", false, ex.Message);}
        }
        // A turn back through a roundabout prefab: node B twice around the prefab entry. B touches
        // the prefab (its backward item) and the road back to A (its forward item, which the rule without
        // the prefab entry took).
        foreach (int stride in new[] {0x30, 0x38})
        {
            var (image, data, size) = SyntheticTurnBack(stride);
            int k = 0;
            try
            {
                var nodes = ParseRoute(data, size, image.Read, ref k);
                var chain = Enumerable.Range(0, nodes.Count - 1).Select(i => Shared(nodes[i], nodes[i + 1])).ToList();
                Check($"turn back through a prefab, entry size {stride:x}: nodes A B B A", nodes.Select(n => n.Uid).SequenceEqual(new ulong[] {0x111, 0x112, 0x112, 0x111}), string.Join(",", nodes.Select(n => n.Uid.ToString("x"))));
                Check($"turn back through a prefab, entry size {stride:x}: road, prefab, road", chain.SequenceEqual(new (byte, ulong)[] {(3, 0x211), (4, 0x212), (3, 0x211)}), string.Join(",", chain));
            }
            catch (Exception ex) {Check($"turn back through a prefab, entry size {stride:x}", false, ex.Message);}
        }
        // The history: every file written is one line, the file's object with the local time first.
        {
            string dir = Path.Combine(Path.GetTempPath(), "map_lane_provider-selftest-" + Environment.ProcessId);
            Directory.CreateDirectory(dir);
            try
            {
                var (image, data, size) = SyntheticTurnBack(0x30);
                int k = 0;
                var nodes = ParseRoute(data, size, image.Read, ref k);
                var route = new GameRoute(Path.Combine(dir, "x.route.json"), Path.Combine(dir, "x.route-history.jsonl"));
                route.Write(nodes);route.Clear("no route");route.Write(nodes);
                var lines = File.ReadAllLines(Path.Combine(dir, "x.route-history.jsonl"));
                var docs = lines.Select(l => JsonDocument.Parse(l).RootElement).ToList();
                Check("history: one line per file written", lines.Length == 3 && docs.Select(d => d.GetProperty("revision").GetInt32()).SequenceEqual([1, 2, 3]), $"{lines.Length} lines");
                Check("history: local time first, then the route file's fields", lines.All(l => l.StartsWith("{\"local_time\":\"")) && docs[1].GetProperty("unavailable").GetString() == "no route"
                    && docs[2].GetProperty("items")[1].GetProperty("uid").GetString() == "0000000000000212" && docs[2].GetRawText().Contains(File.ReadAllText(Path.Combine(dir, "x.route.json"))[1..]), lines.Length > 0 ? lines[0][..Math.Min(80, lines[0].Length)] : "");
                new GameRoute(Path.Combine(dir, "x.route.json"), Path.Combine(dir, "x.route-history.jsonl"));
                Check("history: started anew", new FileInfo(Path.Combine(dir, "x.route-history.jsonl")).Length == 0);
            }
            catch (Exception ex) {Check("history", false, ex.Message);}
            finally {try {Directory.Delete(dir, true);} catch (IOException) {}}
        }
        // After a delivery the game's route holds the destination's node alone: no route, the remembered size stays.
        {
            var (image, data, _) = SyntheticRoute(0x38, broken: false);
            int k = 0x38;
            try
            {
                var nodes = ParseRoute(data, 1, image.Read, ref k);
                Check("one node: no route", nodes.Count == 1 && nodes[0].Uid == 0x101 && k == 0x38, $"{nodes.Count} nodes, size {k:x}");
            }
            catch (Exception ex) {Check("one node: no route", false, ex.Message);}
        }
        {
            var (image, data, size) = SyntheticRoute(0x38, broken: true);
            int before = known;
            try {ParseRoute(data, size, image.Read, ref known);Check("broken image rejected", false, "parsed");}
            catch (InvalidOperationException ex) {Check("broken image rejected", ex.Message.Contains("tried"), ex.Message);}
            Check("broken image keeps the remembered size", known == before);
        }
        Console.WriteLine(failed == 0 ? "game route selftest: all passed" : $"game route selftest: {failed} failed");
        return failed == 0 ? 0 : 1;
    }

    sealed class Image
    {
        readonly List<(long at, byte[] bytes)> regions = [];
        public void Add(long at, byte[] bytes) => regions.Add((at, bytes));
        public byte[] Read(long address, int size)
        {
            foreach (var (at, bytes) in regions)
                if (address >= at && address + size <= at + bytes.Length) return bytes.AsSpan((int)(address - at), size).ToArray();
            throw new InvalidOperationException($"game memory at {address:x} unreadable");
        }
    }
    static (Image, long data, long size) SyntheticRoute(int stride, bool broken)
    {
        var image = new Image();
        // Items: road 0x201 (node 1-2), prefab 0x202 (node 2-3), road 0x203 (node 3-4).
        long[] items = [0x30000, 0x30100, 0x30200];
        byte[] kinds = [3, 4, 3];
        for (int i = 0; i < 3; ++i)
        {
            var item = new byte[0x48];
            item[0xA] = kinds[i];
            BitConverter.TryWriteBytes(item.AsSpan(0x40), 0x201UL + (ulong)i);
            image.Add(items[i], item);
        }
        var entries = new List<(uint kind, long pointer, float remaining, float time)>();
        for (int i = 0; i < 4; ++i)
        {
            long at = 0x20000 + 0x100 * i;
            var node = new byte[0x38];
            BitConverter.TryWriteBytes(node.AsSpan(0), (1000 + 100 * i) * 256);
            BitConverter.TryWriteBytes(node.AsSpan(4), 10 * 256);
            BitConverter.TryWriteBytes(node.AsSpan(8), -2000 * 256);
            BitConverter.TryWriteBytes(node.AsSpan(0x20), i > 0 ? items[i - 1] : 0); // backward item
            BitConverter.TryWriteBytes(node.AsSpan(0x28), i < 3 ? items[i] : 0);    // forward item
            BitConverter.TryWriteBytes(node.AsSpan(0x30), broken ? 0UL : 0x101UL + (ulong)i);
            image.Add(at, node);
            entries.Add((0, at, 3000 - 1000 * i, 300 - 100 * i));
            if (i == 1) entries.Add((1, items[1], 1500, 150)); // the prefab between nodes 2 and 3
        }
        var raw = new byte[entries.Count * stride];
        for (int i = 0; i < entries.Count; ++i)
        {
            var e = entries[i];
            int at = i * stride;
            BitConverter.TryWriteBytes(raw.AsSpan(at), e.kind);
            BitConverter.TryWriteBytes(raw.AsSpan(at + 8), e.pointer);
            BitConverter.TryWriteBytes(raw.AsSpan(at + 0x24), e.remaining);
            BitConverter.TryWriteBytes(raw.AsSpan(at + 0x28), e.time);
            // The bytes after them differ from a kind (1.62.3.3: a second distance/time pair, a fraction).
            if (stride > 0x2C) BitConverter.TryWriteBytes(raw.AsSpan(at + 0x2C), e.remaining + 7);
            if (stride > 0x30) {BitConverter.TryWriteBytes(raw.AsSpan(at + 0x30), e.time + 3);BitConverter.TryWriteBytes(raw.AsSpan(at + 0x34), .5f);}
        }
        const long data = 0x10000;
        image.Add(data, raw);
        return (image, data, entries.Count);
    }
    // Entries node A, node B, prefab P, node B, node A: road R 0x211 from B to A (B's forward item, A's
    // backward item), prefab P 0x212 ending at B (B's backward item).
    static (Image, long data, long size) SyntheticTurnBack(int stride)
    {
        var image = new Image();
        const long road = 0x31000, prefab = 0x31100, a = 0x21000, b = 0x21100;
        foreach (var (at, kind, uid) in new[] {(road, (byte)3, 0x211UL), (prefab, (byte)4, 0x212UL)})
        {
            var item = new byte[0x48];
            item[0xA] = kind;
            BitConverter.TryWriteBytes(item.AsSpan(0x40), uid);
            image.Add(at, item);
        }
        foreach (var (at, x, back, forward, uid) in new[] {(a, 900, road, 0L, 0x111UL), (b, 1000, prefab, road, 0x112UL)})
        {
            var node = new byte[0x38];
            BitConverter.TryWriteBytes(node.AsSpan(0), x * 256);
            BitConverter.TryWriteBytes(node.AsSpan(4), 10 * 256);
            BitConverter.TryWriteBytes(node.AsSpan(8), -2000 * 256);
            BitConverter.TryWriteBytes(node.AsSpan(0x20), back);
            BitConverter.TryWriteBytes(node.AsSpan(0x28), forward);
            BitConverter.TryWriteBytes(node.AsSpan(0x30), uid);
            image.Add(at, node);
        }
        (uint kind, long pointer)[] entries = [(0, a), (0, b), (1, prefab), (0, b), (0, a)];
        var raw = new byte[entries.Length * stride];
        for (int i = 0; i < entries.Length; ++i)
        {
            BitConverter.TryWriteBytes(raw.AsSpan(i * stride), entries[i].kind);
            BitConverter.TryWriteBytes(raw.AsSpan(i * stride + 8), entries[i].pointer);
            BitConverter.TryWriteBytes(raw.AsSpan(i * stride + 0x24), 400f - 100 * i);
            BitConverter.TryWriteBytes(raw.AsSpan(i * stride + 0x28), 40f - 10 * i);
        }
        const long data = 0x11000;
        image.Add(data, raw);
        return (image, data, entries.Length);
    }
    // Writes when the route goes, the file is missing or the reason changes (a stale file from
    // an earlier run, or "not driving" turning into "pattern not found", is replaced).
    (bool, int) Clear(string reason, string? detail = null)
    {
        string state = reason + "\n" + detail;
        if (seen != default || !File.Exists(file) || cleared != state)
            Publish(JsonSerializer.Serialize(new {frame_id = "world", source = "game", revision = ++revision, created = DateTime.UtcNow.ToString("o"), unavailable = reason, detail}));
        seen = default;cleared = state;
        return (false, 0);
    }
    // The route file, and its line in the history (local time first).
    void Publish(string json)
    {
        RollingLane.Replace(file, json);
        if (history is null) return;
        try {File.AppendAllText(history, $"{{\"local_time\":\"{DateTime.Now:yyyy-MM-ddTHH:mm:ss.fff}\",{json[1..]}\n");}
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException) {Console.Error.WriteLine($"game route: history not written: {ex.Message}");}
    }

    // The road or prefab both nodes touch; none across a ferry or train (the game joins the ports'
    // nodes directly). The route's prefab entry between them names it when it is one: a turn back
    // through a roundabout prefab has the same node on both sides, which touches the prefab and the
    // item before it (that item would be taken otherwise).
    internal static (byte Kind, ulong Uid) Shared(Node a, Node b) =>
        a.Via.Uid != 0 && (a.Via == a.Forward || a.Via == a.Back) && (a.Via == b.Back || a.Via == b.Forward) ? a.Via
            : new[] {a.Forward, a.Back}.FirstOrDefault(x => x.Uid != 0 && (x == b.Back || x == b.Forward));

    void Write(List<Node> nodes)
    {
        static double R(double v) => Math.Round(v, 2);
        static double[] Ros(Vector3 p) => [R(p.X), R(-p.Z), R(p.Y)];
        var items = new List<object>();
        double s = 0;
        for (int i = 0; i + 1 < nodes.Count; ++i)
        {
            var (a, b) = (nodes[i], nodes[i + 1]);
            double length = Vector2.Distance(new(a.Position.X, a.Position.Z), new(b.Position.X, b.Position.Z));
            var shared = Shared(a, b);
            string kind = shared.Uid == 0 ? "gap" : shared.Kind == 3 ? "road" : shared.Kind == 4 ? "prefab" : $"item{shared.Kind}";
            items.Add(new {kind, uid = shared.Uid == 0 ? null : shared.Uid.ToString("x16"), entry_node = a.Uid.ToString("x16"), exit_node = b.Uid.ToString("x16"),
                forward = kind == "road" ? shared == a.Forward : (bool?)null, exit_curves = Array.Empty<int>(), lanes_ok = Array.Empty<int>(),
                s_start_m = R(s), length_m = R(length), game_distance_m = R(a.Remaining - b.Remaining)});
            s += length;
        }
        Publish(JsonSerializer.Serialize(new {frame_id = "world", source = "game", revision = ++revision, created = DateTime.UtcNow.ToString("o"),
            start = Ros(nodes[0].Position)[..2], goal = Ros(nodes[^1].Position)[..2], length_m = R(s), eta_s = (double?)null,
            game_distance_m = R(nodes[0].Remaining), game_time_s = R(nodes[0].RemainingTime), items, polyline = nodes.Select(n => Ros(n.Position))}));
    }
}
