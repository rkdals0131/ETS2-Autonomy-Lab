using System.Diagnostics;
using System.Text;

// Definitions parsed from the game archives (road looks, speed rule tables), kept in binary files beside the
// provider build (README "정의 캐시"). The key holds what the parse reads and how: the game executable's version,
// every archive file of the game folder (name, size, write time) and the provider and TruckLib builds. A file with
// another key, another format or that cannot be read is parsed again and replaced; it never stops a start.
static class DefCache
{
    const int Format = 1;
    const string Magic = "map_lane_provider definitions";

    public static string Key(string game, IEnumerable<string> archiveStamps)
    {
        var parts = new List<string> {$"format {Format}"};
        var exe = Path.Combine(game, "bin", "win_x64", "eurotrucks2.exe");
        parts.Add(File.Exists(exe) ? "exe " + FileVersionInfo.GetVersionInfo(exe).FileVersion : "exe ?");
        parts.Add("provider " + typeof(DefCache).Assembly.ManifestModule.ModuleVersionId);
        parts.Add("trucklib " + typeof(TruckLib.Sii.SiiFile).Assembly.ManifestModule.ModuleVersionId);
        parts.Add("trucklib map " + typeof(TruckLib.ScsMap.Map).Assembly.ManifestModule.ModuleVersionId);
        parts.Add("trucklib core " + typeof(TruckLib.Token).Assembly.ManifestModule.ModuleVersionId);
        parts.AddRange(archiveStamps);
        return string.Join(';', parts);
    }

    // The cached value of name under key, or parse() written to the cache (an atomic replace: providers started
    // together read and write the same file).
    public static T Load<T>(string name, string key, Func<T> parse, Action<BinaryWriter, T> write, Func<BinaryReader, T> read)
    {
        string path = Path.Combine((Path.GetDirectoryName(typeof(DefCache).Assembly.Location) ?? AppContext.BaseDirectory), name);
        string? stale = null;
        try
        {
            using var r = new BinaryReader(File.OpenRead(path), Encoding.UTF8);
            if (r.ReadString() != Magic) stale = "not a definition cache";
            else if (r.ReadString() != key) stale = "another key";
            else
            {
                var value = read(r);
                if (r.BaseStream.Position == r.BaseStream.Length) return value;
                stale = "bytes left over";
            }
        }
        catch (FileNotFoundException) {stale = "none";}
        catch (Exception ex) {stale = ex.Message;}
        var watch = Stopwatch.StartNew();
        var parsed = parse();
        try
        {
            var staging = path + "." + Environment.ProcessId + ".tmp";
            using (var w = new BinaryWriter(File.Create(staging), Encoding.UTF8)) {w.Write(Magic);w.Write(key);write(w, parsed);}
            File.Move(staging, path, true);
            MapLog.Error.WriteLine($"{name}: parsed in {watch.ElapsedMilliseconds} ms and written (cache: {stale})");
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException) {MapLog.Error.WriteLine($"{name} not written: {ex.Message}");}
        return parsed;
    }

    public static void Strings(BinaryWriter w, IReadOnlyCollection<string> list) {w.Write(list.Count);foreach (var s in list) w.Write(s);}
    public static string[] Strings(BinaryReader r) {var a = new string[r.ReadInt32()];for (int i = 0; i < a.Length; ++i) a[i] = r.ReadString();return a;}
    public static void Floats(BinaryWriter w, float[] list) {w.Write(list.Length);foreach (var f in list) w.Write(f);}
    public static float[] Floats(BinaryReader r) {var a = new float[r.ReadInt32()];for (int i = 0; i < a.Length; ++i) a[i] = r.ReadSingle();return a;}
}
