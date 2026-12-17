using System.Collections;
using System.Diagnostics;
using System.Globalization;
using System.Numerics;
using System.Runtime.InteropServices;

// city_vec.dll에서 기존 FollowState를 직접 구동한다. 시뮬레이터의 프레임마다
// 파일·파이프를 오가지 않고 변경된 차로와 주변 도로만 C++에 넘긴다.
public sealed class NativeFollow
{
    // native_lanes.cpp의 put과 같은 순서. 소유권은 한 번의 콜백 안에서만 유효하다.
    enum Kind { Null, Boolean, Integer, Number, Text, Pair, Triple, Array, Object, Error }
    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    delegate nint Put(nint target, nint parent, [MarshalAs(UnmanagedType.LPUTF8Str)] string? key, Kind kind,
                      long integer = 0, double x = 0, double y = 0, double z = 0,
                      [MarshalAs(UnmanagedType.LPUTF8Str)] string? text = null);

    readonly string game, route;
    readonly Put put;
    readonly nint target;
    World? world;
    FollowState? follow;

    NativeFollow(nint game, nint route, nint target, nint put)
    {
        this.game = Marshal.PtrToStringUTF8(game)!;
        this.route = Marshal.PtrToStringUTF8(route)!;
        this.target = target;
        this.put = Marshal.GetDelegateForFunctionPointer<Put>(put);
    }

    // 지도 공급기의 익명 이벤트와 차로 점을 그대로 방문한다. 본선, 양쪽 차로,
    // 교차로에 필드가 추가돼도 별도 이벤트 스키마를 유지할 필요가 없다.
    void Visit(nint parent, string? key, object? item)
    {
        switch (item)
        {
            case null: put(target, parent, key, Kind.Null); break;
            case bool b: put(target, parent, key, Kind.Boolean, b ? 1 : 0); break;
            case string s: put(target, parent, key, Kind.Text, text: s); break;
            case float f:
                // 파일에 기록되는 float의 왕복 표현을 동일한 double로 읽는다.
                put(target, parent, key, Kind.Number, x: double.Parse(f.ToString("R", CultureInfo.InvariantCulture), CultureInfo.InvariantCulture)); break;
            case double d: put(target, parent, key, Kind.Number, x: d); break;
            case double[] a when a.Length == 2: put(target, parent, key, Kind.Pair, x: a[0], y: a[1]); break;
            case double[] a when a.Length == 3: put(target, parent, key, Kind.Triple, x: a[0], y: a[1], z: a[2]); break;
            case IConvertible n: put(target, parent, key, Kind.Integer, n.ToInt64(CultureInfo.InvariantCulture)); break;
            case IDictionary dict:
                nint map = put(target, parent, key, Kind.Object);
                foreach (DictionaryEntry pair in dict) Visit(map, (string)pair.Key, pair.Value);
                break;
            case IEnumerable items:
                nint array = put(target, parent, key, Kind.Array);
                foreach (var value in items) Visit(array, null, value);
                break;
            default:
                nint obj = put(target, parent, key, Kind.Object);
                foreach (var field in item.GetType().GetProperties()) Visit(obj, field.Name, field.GetValue(item));
                break;
        }
    }

    // 파일 모드에서 갱신 실패는 다음 주기에 재시도한다. 메모리로 전송 중 실패한 경우
    // 일부 필드만 채운 차로를 제어기가 읽기 전에 오류를 호출자에게 알린다.
    void Publish(string key, object? data)
    {
        try { Visit(0, key, data); }
        catch (Exception e) { put(target, 0, null, Kind.Error, text: e.ToString()); }
    }

    [UnmanagedCallersOnly]
    public static nint Create(nint game, nint route, nint target, nint put)
    {
        return GCHandle.ToIntPtr(GCHandle.Alloc(new NativeFollow(game, route, target, put)));
    }

    [UnmanagedCallersOnly]
    public static int Update(nint handle, double x, double y, double z, double heading, double t)
    {
        using var quiet = MapLog.Mute();
        var api = (NativeFollow)GCHandle.FromIntPtr(handle).Target!;
        try
        {
            var position = new Vector3((float)x, (float)z, -(float)y);
            var forward = new Vector3(-(float)Math.Sin(heading), 0, -(float)Math.Cos(heading));
            if (api.world is null)
            {
                api.world = new World(api.game, position);
                if (api.route.Length > 0) api.world.Route = RouteGuide.Load(api.route);
                api.world.Preload(position);
                api.follow = new FollowState(api.world, "0", 1000, 180, 600, 300, api.Publish);
            }
            api.follow!.Step((position, forward), t, Stopwatch.GetTimestamp(), null, false);
            return 0;
        }
        catch (Exception ex)
        {
            api.put(api.target, 0, null, Kind.Error, text: ex.ToString());
            return -1;
        }
    }

    [UnmanagedCallersOnly]
    public static void Destroy(nint handle)
    {
        var h = GCHandle.FromIntPtr(handle);
        try { ((NativeFollow)h.Target!).world?.Dispose(); }
        finally { h.Free(); }
    }
}
