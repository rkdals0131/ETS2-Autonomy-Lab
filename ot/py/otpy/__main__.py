import argparse
from contextlib import ExitStack
import json
import math
import sys
import time
import uuid
from pathlib import Path
from . import Client, LoaderClient, StateReader

# The resident loader's game controls (ot/native/drive_api.hpp OtDriveControl, loader 0.50.0) and
# those that need the pedals in the driving session (ot_drive_pedal_controls).
CONTROL_NAMES = ("attach", "parkingbrake", "gearup", "geardown", "gear0", "geardrive", "gearreverse", "drive", "reverse",
                 "light", "hblight", "flasher4way", "horn", "liftaxle", "liftaxlet", "engine", "cruiectrl", "cruiectrlinc",
                 "cruiectrldec", "cruiectrlres")
PEDAL_CONTROLS = {"parkingbrake", "gearup", "geardown", "gear0", "geardrive", "gearreverse", "drive", "reverse", "engine",
                  "cruiectrl", "cruiectrlinc", "cruiectrldec", "cruiectrlres"}


def press_controls(client, controls, wait_s, gap_s):
    """Arm (steering, plus the pedals for a pedal control), press each control with the core's drive
    press (activate: the activate action), keep the session alive with zero commands in between, then
    disarm and release the lease. Prints one JSON line per press."""
    import ctypes
    ticks = ctypes.windll.kernel32.GetTickCount64
    ticks.restype = ctypes.c_uint64
    owner = "press-" + uuid.uuid4().hex[:8]
    axes = 3 if any(control in PEDAL_CONTROLS for control in controls) else 1

    def owned(command, **arguments):
        return client.request(command, owner=owner, **arguments)

    owned("lease", action="claim")
    epoch = None
    try:
        print(f"Bring the game window to the front; arming (axes {axes}) for up to {wait_s:.0f} s", file=sys.stderr, flush=True)
        deadline = time.monotonic() + wait_s
        heartbeat = time.monotonic()
        while True:
            reply = owned("drive", action="arm", drive_owner=owner, axes=axes)
            if reply.get("accepted"):
                epoch = reply["epoch"]
                break
            if time.monotonic() > deadline:
                raise RuntimeError(f"Not armed: {reply.get('reason')} {reply.get('error')}")
            time.sleep(0.2)
            if time.monotonic() - heartbeat > 1:
                owned("lease", action="heartbeat")
                heartbeat = time.monotonic()
        sequence = 0

        def hold(seconds):
            nonlocal sequence
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                sequence += 1
                reply = owned("drive", action="command", drive_owner=owner, epoch=epoch, sequence=sequence,
                              deadline_ms=int(ticks()) + 190, steering=0.0, throttle=0.0, brake=0.0, axes=axes)
                if not reply.get("armed"):
                    raise RuntimeError(f"Released by the game side: {reply.get('reason')}")
                time.sleep(0.05)
            owned("lease", action="heartbeat")

        hold(0.2)
        for control in controls:
            if control == "activate":
                reply = owned("drive", action="activate", drive_owner=owner, epoch=epoch)
            else:
                reply = owned("drive", action="press", control=control, drive_owner=owner, epoch=epoch)
            print(json.dumps({"control": control, "accepted": reply.get("accepted"), "reason": reply.get("reason"),
                              "needs_pedals": reply.get("needs_pedals")}), flush=True)
            hold(gap_s)
        hold(0.3)
    finally:
        if epoch is not None:
            try:
                owned("drive", action="disarm", drive_owner=owner, epoch=epoch)
            except Exception as error:
                print(f"Disarm: {error}", file=sys.stderr)
        try:
            owned("lease", action="release")
        except Exception as error:
            print(f"Lease release: {error}", file=sys.stderr)
    return 0


def job_target_line(reading):
    """One line of the job target's state (core 0.71.0 runtime values; README 9 meanings are static
    analysis): the selection, HUD activation and state, marker colour, coupling, the job's flags and the
    check point's distance and heading to the selected spot."""
    if not reading:
        return "no reading"
    if not reading.get("available"):
        return f"not available: {reading.get('error')}"
    hud, marker, coupling, trailer = (reading.get(k) or {} for k in ("hud", "marker", "coupling", "trailer"))
    parts = [f"job={'yes' if reading.get('job') else 'no'}", f"selected={reading.get('selected_target_name')}"]
    if hud.get("read"):
        name = hud.get("activation_name") or ""
        parts.append(f"activation={hud['activation']:#x}{'(' + name + ')' if name else ''} job_state={hud['job_state']}({hud.get('job_state_name')})"
                     f" parked_spot={hud.get('parked_spot')}")
    else:
        parts.append("hud=not read")
    parts.append(f"marker={marker.get('color')}")
    if coupling.get("read"):
        legs = coupling.get("legs_fraction")
        parts.append(f"coupling={coupling['state']}({coupling.get('state_name')}) legs={'-' if legs is None else f'{legs:.2f}'}"
                     + (" attach_disabled" if coupling.get("attach_disabled") else "") + (" detach_disabled" if coupling.get("detach_disabled") else ""))
    else:
        parts.append("coupling=not read")
    if trailer.get("present"):
        parts.append("trailer=" + (",".join(k for k in ("coupled", "attached") if trailer.get(k)) or "present"))
        selected, spots, ref = reading.get("selected_target"), reading.get("spots") or [], trailer.get("reference")
        if isinstance(selected, int) and 0 <= selected < len(spots) and spots[selected].get("valid") and ref:
            spot = spots[selected]
            heading = math.degrees(abs(math.remainder(trailer["reference_yaw"] - spot["yaw"], 2 * math.pi)))
            parts.append(f"to_spot={math.hypot(ref[0] - spot['x'], ref[1] - spot['y']):.2f}m/{heading:.1f}deg")
    else:
        parts.append("trailer=none")
    if reading.get("job_flags_read"):
        parts.append(f"auto_park={int(reading['auto_park_used'])} auto_load={int(reading['auto_load_used'])}"
                     f" not_placed={int(reading['auto_park_not_placed'])} delivered_spot={reading['delivered_spot']}")
    if reading.get("error"):
        parts.append(f"error={reading['error']}")
    return " ".join(parts)


def watch_job_target(client, seconds, hz, out):
    """Reads the job target from the pipe (a guarded read on the pipe thread, as job_target does) at hz
    and prints a line when job_target_line changes; out: every changed reading as a JSON line."""
    start, last, period = time.monotonic(), None, 1.0 / hz
    with ExitStack() as resources:
        sink = resources.enter_context(open(out, "x", encoding="utf-8")) if out else None
        while seconds is None or time.monotonic() - start < seconds:
            begin = time.monotonic()
            result = client.request("job_target")
            reading = result.get("fresh") or result.get("latest")
            line = job_target_line(reading) if reading else f"no reading ({result.get('fresh_error')})"
            if line != last:
                print(f"{time.monotonic() - start:8.2f}s {line}", flush=True)
                if sink:
                    print(json.dumps({"t_s": round(time.monotonic() - start, 3), "reading": reading}, ensure_ascii=False), file=sink, flush=True)
                last = line
            time.sleep(max(0.0, period - (time.monotonic() - begin)))
    return 0


def main():
    parser = argparse.ArgumentParser(description="ot_core local client (Windows x64)")
    parser.add_argument("--timeout", type=float, default=5.0)
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("loader", help="Resident loader control; module changes run at SDK frame end").add_argument(
        "action", choices=("status", "load", "unload", "reload"), default="status", nargs="?")
    for name in ("ping", "version", "hooks", "frames", "schema", "snapshot", "state", "panic", "dump", "reload_permissions", "truck_config", "configs",
                 "sdk_timing", "traffic"):
        sub.add_parser(name)
    job_target = sub.add_parser("job_target", help="Job spots, job trailer and (core 0.71.0) HUD, marker, coupling and job flags; "
                                "read-only. Without --watch: the full reply (scan, last frame-end reading, a fresh read)")
    job_target.add_argument("--watch", type=float, metavar="SECONDS", help="Print one line whenever the state changes (0: until Ctrl+C)")
    job_target.add_argument("--hz", type=float, default=5.0)
    job_target.add_argument("--out", help="With --watch: a new JSONL file of every changed reading")
    sub.add_parser("read").add_argument("field")
    profile = sub.add_parser("main_profile", help="Sample the game main thread's instruction pointer; read-only, bounded")
    profile.add_argument("action", choices=("start", "status", "stop", "stacks"), default="status", nargs="?")
    profile.add_argument("--hz", type=float, default=250.0)
    profile.add_argument("--seconds", type=float, default=20.0)
    profile.add_argument("--depth", type=int, default=48, help="Call-stack frames per sample with start; 0 records only RIP")
    profile.add_argument("--thread", type=int, default=0, help="With start: another game thread id (see perf's thread table); default main")
    profile.add_argument("--out", help="With stacks: write the finished run's stacks here for ot.cmd hotspots")
    perf = sub.add_parser("perf", help="One labeled performance sample (PresentMon + core counters); read-only")
    perf.add_argument("label", help="File name for <out>/<label>.csv/.json; alternate A/B labels, e.g. A1 B1 A2 B2")
    perf.add_argument("--seconds", type=float, default=30.0)
    perf.add_argument("--profile-hz", type=float, default=0.0, help="Also sample the main thread at this rate (e.g. 250)")
    perf.add_argument("--profile-depth", type=int, default=48, help="Call-stack frames per main-thread sample; 0 records only RIP")
    perf.add_argument("--out", help="Directory; default research/live/<today>-perf")
    abab = sub.add_parser("passes_abab", help="docs/28 §6: alternate parallel_passes off/serial perf samples (A first)")
    abab.add_argument("prefix", help="Labels <prefix>-off-<n> and <prefix>-on-<n>, e.g. pp-drive")
    abab.add_argument("--pairs", type=int, default=2)
    abab.add_argument("--seconds", type=float, default=30.0)
    abab.add_argument("--settle", type=float, default=10.0, help="Seconds after each mode change before sampling")
    abab.add_argument("--profile-hz", type=float, default=0.0)
    abab.add_argument("--min-kmh", type=float, help="First wait until the truck holds this speed for 10 s (highway set)")
    abab.add_argument("--out", help="Directory; default research/live/<today>-perf")
    abab.add_argument("--a", choices=("off", "serial", "parallel", "alternate"), default="off", help="Mode of the A samples")
    abab.add_argument("--b", choices=("off", "serial", "parallel", "alternate"), default="serial", help="Mode of the B samples")
    abab.add_argument("--order", choices=("ticket", "free", "concurrent"), help="Required when A or B is parallel/alternate")
    abab.add_argument("--accept-foreign-hooks", action="store_true", help="order=ticket only, as in parallel_passes")
    sub.add_parser("perf_table", help="One line per saved perf sample").add_argument("files", nargs="+")
    spots = sub.add_parser("hotspots", help="Main-thread time per function from saved perf stacks (offline)")
    spots.add_argument("files", nargs="+", help="<label>.json or <label>.stacks.json; several are merged")
    spots.add_argument("--top", type=int, default=40)
    spots.add_argument("--focus", help="Callers and callees of one function, e.g. eurotrucks2.exe+0x2B1B40")
    spots.add_argument("--folded", help="Also write root-first folded stacks for speedscope.app")
    spots.add_argument("--tree", type=float, metavar="SHARE",
                       help="Print the root-first call tree instead, hiding branches below this share (e.g. 0.02)")
    # Changing tier, render_probe, camera_rig or stream requires the bridge lease;
    # from this CLI only their status forms, camera_rig apply and panic work alone.
    sub.add_parser("tier", help="Show the tier; setting it requires the bridge lease").add_argument(
        "value", type=int, choices=(0, 1), nargs="?")
    probe = sub.add_parser("render_probe", help="Inspect the Tier 1 render-call observer; switching requires the bridge lease")
    probe.add_argument("mode", choices=("on", "off", "status"), default="status", nargs="?")
    probe.add_argument("--vehicles", action="store_true", help="With on: read vehicle model metadata at mirror pass compilation")
    probe.add_argument("--mode", dest="hook_mode", choices=("observe", "rig"), default="observe",
                       help="observe: capture hooks; rig: only the four camera placement hooks")
    probe.add_argument("--frames", action="store_true", help="With rig mode: also observe Present intervals")
    proxy = sub.add_parser("proxy_coexistence", help="snowymoon proxy and sensor cameras (research/snowymoon/sensor_coexistence.md): "
                           "off by default, needs allow_proxy_sensor_coexistence and render_probe observe; static-analysis hypothesis")
    proxy.add_argument("mode", choices=("on", "off", "status", "trace", "dump"), default="status", nargs="?",
                       help="trace: read-only recording of the proxy ring cursor and history record at each owner change; "
                       "dump: save the rows (--out)")
    proxy.add_argument("--out", help="With dump: JSON file for the trace rows")
    passes = sub.add_parser("parallel_passes", help="docs/28: postpone type 1 render passes to the end of the pass loop and record them "
                            "there in order on the main thread (serial), record them on engine workers (parallel) or alternate the two per "
                            "frame (alternate); F11 returns to off")
    passes.add_argument("mode", choices=("status", "off", "serial", "parallel", "alternate"), default="status", nargs="?")
    passes.add_argument("--order", choices=("ticket", "free", "concurrent"),
                        help="parallel/alternate (required): ticket = one pass at a time in the original order; free = any order under one lock; "
                             "concurrent = passes at the same time, frame arenas and the device pool lock (M3c, clean .text only)")
    passes.add_argument("--executors", type=int, default=0, help="Executors including the main thread; 0 = engine workers + 1")
    passes.add_argument("--accept-foreign-hooks", action="store_true",
                        help="order=ticket only: run although foreign code patches are in the recording path")
    passes.add_argument("--report-only", action="store_true",
                        help="alternate: keep running when cross differs from baseline; status lists the differing keys")
    passes.add_argument("--proxy-check", action="store_true",
                        help="serial: hook the snowymoon proxy (plan B, research/snowymoon/multicore.md) and compare its "
                             "camera hand-over with the logged one in every frame; status parallel.proxy.shadow")
    rig = sub.add_parser("camera_rig", help="Place cameras in slots 0-8; +X right, +Y up, -Z forward")
    rig.add_argument("mode", choices=("status", "apply", "off"), default="status", nargs="?")
    rig.add_argument("--config", help="JSON containing views with slot, basis, position, quaternion_wxyz and FOVs")
    rig.add_argument("--rig-only", action="store_true", help="Apply without pass observation or GPU readback hooks")
    rig.add_argument("--frames", action="store_true", help="With --rig-only: also observe Present intervals")
    rig.add_argument("--duration", type=float, help="With apply: release the rig after this many seconds; default holds until Ctrl+C")
    preview = sub.add_parser("preview", help="Live camera mosaic; closes with Tier 0 restored (NumPy, Pillow, Tk)")
    preview.add_argument("--config", required=True)
    preview.add_argument("--hz", type=float, default=5.0)
    preview.add_argument("--duration", type=float, required=True, help="Automatically close after this many seconds")
    preview.add_argument("--snapshot", help="Save the last displayed mosaic to a new PNG on exit")
    preview.add_argument("--format", choices=("raw", "rgbd8"), default="raw")
    preview.add_argument("--color-gain", type=float, help="Fixed GPU gain; omitted: calibrate once from a raw bundle")
    stream = sub.add_parser("stream", help="Bounded native GPU ring status; start/stop require the bridge lease")
    stream.add_argument("action", choices=("start", "status", "stop"), default="status", nargs="?")
    stream.add_argument("--hz", type=float, default=10.0)
    stream.add_argument("--duration", type=float, help="Required for start; native stop deadline in seconds")
    stream.add_argument("--format", choices=("raw", "rgbd8", "raw+rgbd8"), default="rgbd8")
    stream.add_argument("--color-gain", type=float, default=1.0)
    reconstruct = sub.add_parser("reconstruct", help="Offline pass-camera point cloud from a saved DLL capture (NumPy)")
    reconstruct.add_argument("directory", help="Capture directory containing images.json")
    reconstruct.add_argument("--output", required=True, help="New NPZ file; existing files are not overwritten")
    reconstruct.add_argument("--depth-source", choices=("geometry", "attributes"), default="geometry")
    lidar = sub.add_parser("lidar", help="Offline ideal LiDAR beams from co-located bundle depth views")
    lidar.add_argument("directory", help="Bundle directory, .zip or .tar.zst capture")
    lidar.add_argument("--config", required=True, help="JSON beam pattern and camera sources")
    lidar.add_argument("--output", required=True, help="New NPZ with beams, source pixels, misses and world points")
    birdseye = sub.add_parser("birdseye", help="Fuse a saved same-frame RGB-D bundle into a world-axis top-down view")
    birdseye.add_argument("directory", help="Bundle directory, .zip or .tar.zst capture")
    birdseye.add_argument("--output", required=True, help="New PNG")
    birdseye.add_argument("--points", help="Optional new NPZ with world points, colors, sources and observation grid")
    birdseye.add_argument("--radius", type=float, default=40.0, help="Crop radius in game world units")
    birdseye.add_argument("--stride", type=int, default=1, help="Sample every Nth source pixel without resizing depth")
    boxes = sub.add_parser("project_boxes", help="Offline actor box projection and DSV occlusion comparison (NumPy)")
    boxes.add_argument("directory", help="Camera directory, or bundle directory/.zip/.tar.zst with --camera")
    boxes.add_argument("--camera", help="Select one camera from a bundle, e.g. mirror2")
    boxes.add_argument("--actor", type=lambda value: int(value, 0), help="Only this actor address, e.g. 0x1234")
    boxes.add_argument("--objects", help="JSON actor records; default: actor observations in the capture's vehicle metadata")
    boxes.add_argument("--pose", choices=("actor", "model"), default="actor",
                       help="actor: simulation pose; model: captured model transform with actor-box origin correction")
    boxes.add_argument("--output", required=True, help="New JSON file containing projected edges and depth counts")
    boxes.add_argument("--overlay", help="New PNG showing projected boxes on captured RGB")
    overlay = sub.add_parser("overlay", help="HUD trajectory decal (docs/24): show a world path file under a lease, "
                             "clear the shared path, status, or capture two drawn frames")
    overlay.add_argument("action", choices=("show", "clear", "status", "capture"), nargs="?",
                         help="Default: show with --file, otherwise status")
    overlay.add_argument("--file", help="World path JSON (frame_id world, points [[x, y], ...]), e.g. a map provider output")
    overlay.add_argument("--width", type=float, default=3.5, help="Ribbon width in m")
    overlay.add_argument("--alpha", type=float, default=0.22)
    overlay.add_argument("--duration", type=float, help="With show: release after this many seconds; default holds until Ctrl+C")
    overlay.add_argument("--detector", choices=("compiled_span", "backbuffer_usage"), default="compiled_span",
                         help="blit_to_target detection: (b) compiled span (default) or (a) DXGI back-buffer usage")
    overlay.add_argument("--z-tolerance", type=float, help="Road height tolerance in m (core default 1.0)")
    overlay.add_argument("--slope-deg", type=float, help="Road slope tolerance in degrees (core default 8)")
    overlay.add_argument("--out", help="With capture: absolute or relative directory; default the core log directory")
    overlay.add_argument("--png", action="store_true", help="With capture: also write PNGs (NumPy, Pillow)")
    press = sub.add_parser("press", help="In-game check of the game controls (loader 0.50.0, core 0.68.0): claims the bridge "
                           "lease (stop the launcher's relay first), arms a short driving session once the game window is in "
                           "front, presses each control in order, then disarms. Needs allow_drive and a drive profile in "
                           "ot_config.json. Steering is held at 0 (and the pedals at 0 with a pedal control) while armed")
    press.add_argument("controls", nargs="+", choices=CONTROL_NAMES + ("activate",))
    press.add_argument("--wait", type=float, default=15.0, help="Seconds to wait for the game window and the arm")
    press.add_argument("--gap", type=float, default=0.5, help="Seconds between presses (a press takes 0.2 s)")
    watch = sub.add_parser("watch", help="Print newest shared state as JSON lines; Ctrl+C closes the reader. "
                           "OT_State gives each frame to one reader: watch takes the reader lock and refuses to run "
                           "beside another Python reader; with the launcher's relay running, read its ROS topics instead")
    watch.add_argument("--hz", type=float, default=10.0)
    watch.add_argument("--duration", type=float, help="Stop after this many seconds")
    watch.add_argument("--output", help="New JSONL file; existing files are not overwritten")
    args = parser.parse_args()
    try:
        client = Client(timeout=args.timeout)
        if args.command == "reconstruct":
            from .reconstruction import save_reconstruction
            result = save_reconstruction(args.directory, args.output, args.depth_source)
        elif args.command == "lidar":
            from .lidar import save_lidar
            result = save_lidar(args.directory, args.config, args.output)
        elif args.command == "birdseye":
            from .birdseye import save_birdseye
            result = save_birdseye(args.directory, args.output, radius=args.radius, stride=args.stride, points=args.points)
        elif args.command == "preview":
            if not math.isfinite(args.hz) or args.hz <= 0:
                parser.error("--hz must be finite and positive")
            if args.duration is not None and (not math.isfinite(args.duration) or args.duration <= 0):
                parser.error("--duration must be finite and positive")
            from .preview import run_preview
            if args.color_gain is not None and (not math.isfinite(args.color_gain) or args.color_gain <= 0):
                parser.error("--color-gain must be finite and positive")
            result = run_preview(args.config, args.hz, args.duration, args.snapshot, args.format, args.color_gain)
        elif args.command == "project_boxes":
            from .projection import save_box_comparison
            result = save_box_comparison(args.directory, args.objects, args.output, pose_source=args.pose,
                                         camera=args.camera, overlay=args.overlay, actor=args.actor)
        elif args.command == "loader":
            client = LoaderClient(timeout=args.timeout)
            result = client.status() if args.action == "status" else client.control(args.action)
        elif args.command == "stream":
            if args.action == "start" and args.duration is None:
                parser.error("stream start requires --duration")
            options = dict(hz=args.hz, duration=args.duration, format=args.format, color_gain=args.color_gain) if args.action == "start" else {}
            result = client.request("stream", action=args.action, **options)
        elif args.command == "overlay":
            from . import overlay as hud
            action = args.action or ("show" if args.file else "status")
            if action == "show":
                if not args.file:
                    parser.error("overlay show requires --file")
                if not (math.isfinite(args.width) and 0 < args.width <= 16 and math.isfinite(args.alpha) and 0 <= args.alpha <= 1):
                    parser.error("--width must be in (0, 16] m and --alpha in [0, 1]")
                if args.duration is not None and (not math.isfinite(args.duration) or args.duration <= 0):
                    parser.error("--duration must be finite and positive")
                options = {"detector": args.detector}
                if args.z_tolerance is not None:
                    options["z_tolerance_m"] = args.z_tolerance
                if args.slope_deg is not None:
                    options["slope_deg"] = args.slope_deg
                print("HUD overlay held under a bridge lease; Ctrl+C releases it.", file=sys.stderr, flush=True)
                return hud.show(client, args.file, args.width, args.alpha, args.duration, options,
                                report=lambda text: print(text, flush=True))
            elif action == "clear":
                result = hud.clear()
            elif action == "capture":
                result = hud.capture(client, args.out, args.png)
            else:
                result = client.request("overlay", action="status")
        elif args.command == "watch":
            if not 0 < args.hz <= 240:
                parser.error("--hz must be in (0, 240]")
            if args.duration is not None and not args.duration > 0:
                parser.error("--duration must be positive")
            with ExitStack() as resources:
                reader = resources.enter_context(StateReader())
                output = resources.enter_context(open(args.output, "x", encoding="utf-8")) if args.output else sys.stdout
                deadline = time.monotonic() + args.duration if args.duration is not None else None
                while deadline is None or time.monotonic() < deadline:
                    value = reader.read_latest()
                    if value is not None:
                        print(json.dumps(value, ensure_ascii=False), file=output, flush=True)
                    time.sleep(1 / args.hz)
            return 0
        elif args.command == "job_target":
            if args.watch is None:
                result = client.request("job_target")
            else:
                if not 0 < args.hz <= 20:
                    parser.error("--hz must be in (0, 20]")
                return watch_job_target(client, args.watch or None, args.hz, args.out)
        elif args.command == "perf":
            from .perf import line, sample
            summary = sample(client, args.label, args.seconds, args.out, args.profile_hz, args.profile_depth)
            print(line(summary))
            profile = summary.get("main_profile") or {}
            if profile:
                ends = profile.get("stack_end") or {}
                print(f"  main thread {profile.get('thread_id')}: {profile.get('samples')} samples, "
                      f"pause {profile.get('suspend_us_mean', 0):.0f}/{profile.get('suspend_us_max', 0):.0f} us mean/max, "
                      f"{profile.get('stack_frames_mean', 0):.1f} frames, ends "
                      + " ".join(f"{k} {v}" for k, v in ends.items()) + (f", error {profile['error']}" if profile.get("error") else ""))
            for entry in profile.get("modules", [])[:8]:
                print(f"    {entry['share']:6.1%}  {entry['module']}")
            print(f"  game threads {summary.get('thread_count')}, busiest:")
            for thread in summary.get("threads", [])[:10]:
                main = " (main)" if thread["tid"] == summary.get("main_thread_id") else ""
                print(f"    {thread['cores']:5.2f} cores  {thread['tid']}{main} {thread['name']} {thread['start']}")
            return 0
        elif args.command == "passes_abab":
            from .perf import passes_abab
            if {args.a, args.b} & {"parallel", "alternate"} and not args.order:
                parser.error("parallel and alternate require --order ticket|free")
            passes_abab(client, args.prefix, args.pairs, args.seconds, args.settle, args.profile_hz, args.min_kmh, args.out,
                        report=lambda text: print(text, flush=True), a=args.a, b=args.b, order=args.order,
                        accept_foreign_hooks=args.accept_foreign_hooks)
            return 0
        elif args.command == "perf_table":
            from .perf import table
            print(table(args.files))
            return 0
        elif args.command == "hotspots":
            from .hotspots import report, tree
            if args.tree is not None:
                print(tree(args.files, args.tree))
                return 0
            focus = None
            if args.focus:
                image, plus, rva = args.focus.partition("+")
                try:
                    focus = (image.lower(), int(rva, 16))
                except ValueError:
                    plus = ""
                if not plus or not image:
                    parser.error("--focus takes <image>+<hex RVA>, e.g. eurotrucks2.exe+0x2B1A30")
            print(report(args.files, args.top, focus, args.folded))
            return 0
        elif args.command == "main_profile":
            if args.action == "stacks":
                if not args.out:
                    parser.error("main_profile stacks requires --out")
                from .perf import fetch_stacks
                status = client.request("main_profile")
                stacks = {"label": Path(args.out).name.removesuffix(".stacks.json"), "hz": status.get("hz"),
                          "elapsed_s": status.get("elapsed_s"), "fps": 0.0, **fetch_stacks(client)}
                Path(args.out).write_text(json.dumps(stacks, separators=(",", ":")), encoding="utf-8")
                print(f"{len(stacks['stacks'])} distinct stacks of {stacks['samples']} samples -> {args.out} "
                      "(no PresentMon frames: hotspots shows shares, not ms/frame)")
                return 0
            options = {"hz": args.hz, "seconds": args.seconds, "depth": args.depth} if args.action == "start" else {}
            if args.action == "start" and args.thread:
                options["thread_id"] = args.thread
            result = client.request("main_profile", action=args.action, **options)
        elif args.command == "read":
            result = client.read(args.field)
        elif args.command == "tier":
            result = client.tier(args.value)
        elif args.command == "render_probe":
            options = {} if args.mode == "status" else {"enabled": args.mode == "on"}
            if args.mode == "on":
                options.update(mode=args.hook_mode, frame_timing=args.frames)
            elif args.hook_mode != "observe" or args.frames:
                parser.error("--mode and --frames require render_probe on")
            if args.vehicles:
                if args.mode != "on":
                    parser.error("--vehicles requires render_probe on")
                options["vehicle_metadata"] = True
            result = client.request("render_probe", **options)
        elif args.command == "proxy_coexistence":
            if args.mode == "dump":
                if not args.out:
                    parser.error("proxy_coexistence dump requires --out")
                rows, offset = [], 0
                while True:
                    page = client.request("proxy_sensor_coexistence", rows=offset)
                    rows += page["rows"]
                    offset += len(page["rows"])
                    if not page["rows"] or offset >= page["total"]:
                        break
                fields = ["frame", "sensor", "cursor", "count", "record", "width", "height", "binds", "x", "y", "z", "last_x", "last_y", "last_z"]
                with open(args.out, "w", encoding="utf-8") as sink:
                    json.dump({"fields": fields, "rows": rows}, sink)
                result = {"rows": len(rows), "out": args.out}
            elif args.mode == "status":
                result = client.request("proxy_sensor_coexistence")
            else:
                result = client.request("proxy_sensor_coexistence", enabled=args.mode != "off", trace=args.mode == "trace")
        elif args.command == "parallel_passes":
            options = {} if args.mode == "status" else {"mode": args.mode}
            if args.mode in ("parallel", "alternate"):
                if not args.order:
                    parser.error("parallel and alternate require --order ticket|free")
                options.update(order=args.order, executors=args.executors, accept_foreign_hooks=args.accept_foreign_hooks)
                if args.report_only:
                    if args.mode != "alternate":
                        parser.error("--report-only applies to alternate")
                    options["report_only"] = True
            elif args.order or args.executors or args.accept_foreign_hooks or args.report_only:
                parser.error("--order, --executors and --accept-foreign-hooks apply to parallel and alternate")
            if args.proxy_check:
                if args.mode != "serial":
                    parser.error("--proxy-check applies to serial (concurrent order hooks the proxy by itself)")
                options["proxy_check"] = True
            result = client.request("parallel_passes", **options)
        elif args.command == "press":
            if not math.isfinite(args.wait) or args.wait <= 0 or not math.isfinite(args.gap) or args.gap < 0.25:
                parser.error("--wait must be positive and --gap at least 0.25 s")
            return press_controls(client, args.controls, args.wait, args.gap)
        elif args.command == "camera_rig":
            if (args.rig_only or args.frames) and args.mode != "apply":
                parser.error("--rig-only and --frames require camera_rig apply")
            if args.frames and not args.rig_only:
                parser.error("--frames requires --rig-only; capture mode already observes frames")
            if args.duration is not None and (args.mode != "apply" or not math.isfinite(args.duration) or args.duration <= 0):
                parser.error("--duration requires camera_rig apply and must be finite and positive")
            if args.mode == "apply":
                if not args.config:
                    parser.error("camera_rig apply requires --config")
                with open(args.config, encoding="utf-8") as source:
                    settings = json.load(source)
                from .rig_layout import resolve_layout
                settings = resolve_layout(settings, client)
                # The core keeps capture state only while a lease holder sends
                # heartbeats; releasing the lease drops back to Tier 0.
                owner = uuid.uuid4().hex
                def owned(command, **arguments):
                    return client.request(command, owner=owner, **arguments)
                owned("lease", action="claim")
                try:
                    owned("tier", value=1)
                    owned("render_probe", enabled=True, mode="rig" if args.rig_only else "observe", frame_timing=args.frames)
                    print(json.dumps(owned("camera_rig", **settings), ensure_ascii=False, indent=2), flush=True)
                    print("Rig held under a bridge lease; Ctrl+C releases it.", file=sys.stderr, flush=True)
                    deadline = None if args.duration is None else time.monotonic() + args.duration
                    while deadline is None or time.monotonic() < deadline:
                        time.sleep(1)
                        owned("lease", action="heartbeat")
                finally:
                    try:
                        owned("lease", action="release")
                    except Exception as error:
                        print(f"Lease release: {error}", file=sys.stderr)
                return 0
            else:
                result = client.request("camera_rig", **({"enabled": False} if args.mode == "off" else {}))
        else:
            result = client.request(args.command)
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return 0
    except KeyboardInterrupt:
        return 0
    except (OSError, RuntimeError, ValueError, KeyError, ImportError) as error:
        print(f"otpy: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
