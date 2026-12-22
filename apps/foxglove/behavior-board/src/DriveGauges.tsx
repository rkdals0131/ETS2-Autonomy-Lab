// The driver's two instruments: the speed with the target, set and posted speeds on one dial, and
// the steering wheel with the applied steering against the target and the driver's own stick.
import { PanelExtensionContext } from "@foxglove/extension";
import { ReactElement, ReactNode, useEffect, useLayoutEffect, useRef, useState } from "react";
import { createRoot } from "react-dom/client";

const VEHICLE = "/ets2/vehicle/state";
const POWERTRAIN = "/ets2/vehicle/powertrain";
const ASSIST = "/ets2/drive/assist";
const DRIVE = "/ets2/drive/state";
const STALE_MS = 1000;

type Fields = Record<string, unknown>;
type Latest = Record<string, { fields: Fields; at: number }>;
type Scheme = "light" | "dark";

const palettes = {
  light: { text: "#1d2127", muted: "#6b7480", track: "#d9dde2", background: "#ffffff", target: "#1565c0", limit: "#c0392b", driver: "#b26a00" },
  dark: { text: "#e6e9ed", muted: "#8b95a1", track: "#2c333b", background: "#15181c", target: "#5aa9ff", limit: "#ff6b5b", driver: "#f9a825" },
};

function useLatest(context: PanelExtensionContext, topics: string[]): { read: (topic: string, field: string) => number; scheme: Scheme } {
  const [latest, setLatest] = useState<Latest>({});
  const [scheme, setScheme] = useState<Scheme>("dark");
  const [now, setNow] = useState(Date.now());
  const [renderDone, setRenderDone] = useState<(() => void) | undefined>();
  const wanted = useRef(topics);

  useLayoutEffect(() => {
    context.onRender = (renderState, done) => {
      setRenderDone(() => done);
      if (renderState.colorScheme) {
        setScheme(renderState.colorScheme);
      }
      const at = Date.now();
      const next: Latest = {};
      for (const m of renderState.currentFrame ?? []) {
        next[m.topic] = { fields: m.message as Fields, at };
      }
      if (Object.keys(next).length > 0) {
        setLatest((old) => ({ ...old, ...next }));
        setNow(at);
      }
    };
    context.watch("currentFrame");
    context.watch("colorScheme");
    context.subscribe(wanted.current.map((topic) => ({ topic })));
  }, [context]);

  useEffect(() => {
    renderDone?.();
  }, [renderDone]);

  useEffect(() => {
    const timer = setInterval(() => {
      setNow(Date.now());
    }, 500);
    return () => {
      clearInterval(timer);
    };
  }, []);

  // A topic that stopped has no value, so the last speed never looks like the current one.
  const read = (topic: string, field: string) => {
    const entry = latest[topic];
    const value = entry && now - entry.at <= STALE_MS ? entry.fields[field] : undefined;
    return typeof value === "number" ? value : NaN;
  };
  return { read, scheme };
}

function polar(radius: number, degrees: number): [number, number] {
  const a = (degrees * Math.PI) / 180;
  return [radius * Math.sin(a), -radius * Math.cos(a)];
}

function arc(radius: number, from: number, to: number): string {
  const [x0, y0] = polar(radius, from);
  const [x1, y1] = polar(radius, to);
  return `M ${x0} ${y0} A ${radius} ${radius} 0 ${Math.abs(to - from) > 180 ? 1 : 0} ${to > from ? 1 : 0} ${x1} ${y1}`;
}

function Frame({ background, children }: { background: string; children: ReactNode }): ReactElement {
  return (
    <div style={{ height: "100%", background, fontFamily: "system-ui, sans-serif" }}>
      <svg viewBox="-100 -84 200 168" style={{ width: "100%", height: "100%", display: "block" }}>
        {children}
      </svg>
    </div>
  );
}

const TOP_KMH = 120;
const SWEEP = 120;
const kmh = (mps: number) => mps * 3.6;
const dial = (value: number) => -SWEEP + (2 * SWEEP * Math.min(Math.max(value, 0), TOP_KMH)) / TOP_KMH;
const whole = (value: number) => (Number.isFinite(value) ? String(Math.round(value)) : "–");

function SpeedGauge({ context }: { context: PanelExtensionContext }): ReactElement {
  const { read, scheme } = useLatest(context, [VEHICLE, POWERTRAIN, ASSIST]);
  const p = palettes[scheme];
  const speed = Math.abs(kmh(read(VEHICLE, "speed_mps")));
  const target = kmh(read(ASSIST, "target_speed_mps"));
  // The game reports 0 where no limit applies.
  const posted = kmh(read(POWERTRAIN, "speed_limit_mps"));
  const limit = posted > 0 ? posted : NaN;
  const over = speed > limit;
  const mark = (value: number, inner: number, outer: number, color: string) => {
    if (!Number.isFinite(value)) {
      return undefined;
    }
    const [x0, y0] = polar(inner, dial(value));
    const [x1, y1] = polar(outer, dial(value));
    return <line x1={x0} y1={y0} x2={x1} y2={y1} stroke={color} strokeWidth={4} strokeLinecap="round" />;
  };
  return (
    <Frame background={p.background}>
      <path d={arc(66, -SWEEP, SWEEP)} fill="none" stroke={p.track} strokeWidth={9} />
      {speed > 0.5 && <path d={arc(66, -SWEEP, dial(speed))} fill="none" stroke={over ? p.limit : p.text} strokeWidth={9} />}
      {[0, 20, 40, 60, 80, 100, 120].map((value) => {
        const [x, y] = polar(51, dial(value));
        return (
          <text key={value} x={x} y={y + 3} fontSize={8} textAnchor="middle" fill={p.muted}>
            {value}
          </text>
        );
      })}
      {mark(limit, 60, 78, p.limit)}
      {mark(target, 60, 78, p.target)}
      <text y={12} fontSize={42} fontWeight={600} textAnchor="middle" fill={p.text} style={{ fontVariantNumeric: "tabular-nums" }}>
        {whole(speed)}
      </text>
      <text y={26} fontSize={10} textAnchor="middle" fill={p.muted}>
        km/h
      </text>
      <text x={-34} y={66} fontSize={12} textAnchor="middle" fill={p.target}>
        목표 {whole(target)}
      </text>
      <text x={34} y={66} fontSize={12} textAnchor="middle" fill={p.limit}>
        제한 {whole(limit)}
      </text>
    </Frame>
  );
}

// Full steering turns the drawn wheel this far. The topics carry a share of the full lock, not an angle.
const WHEEL_DEG = 450;
const LCC = ["꺼짐", "조향 중", "운전자 조향", "차로 찾는 중"];
const DRIVER_STICK = 0.05;
const share = (value: number) => (Number.isFinite(value) ? `${value > 0 ? "좌 " : value < 0 ? "우 " : ""}${Math.abs(value * 100).toFixed(1)}%` : "–");

function SteeringWheel({ context }: { context: PanelExtensionContext }): ReactElement {
  const { read, scheme } = useLatest(context, [ASSIST, DRIVE]);
  const p = palettes[scheme];
  const applied = read(DRIVE, "steering_applied");
  const lcc = read(ASSIST, "lcc_state");
  const target = lcc === 1 ? read(ASSIST, "steering_target") : NaN;
  const stick = read(DRIVE, "steering_manual");
  const driver = lcc === 2 || Math.abs(stick) > DRIVER_STICK;
  // Positive steering is to the left, positive SVG angles are clockwise.
  const angle = Number.isFinite(applied) ? -applied * WHEEL_DEG : 0;
  const rim = driver ? p.driver : p.text;
  const [x0, y0] = polar(66, -target * WHEEL_DEG);
  const [x1, y1] = polar(76, -target * WHEEL_DEG);
  return (
    <Frame background={p.background}>
      <g transform="translate(0 -14)">
        <g transform={`rotate(${angle})`} opacity={Number.isFinite(applied) ? 1 : 0.35}>
          <circle r={55} fill="none" stroke={rim} strokeWidth={8} />
          <circle r={13} fill={rim} />
          <path d="M -51 0 H 51 M 0 0 V 51" stroke={rim} strokeWidth={7} />
          <line y1={-60} y2={-50} stroke={p.background} strokeWidth={4} />
        </g>
        {Number.isFinite(target) && <line x1={x0} y1={y0} x2={x1} y2={y1} stroke={p.target} strokeWidth={5} strokeLinecap="round" />}
      </g>
      <text x={-96} y={64} fontSize={11} fill={p.text}>
        적용 {share(applied)}
      </text>
      <text x={-96} y={79} fontSize={11} fill={p.target}>
        목표 {share(target)}
      </text>
      <text x={96} y={64} fontSize={11} textAnchor="end" fill={driver ? p.driver : p.muted}>
        {driver ? "운전자 개입" : (LCC[lcc] ?? "LCC 없음")}
      </text>
      <text x={96} y={79} fontSize={11} textAnchor="end" fill={driver ? p.driver : p.muted}>
        스틱 {share(stick)}
      </text>
    </Frame>
  );
}

function mount(context: PanelExtensionContext, panel: ReactElement): () => void {
  const root = createRoot(context.panelElement);
  root.render(panel);
  return () => {
    root.unmount();
  };
}

export const initSpeedGauge = (context: PanelExtensionContext): (() => void) => mount(context, <SpeedGauge context={context} />);
export const initSteeringWheel = (context: PanelExtensionContext): (() => void) => mount(context, <SteeringWheel context={context} />);
