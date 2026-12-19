"""Shared Qt drawing for the workbench, CLI viewer and video encoder."""

from math import degrees
import json
from pathlib import Path
from base64 import b64decode
import sys

from PySide6.QtCore import Signal, QRect, QByteArray, QDataStream, QPointF, QRectF, Qt, QTimer
from PySide6.QtGui import QPainterPath, QColor, QImage, QPainter, QPen, QPolygonF
from PySide6.QtWidgets import QApplication, QWidget

if __package__:
    from .frames import BOX, HEADER, SIZE, Stream
else:
    from frames import BOX, HEADER, SIZE, Stream


WHEEL_RAD_PER_UNIT = .707  # TruckPlant.wheel_per_unit for archived city drives


class Scene(tuple):
    """Preserve six-value CLI unpacking and timestamp indexing."""


def decode(packet):
    t, speed, steer, lever, light, length, distance, count, vehicles = HEADER.unpack_from(packet)
    pos = HEADER.size + length
    name, policy = packet[HEADER.size : pos].decode().split('\n', 1)
    policy, _, extra = policy.partition('\n')
    end = len(packet) - vehicles * BOX.size
    if count < 3 or pos > end:
        raise ValueError('Incomplete scene')
    stream = QDataStream(QByteArray(packet[pos:end]))
    stream.setByteOrder(QDataStream.LittleEndian)
    lines = []
    for _ in range(count):
        (points,) = SIZE.unpack_from(packet, pos)
        pos += SIZE.size + 16 * points
        if pos > end:
            raise ValueError('Incomplete polyline')
        line = QPolygonF()
        stream >> line
        lines.append(line)
    if pos != end or stream.status() != QDataStream.Ok:
        raise ValueError('Invalid frame')
    signal = {1: '황색', 2: '적색', 4: '적색·황색', 8: '녹색'}.get(light)
    status = f'{t:.1f} s     {speed * 3.6:.1f} km/h     조향 {degrees(steer):.1f}°'
    if lever:
        status += '    ◀ 좌측' if lever < 0 else '    우측 ▶'
    if signal:
        status += f'    {signal} {distance:.0f} m'
    scene = Scene((name, policy, status, t, lines, list(BOX.iter_unpack(packet[end:]))))
    scene.gauges = json.loads(extra) if extra else {}
    scene.gauges.update(wheel_rad=steer, applied=steer / WHEEL_RAD_PER_UNIT, lever=lever)
    return scene


def pen(color, width, style=Qt.SolidLine):
    p = QPen(QColor(color), width, style)
    p.setCosmetic(True)
    return p


LANE = pen('#aab5ba', 1, Qt.DashLine)
PATHS = [pen('#425b7a', 2, Qt.DashLine), pen('#008560', 3), pen('#e45718', 3)]
BODY = pen('#253b47', 1.5)
FILLS = [QColor(c) for c in ('#bcc9d2', '#72d4ae', '#c1ebda')]
ARROW = QPolygonF([QPointF(-0.18, -0.31), QPointF(0.30, 0), QPointF(-0.18, 0.31)])


REASONS = ('접촉', '도로', '신호', '속도')
INK = ('#c03958', '#9752c5', '#e47711', '#3972dd')
LAYERS = ('후보', '교통 예측', '관련 차량', '경계', '목표 경로', '정지선·신호', '차체', '계기판')


def reason(mask):
    return '·'.join(s for i, s in enumerate(REASONS) if mask & (1 << i)) or '통과'


def polygons(rows):
    # 한 장면의 모든 선을 같은 스트림에서 읽는다. 점 개수는 실제 바이트 수에서 얻는다.
    parts = []
    for encoded in rows:
        data = b64decode(encoded)
        if len(data) % 8:
            raise ValueError("좌표 배열이 잘렸습니다.")
        parts.extend((SIZE.pack(len(data) // 8), data))
    stream = QDataStream(QByteArray(b''.join(parts)))
    stream.setFloatingPointPrecision(QDataStream.SinglePrecision)
    stream.setByteOrder(QDataStream.LittleEndian)
    result = []
    for _ in rows:
        line = QPolygonF()
        stream >> line
        result.append(line)
    return result


def stroke(p, poly):
    if p.pen().widthF() <= 1:
        p.drawPolyline(poly)
        return
    path = QPainterPath()
    path.addPolygon(poly)
    p.strokePath(path, p.pen())


def prepare(f):
    """같은 화면을 다시 그릴 때 폴리라인을 재조립하지 않는다."""
    if 'geometry' not in f:
        history = QPolygonF([QPointF(x, y) for x, y in f.get('history', [])])
        lines, paths, modes = f.get('lines', []), f.get('paths', []), f.get('futures', [])
        coords = polygons([*lines, *paths, *(xy for _, xy in modes), f.get('selected', '')])
        n, m = len(lines), len(lines) + len(paths)
        predictions = [(p, xy) for (p, _), xy in zip(modes, coords[m:-1])]
        f['geometry'] = coords[:n], coords[n:m], predictions, coords[-1], history
    return f


def dashboard(p, f, width, height, compact):
    """Screen coordinates. Positive applied steering increases truck yaw (left)."""
    mini = compact or width < 560 or height < 370
    w, h = (166, 92) if mini else (324, 136)
    bottom = 8 if mini or not f.get('paths') or width <= 700 else 38
    scale = min(1., width * (.55 if mini else .52) / w, (height - bottom - 82) / (2*h))
    if scale <= 0:
        return
    p.save()
    p.setRenderHint(QPainter.Antialiasing)
    p.translate(width - w*scale - 10, height - bottom - h*scale)
    p.scale(scale, scale)
    p.setPen(Qt.NoPen)
    p.setBrush(QColor(16, 34, 49, 232))
    p.drawRoundedRect(QRectF(0, 0, w, h), 12, 12)
    white, muted, track = '#f1f7fb', '#a8bfcd', '#405668'
    cyan, amber = '#49e2ed', '#ffc459'

    def label(x, y, span, text, color=white, size=12):
        font = p.font()
        font.setPixelSize(size)
        font.setBold(True)
        p.setFont(font)
        p.setPen(QColor(color))
        p.drawText(QRectF(x, y, span, 18), Qt.AlignCenter, text)

    applied = f.get('applied')
    wheel = f.get('wheel_rad')
    if wheel is None and applied is not None:
        wheel = applied * WHEEL_RAD_PER_UNIT
    cmd = f.get('cmd_steer')
    p.save()
    p.translate(43 if mini else 63, 45 if mini else 61)
    if mini:
        p.scale(.66, .66)
    p.setBrush(Qt.NoBrush)
    ring = QRectF(-46, -46, 92, 92)
    p.setPen(QPen(QColor(track), 4))
    p.drawArc(ring, -45*16, 270*16)
    if applied is not None:
        # The outer arc stays unambiguous over more than one rim revolution.
        p.setPen(QPen(QColor(cyan), 4))
        p.drawArc(ring, 90*16, round(135*16*applied))
        p.save()
        p.rotate(-450*applied)
        p.setPen(QPen(QColor(white), 6))
        p.drawEllipse(QPointF(), 36, 36)
        for x, y in ((-35, -6), (35, -6), (0, 35)):
            p.drawLine(0, 0, x, y)
        p.fillRect(-4, -41, 8, 11, QColor(cyan))
        p.setBrush(QColor(track))
        p.setPen(QPen(QColor(white), 3))
        p.drawEllipse(QPointF(), 11, 11)
        p.restore()
    else:
        label(-20, -9, 40, '—')
    if cmd is not None:
        p.save()
        p.rotate(-135*cmd)
        p.fillRect(-2, -54, 4, 13, QColor(amber))
        p.restore()
    lever = f.get('lever') or 0
    for sign in (-1, 1):
        p.save()
        p.scale(sign, 1)
        p.setBrush(QColor('#74f495' if sign*lever > 0 else track))
        p.setPen(Qt.NoPen)
        p.drawPolygon(QPolygonF([QPointF(x, y) for x,y in
                                 [(39,-46),(49,-46),(49,-51),(59,-43),(49,-35),(49,-40),(39,-40)]]))
        p.restore()
    p.restore()
    if not mini:
        value = '—' if applied is None else f'{applied:+.3f}'
        angle = '—' if wheel is None else f'{degrees(wheel):+.1f}°'
        label(0, 109, 126, value+'   '+angle)
    for j, (key, title, color) in enumerate((('brake','제동','#ff7866'), ('throttle','가속','#54db97'))):
        x = (88+23*j) if mini else (131+38*j)
        bh, bw = (48, 14) if mini else (76, 22)
        y = 11 if mini else 27
        v = f.get(key)
        p.fillRect(x, y, bw, bh, QColor(track))
        if v is not None:
            fill = round(bh*min(1., max(0., v)))
            p.fillRect(x, y+bh-fill, bw, fill, QColor(color))
        else:
            label(x-3, y+bh/2-9, bw+6, '—', muted)
        if mini:
            p.fillRect(x, y+bh+1, bw, 2, QColor(color))
        else:
            label(x-8, 5, 38, title, color)
            label(x-8, 108, 38, '—' if v is None else f'{v:.0%}')
    gear = f.get('gear')
    x = 133 if mini else 214
    p.fillRect(x, 10, 26, 23, QColor(track))
    label(x, 12, 26, '—' if gear is None else f'{gear:g}')
    if not mini:
        label(244, 12, 72, '가속 m/s²', muted)
    for j, (key, title, color) in enumerate((('cmd_accel','요청',amber), ('a','실제',cyan))):
        v = f.get(key)
        y = (67+11*j) if mini else (64+40*j)
        if not mini:
            label(210, y-22, 35, title, color)
            label(254, y-22, 56, '—' if v is None else f'{v:+.2f}')
        x, r = (123, 35) if mini else (262, 48)
        p.fillRect(x-r, y, 2*r, 6, QColor(track))
        if v is not None:
            dx = round(r*max(-1., min(1., v/4)))
            p.fillRect(x+min(dx, 0), y, abs(dx), 6, QColor(color))
            p.fillRect(x, y-2, 1, 10, QColor(white))
    p.restore()


def draw(p, rect, frame, layers=LAYERS, compact=False, highlight=-1):
    p.fillRect(0, 0, rect.width(), rect.height(), QColor('#eff3f7'))
    if not frame:
        return
    if isinstance(frame, tuple):
        name, policy, status, t, lines, boxes = frame
        f = dict(
            **getattr(frame, "gauges", {}),
            name=name,
            policy=policy,
            t=t,
            status=status,
            boxes=boxes,
            geometry=(lines, [], [], lines[-1], lines[-2]),
        )
    else:
        f = prepare(frame)
    lines, paths, modes, selected, history = f['geometry']
    old = 'status' in f
    width, height = rect.width(), rect.height()
    top = 45 if compact else 82
    p.save()
    p.setClipRect(0, top, width, height - top)
    scale = min(width / 112, (height - top) / 49)
    p.translate(width * 0.24, (height + top) * 0.5)
    p.scale(scale, -scale)
    p.setRenderHint(QPainter.Antialiasing, False)
    if old:
        p.setPen(LANE)
        for line in lines[:-3]:
            stroke(p, line)
    elif lines and '경계' in layers:
        p.setPen(pen('#8293a6', 1))
        p.setBrush(QColor('#dce3ec'))
        road = QPainterPath()
        road.addPolygon(lines[1])
        other = QPainterPath()
        other.addPolygon(lines[2])
        road.connectPath(other.toReversed())
        road.closeSubpath()
        p.drawPath(road)
        p.setBrush(Qt.NoBrush)
        p.setPen(LANE)
        stroke(p, lines[0])
    if lines and '목표 경로' in layers:
        p.setPen(LANE if compact else PATHS[0])
        stroke(p, lines[-3] if old else lines[0])
    if '정지선·신호' in layers:
        for x, y, state in f.get('lights', []):
            p.setPen(pen('#ffffff', 2))
            p.setBrush(QColor({8: '#03a279', 2: '#dc2345', 1: '#e29416', 4: '#e29416'}.get(state, '#637387')))
            p.drawEllipse(QPointF(x, y), 0.95, 0.95)
        d = f.get('stop', -1)
        if 0 <= d < 95:
            pos = round(d) + 30
            if lines and not old and pos + 1 < len(lines[0]):
                q = lines[0][pos]
                delta = lines[0][pos + 1] - q
                side = QPointF(-delta.y(), delta.x()) * 2.5
                p.setPen(pen('#d04a39', 3))
                p.drawLine(q - side, q + side)
    if '교통 예측' in layers:
        for prob, line in modes:
            color = QColor('#007d9a')
            color.setAlphaF(0.14 + 0.83 * prob)
            p.setPen(pen(color, 1, Qt.DashLine))
            stroke(p, line)
    if '후보' in layers:
        for i, line in enumerate(paths):
            mask = f['masks'][i]
            color = QColor(INK[(mask & -mask).bit_length() - 1] if mask else '#5266ae')
            score = min(1.0, max(0.0, f['scores'][i]))
            color.setAlphaF(0.34 + 0.65 * score)
            p.setPen(pen(color, 1 if compact or score < 0.75 else 1.5))
            stroke(p, line)
        if 0 <= highlight < len(paths):
            p.setPen(pen('#111c37', 4, Qt.DotLine))
            stroke(p, paths[highlight])
    p.setPen(PATHS[1])
    stroke(p, history)
    p.setRenderHint(QPainter.Antialiasing, not compact)
    p.setPen(pen('#eb561e' if old else '#00836e', 2 if compact else 3.3))
    stroke(p, selected)
    warning = f.get('edge', 0) > 0.05
    p.setRenderHint(QPainter.Antialiasing, not compact)
    for kind, x, y, angle, length, breadth, *key in reversed(f.get('boxes', [])):
        if not length or not breadth or (kind and '차체' not in layers):
            continue
        relevant = key and key[0] in f.get('relevant', []) and '관련 차량' in layers
        p.save()
        p.translate(x, y)
        p.rotate(degrees(angle))
        p.scale(length, breadth)
        p.setPen(pen('#bb2d48', 2.5) if warning and kind else pen('#017b9b', 2.4) if relevant else BODY)
        p.setBrush(
            QColor('#ffb4b6') if warning and kind else QColor('#83d4ee') if relevant else FILLS[min(kind, 2)]
        )
        p.drawRect(QRectF(-0.5, -0.5, 1, 1))
        if kind < 2 and not compact:
            stroke(p, ARROW)
        p.restore()
    if f.get('legacy'):
        p.setPen(BODY)
        p.setBrush(QColor('#10a28a'))
        p.drawPolygon(QPolygonF([QPointF(2, 0), QPointF(-1, 1), QPointF(-1, -1)]))
    p.restore()
    p.fillRect(0, 0, width, top, QColor('#ffffff'))
    p.setPen(BODY)
    font = p.font()
    font.setPixelSize(12 if compact else 14)
    font.setBold(True)
    p.setFont(font)
    if '계기판' in layers:
        dashboard(p, f, width, height, compact)
    if old:
        p.setPen(BODY)
        p.drawText(14, 24, f['name'] + '   ' + f['status'])
        p.drawText(14, 52, f['policy'] + '     목표 경로  /  실제 주행  /  계획 궤적')
        return
    badges = ' '.join(
        label for k, label in [('collisions', '충돌'), ('red', '적색'), ('emergencies', '긴급')] if f.get(k)
    )
    if warning:
        badges += ' 경계'
    if f.get('zero') or f.get('choice') == -1:
        badges += ' 전부 탈락'
    p.setPen(QColor('#bb2348'))
    text = p.fontMetrics()
    x = width - 10 - text.horizontalAdvance(badges)
    p.drawText(x, 18, badges)
    p.setPen(BODY)
    city = f.get('city', '')
    label = city + '  ' + f['name'] if city and city not in f['name'] else f['name']
    p.drawText(10, 18, text.elidedText(label, Qt.ElideMiddle, max(1, x - 18)))
    status = f.get('end') or f"{f['distance']:.0f} m"
    if not f.get("end") and f.get("duration"):
        status += f"  시간 {min(100, 100 * f['t'] / f['duration']):.0f}%"
    p.drawText(10, 37, f"{f['t']:.2f}s   {3.6 * f['v']:.1f} km/h   {status}   {f.get('policy', '')}")
    if '계기판' in layers:
        length = round(10 * scale)
        p.setPen(BODY)
        p.drawLine(14, height - 18, 14 + length, height - 18)
        p.drawLine(14, height - 23, 14, height - 18)
        p.drawLine(14 + length, height - 23, 14 + length, height - 18)
        p.drawText(16, height - 26, '10 m')
    if not compact and '계기판' in layers:
        font.setBold(False)
        font.setPixelSize(12)
        p.setFont(font)
        if paths and width > 700:
            legend = [('#00836e', '선택'), ('#007d9a', '교통 예측'), *zip(INK, REASONS)]
            for j, (color, label) in enumerate(legend):
                x = width - 475 + 76 * j
                p.fillRect(x, height - 25, 10, 10, QColor(color))
                p.setPen(BODY)
                p.drawText(x + 14, height - 16, label)

        def value(key):
            return f"{f[key]:.2f}" if f.get(key) is not None else '—'

        p.drawText(10, 56, f"저크 {value('jerk')} m/s³")
        p.setPen(QColor('#b62343') if warning else BODY)
        p.drawText(
            10,
            74,
            f"경계 초과 {value('edge')} m    선택 {f.get('choice', '—')}    레버 {f.get('lever', 0)}    정지점 "
            + (f"{f['stop']:.1f} m" if f.get('stop', -1) >= 0 else '—')
            + ('    저장 표본' if f.get('legacy') else ''),
        )


class Canvas(QWidget):
    frame = None
    focus = -1
    layers = LAYERS
    highlight = -1
    visible = slice(None)
    clicked = Signal(int)

    def cells(self):
        if not self.frame:
            return
        rows = self.frame if isinstance(self.frame, list) else [self.frame]
        if self.focus >= 0:
            rows = [rows[self.focus]]
        else:
            rows = rows[self.visible]
        cols = 4 if len(rows) > 4 else 2 if len(rows) > 1 else 1
        w, h = self.width() // cols, self.height() // ((len(rows) + cols - 1) // cols)
        for i, f in enumerate(rows):
            slot = self.focus if self.focus >= 0 else i + (self.visible.start or 0)
            yield slot, f, QRect(i % cols * w, i // cols * h, w - 1, h - 1)

    def mousePressEvent(self, event):
        if self.focus < 0:
            for i, _, rect in self.cells():
                if rect.contains(event.position().toPoint()):
                    self.clicked.emit(i)
                    break

    def paintEvent(self, event):
        with QPainter(self) as painter:
            for _, f, rect in self.cells():
                painter.save()
                painter.translate(rect.topLeft())
                painter.setClipRect(0, 0, rect.width(), rect.height())
                draw(
                    painter,
                    rect,
                    f,
                    self.layers,
                    rect.width() < self.width() * 0.51 and len(self.frame) > 2,
                    self.highlight,
                )
                painter.restore()

    def receive(self, stream):
        packet = stream.take()
        if packet:
            self.frame = decode(packet)
            self.update()

    def save(self, root):
        name, _, _, t, *_ = self.frame
        if not name or Path(name).name != name or name in ('.', '..'):
            raise ValueError('Invalid scene name')
        path = root / name / f'frame-{round(t * 1000)}.png'
        if not self.grab().save(str(path)):
            raise OSError(path)
        return path


def capture(stills):
    image = QImage(1600, 900, QImage.Format_RGB32)
    i = 0
    while size := sys.stdin.buffer.read(SIZE.size):
        frame = decode(sys.stdin.buffer.read(SIZE.unpack(size)[0]))
        with QPainter(image) as painter:
            draw(painter, image.rect(), frame)
        if i in stills and not image.save(f'frame-{round(frame[3] * 1000)}.png'):
            raise OSError('PNG write failed')
        sys.stdout.buffer.write(image.constBits())
        i += 1


if __name__ == '__main__':
    app = QApplication(sys.argv)
    if sys.argv[1] == '--capture':
        capture(set(map(int, sys.argv[2:])))
    else:
        import _winapi
        import msvcrt
        from PySide6.QtGui import QShortcut

        window = Canvas()
        window.resize(1120, 670)
        window.setWindowTitle('sim_city')
        QShortcut('S', window, activated=lambda: window.frame and window.save(Path.cwd()))
        stream = Stream(sys.argv[1])
        parent = msvcrt.get_osfhandle(sys.stdin.fileno())

        def refresh():
            # Closing the policy's stdin pipe also closes its CLI window.
            try:
                _winapi.PeekNamedPipe(parent, 0)
            except BrokenPipeError:
                app.quit()
                return
            window.receive(stream)

        timer = QTimer(interval=16)
        timer.timeout.connect(refresh)
        timer.start()
        window.show()
        app.exec()
        stream.close()
