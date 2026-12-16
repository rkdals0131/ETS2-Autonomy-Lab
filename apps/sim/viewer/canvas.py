"""Shared Qt drawing for the workbench, CLI viewer and video encoder."""
from math import degrees
from pathlib import Path
import sys

from PySide6.QtCore import QByteArray, QDataStream, QPointF, QRectF, Qt, QTimer
from PySide6.QtGui import QColor, QImage, QPainter, QPen, QPolygonF
from PySide6.QtWidgets import QApplication, QWidget

if __package__:
    from .frames import BOX, HEADER, SIZE, Stream
else:
    from frames import BOX, HEADER, SIZE, Stream


def decode(packet):
    t, speed, steer, lever, light, length, distance, count, vehicles = HEADER.unpack_from(packet)
    pos = HEADER.size + length
    name, policy = packet[HEADER.size:pos].decode().split('\n', 1)
    end = len(packet) - vehicles * BOX.size
    if count < 3 or pos > end:
        raise ValueError('Incomplete scene')
    stream = QDataStream(QByteArray(packet[pos:end]))
    stream.setByteOrder(QDataStream.LittleEndian)
    lines = []
    for _ in range(count):
        points, = SIZE.unpack_from(packet, pos)
        pos += SIZE.size + 16 * points
        if pos > end:
            raise ValueError('Incomplete polyline')
        line = QPolygonF()
        stream >> line
        lines.append(line)
    if pos != end or stream.status() != QDataStream.Ok:
        raise ValueError('Invalid frame')
    signal = {1:'황색', 2:'적색', 4:'적색·황색', 8:'녹색'}.get(light)
    status = f'{t:.1f} s     {speed*3.6:.1f} km/h     조향 {degrees(steer):.1f}°'
    if lever:
        status += '    ◀ 좌측' if lever < 0 else '    우측 ▶'
    if signal:
        status += f'    {signal} {distance:.0f} m'
    return name, policy, status, t, lines, list(BOX.iter_unpack(packet[end:]))


def pen(color, width, style=Qt.SolidLine):
    p = QPen(QColor(color), width, style)
    p.setCosmetic(True)
    return p


LANE = pen('#aab5ba', 1, Qt.DashLine)
PATHS = [pen('#425b7a', 2, Qt.DashLine), pen('#008560', 3), pen('#e45718', 3)]
BODY = pen('#253b47', 1.5)
FILLS = [QColor(c) for c in ('#bcc9d2', '#72d4ae', '#c1ebda')]
ARROW = QPolygonF([QPointF(-.18, -.31), QPointF(.30, 0), QPointF(-.18, .31)])


def draw(p, rect, frame):
    p.fillRect(rect, QColor('#f6f8fa'))
    if not frame:
        return
    name, policy, status, _, lines, boxes = frame
    width, height = rect.width(), rect.height()
    p.save()
    p.setClipRect(0, 68, width, height-68)
    scale = min(width/90, (height-68)/42)
    p.translate(width*.38, (height+68)/2)
    p.scale(scale, -scale)
    p.setPen(LANE)
    for line in lines[:-3]:
        p.drawPolyline(line)
    for style, line in zip(PATHS, lines[-3:]):
        p.setPen(style)
        p.drawPolyline(line)
    p.setRenderHint(QPainter.Antialiasing)
    p.setPen(BODY)
    for kind, x, y, angle, length, breadth in boxes:
        if x < -.38*width/scale-length or x > .62*width/scale+length or abs(y) > height/(2*scale)+length:
            continue
        p.save()
        p.translate(x, y)
        p.rotate(degrees(angle))
        p.scale(length, breadth)
        p.setBrush(FILLS[min(kind, 2)])
        p.drawRect(QRectF(-.5, -.5, 1, 1))
        if kind < 2:
            p.drawPolyline(ARROW)
        p.restore()
    p.restore()
    p.fillRect(0, 0, width, 68, QColor('#ffffff'))
    p.setPen(BODY)
    font = p.font()
    font.setPixelSize(16)
    font.setBold(True)
    p.setFont(font)
    metrics = p.fontMetrics()
    right = width - metrics.horizontalAdvance(status) - 18
    p.drawText(18, 25, metrics.elidedText(name, Qt.ElideMiddle, max(0, right-32)))
    p.drawText(right, 25, status)
    font.setPixelSize(14)
    font.setBold(False)
    p.setFont(font)
    p.drawText(18, 52, p.fontMetrics().elidedText(policy, Qt.ElideMiddle, width-320))
    for i, (style, label) in enumerate(zip(PATHS, ('목표 경로', '실제 주행', '계획 궤적'))):
        x = width-294+i*96
        p.setPen(style)
        p.drawLine(x, 47, x+22, 47)
        p.setPen(BODY)
        p.drawText(x+28, 52, label)


class Canvas(QWidget):
    frame = None

    def paintEvent(self, event):
        with QPainter(self) as painter:
            draw(painter, self.rect(), self.frame)

    def receive(self, stream):
        packet = stream.take()
        if packet:
            self.frame = decode(packet)
            self.update()

    def save(self, root):
        name, _, _, t, *_ = self.frame
        if not name or Path(name).name != name or name in ('.', '..'):
            raise ValueError('Invalid scene name')
        path = root/name/f'frame-{round(t*1000)}.png'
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
        if i in stills and not image.save(f'frame-{round(frame[3]*1000)}.png'):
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
