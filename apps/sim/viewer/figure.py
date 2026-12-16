"""Publish live frames or feed the shared Qt renderer losslessly for capture."""
import os
from pathlib import Path
import secrets
import shutil
import subprocess as sp
from time import monotonic, sleep

import numpy as np

from .frames import ADVANCE, BOX, HEADER, NEXT, PAUSE, RATE, READY, SIZE, SKIPPED, Stream


def ffmpeg_path():
    exe = shutil.which(os.environ.get("FFMPEG") or "ffmpeg")
    if not exe:
        raise FileNotFoundError("녹화하려면 ffmpeg를 PATH에 추가하거나 FFMPEG에 실행 파일의 전체 경로를 지정하세요.")
    return str(Path(exe).resolve())


def encode(label, t, v, steer, lever, light, distance, lines, boxes):
    parts = [HEADER.pack(t, v, steer, lever, light, len(label), distance, len(lines), len(boxes)), label]
    # Little-endian QDataStream polygons (point count followed by double pairs).
    for points in lines:
        parts.extend((SIZE.pack(len(points)), np.asarray(points, dtype='<f8').tobytes()))
    parts.extend(BOX.pack(*box) for box in boxes)
    return b''.join(parts)


class Figure:
    def __init__(self, stack, args):
        folder = Path(args.log).parent
        folder.mkdir(exist_ok=True, parents=True)
        self.model = Path(args.v3)
        self.policy = 'V3 hybrid' if args.v3_hybrid else 'V3 raw'
        self.speed = None if args.view_channel else args.view_speed
        self.reset(folder)
        self.capture = args.view == 'capture'
        python = Path(__file__).resolve().parents[3]/'.pixi/envs/default/python.exe'
        command = [python, Path(__file__).with_name('canvas.py')]
        if self.capture:
            sink = stack.enter_context(sp.Popen([
                ffmpeg_path(), '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'bgra',
                '-s', '1600x900', '-r', '10', '-i', '-', '-c:v', 'libx264', '-preset',
                'veryfast', '-threads', '3', '-crf', '15', '-pix_fmt', 'yuv420p',
                '-movflags', '+faststart', folder/'drive.mp4'], stdin=sp.PIPE, stdout=sp.DEVNULL))
            self.proc = stack.enter_context(sp.Popen(
                [*command, '--capture', *map(str, args.capture_frame)], cwd=folder,
                stdin=sp.PIPE, stdout=sink.stdin))
            sink.stdin.close()
            stack.callback(self.finish_video, sink)
        else:
            name = args.view_channel or secrets.token_hex(16)
            self.stream = Stream(name)
            stack.callback(self.stream.close)
            if not args.view_channel:
                stack.enter_context(sp.Popen([*command, name], cwd=folder.parent, stdin=sp.PIPE,
                                             stdout=sp.DEVNULL))

    def reset(self, folder):
        self.last = None
        self.label = f'{folder.name}\n{self.policy}   {"/".join(self.model.parts[-4:])}'.encode()

    def finish_video(self, sink):
        self.proc.stdin.close()
        if self.proc.wait() or sink.wait():
            raise RuntimeError("Video encoding failed")

    def show(self, t, *frame):
        packet = encode(self.label, t, *frame)
        if self.capture:
            self.proc.stdin.write(SIZE.pack(len(packet)) + packet)
            return True
        controls = self.stream.data
        while True:
            if controls[ADVANCE] == NEXT:
                controls[ADVANCE] = SKIPPED
                return False
            speed = self.speed if self.speed is not None else controls[RATE]
            if speed == PAUSE and self.speed is None:
                self.last = None
                sleep(.01)
                continue
            now = monotonic()
            due = self.due + (t-self.last)/speed if self.last is not None and speed else now
            if due <= now:
                self.last, self.due = t, max(due, now-.1)
                break
            sleep(min(.01, due-now))
        self.stream.publish(packet)
        controls[READY] = 1
        return True
