from pathlib import Path
import os
import shutil
import subprocess as sp
from queue import Queue, Full
from threading import Thread
from time import monotonic, sleep

import numpy as np


def ffmpeg_path():
    exe = shutil.which(os.environ.get("FFMPEG") or "ffmpeg")
    if not exe:
        raise FileNotFoundError("녹화하려면 ffmpeg를 PATH에 추가하거나 FFMPEG에 실행 파일의 전체 경로를 지정하세요.")
    return str(Path(exe).resolve())


class Figure:
    """Latest-frame GUI or lossless frame delivery to a video encoder."""

    def __init__(self, stack, folder, speed, capture, fps, stills):
        folder.mkdir(exist_ok=True, parents=True)
        self.speed = speed
        self.reset(folder)
        self.capture = capture
        command = [Path(__file__).with_name("figure.exe"), folder.name.partition("__")[0]]
        sink = None
        if capture:
            command.extend(["--capture", *map(str, stills)])
            ffmpeg = ffmpeg_path()
            sink = stack.enter_context(sp.Popen([
                ffmpeg, "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "bgra",
                "-s", "1600x900", "-r", str(fps), "-i", "-", "-c:v", "libx264", "-preset",
                "veryfast", "-threads", "3", "-crf", "15", "-pix_fmt", "yuv420p",
                "-movflags", "+faststart", folder/"drive.mp4"], stdin=sp.PIPE, stdout=sp.DEVNULL))
        self.proc = stack.enter_context(sp.Popen(command, stdin=sp.PIPE, cwd=folder if capture else folder.parent,
            stdout=sink.stdin if sink else sp.DEVNULL))
        if sink:
            sink.stdin.close()
            stack.callback(self.finish_video, sink)
        else:
            self.pending = Queue(maxsize=1)
            self.worker = Thread(target=self.draw)
            self.worker.start()
            stack.callback(self.close)

    def reset(self, folder):
        self.start = None
        self.scene = folder.name

    def finish_video(self, sink):
        self.proc.stdin.close()
        if self.proc.wait() or sink.wait():
            raise RuntimeError("Video encoding failed")

    def draw(self):
        while True:
            frame = self.pending.get()
            if frame is None:
                return
            try:
                self.send(*frame)
            except BrokenPipeError:
                return

    def close(self):
        while self.worker.is_alive():
            try:
                self.pending.put(None, timeout=.1)
                break
            except Full:
                pass
        self.worker.join()

    def show(self, t, *frame):
        if self.capture:
            self.send(None, t, *frame)
        elif self.worker.is_alive():
            if self.speed > 0:
                if self.start is None:
                    self.start = monotonic()-t/self.speed
                sleep(max(0, self.start+t/self.speed-monotonic()))
            try:
                self.pending.put_nowait((self.scene,t,*frame))
            except Full:
                pass

    def send(self, scene, t, v, steer, lines, boxes):
        row = [t, v, steer, len(lines), len(boxes)]
        for kind, pts in lines:
            row.extend((kind, len(pts)))
            row.extend(np.asarray(pts).round(4).ravel().tolist())
        for box in boxes:
            row.extend(box)
        # The GUI may skip frames. Each frame identifies its own scene, including at a transition.
        prefix = scene+"\t" if scene else ""
        self.proc.stdin.write((prefix+" ".join(map(str,row))+"\n").encode())
        self.proc.stdin.flush()
