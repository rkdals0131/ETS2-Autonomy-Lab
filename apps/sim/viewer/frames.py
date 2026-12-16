"""One producer, one Qt reader. Only capture needs every frame."""
import _winapi
import mmap
from struct import Struct

SIZE = Struct('<I')
HEADER = Struct('<dddiiidII')
BOX = Struct('<i5f')
# The first three bytes hold speed, skip and first-frame state. The auto-reset event protects
# the length and payload while copying, never while painting or inferring.
RATE, ADVANCE, READY = range(3)
PAUSE = 255
NEXT, SKIPPED = 1, 2


class Stream:
    def __init__(self, name):
        self.data = mmap.mmap(-1, 4 << 20, tagname=name)
        self.lock = _winapi.CreateEventW(0, False, True, name+'-lock')

    def close(self):
        self.data.close()
        _winapi.CloseHandle(self.lock)

    def publish(self, packet):
        if len(packet) > len(self.data)-8:
            raise ValueError('Frame exceeds shared buffer')
        if _winapi.WaitForSingleObject(self.lock, 0) == 0:
            try:
                self.data[8:8+len(packet)] = packet
                SIZE.pack_into(self.data, 4, len(packet))
            finally:
                _winapi.SetEvent(self.lock)

    def take(self):
        if _winapi.WaitForSingleObject(self.lock, 0) == 0:
            try:
                size, = SIZE.unpack_from(self.data, 4)
                if size:
                    SIZE.pack_into(self.data, 4, 0)
                    return self.data[8:8+size]
            finally:
                _winapi.SetEvent(self.lock)
