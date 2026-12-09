"""Read the head camera's side-by-side frame through V4L2 or a live video feed."""

from dataclasses import dataclass
from pathlib import Path
import struct
import subprocess
from threading import Event, Thread
import time

import cv2
import numpy as np


DEVICE = "/dev/HeadStereoRGB"
SIZE = (2560, 960)
FRAME_BYTES = SIZE[0] * SIZE[1] * 2
FRAME_HEADER = struct.Struct("!Q")

# EX001 already has the camera open in teleoperation. Its V4L2 capture buffers
# can be sampled without dequeuing buffers or stopping that service.
TELEOPERATION_READER = r"""
import os
from pathlib import Path
import re
import struct
import subprocess
import sys
import time

device = Path('/dev/HeadStereoRGB').resolve(strict=True)
size = 2560 * 960 * 2
device_name = str(device)
mode = subprocess.check_output(
    ['v4l2-ctl', '-d', device_name, '--get-fmt-video'], text=True, timeout=3
)
if not re.search(r'Width/Height\s*:\s*2560/960\b', mode) or not re.search(
    r"Pixel Format\s*:\s*'YUYV'", mode
):
    sys.exit('Unexpected EX001 stereo format (expected 2560x960 YUYV)')
processes = []
for process in Path('/proc').glob('[0-9]*'):
    try:
        if (process / 'comm').read_text().strip() != 'teleoperation':
            continue
        addresses = []
        for line in (process / 'maps').read_text().splitlines():
            if not line.endswith(' ' + device_name):
                continue
            start, end = (int(x, 16) for x in line.split()[0].split('-'))
            if end - start == size:
                addresses.append(start)
        if addresses:
            processes.append((process, addresses))
    except (FileNotFoundError, ProcessLookupError):
        continue

if len(processes) != 1:
    sys.exit('No unique EX001 teleoperation camera buffer (expected 2560x960 YUYV)')

process, addresses = processes[0]
probe_offset = size // 2
fd = os.open(process / 'mem', os.O_RDONLY)
try:
    output = sys.stdout.buffer
    while True:
        old = {address: os.pread(fd, 512, address + probe_offset) for address in addresses}
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            time.sleep(0.008)
            changed_at = time.monotonic_ns()
            for address in addresses:
                probe = os.pread(fd, 512, address + probe_offset)
                if probe == old[address] or not any(probe):
                    continue
                old[address] = probe
                frame = os.pread(fd, size, address)
                if (len(frame) != size or frame[probe_offset:probe_offset + 512] != probe
                        or frame != os.pread(fd, size, address)):
                    continue
                output.write(struct.pack('!Q', changed_at))
                output.write(frame)
                output.flush()
                break
            else:
                continue
            break
        else:
            sys.exit('No fresh frames from EX001 head stereo capture buffers')
        time.sleep(0.10)
except BrokenPipeError:
    pass
finally:
    os.close(fd)
"""


@dataclass(frozen=True)
class Frame:
    image: np.ndarray
    captured_at: float


class StereoCapture:
    def __init__(self, source, size=SIZE):
        self.source = source
        self.size = size
        self.latest = None
        self.backend = None
        self.error = None
        self._stop = Event()
        self._process = None
        self._thread = Thread(target=self._run, name="head-stereo", daemon=True)

    def __enter__(self):
        self._thread.start()
        return self

    def __exit__(self, *exc):
        self._stop.set()
        process = self._process
        if process is not None and process.poll() is None:
            process.terminate()
        self._thread.join(timeout=3)

    def _run(self):
        try:
            if self.source == "auto":
                if Path(DEVICE).exists() and self._video(DEVICE):
                    return
                self._teleoperation()
            elif self.source == "teleoperation":
                self._teleoperation()
            elif not self._video(self.source):
                raise RuntimeError(f"Cannot read stereo frames from {self.source}")
        except (cv2.error, OSError, RuntimeError) as exc:
            self.error = str(exc)

    def _accept(self, image, stamp):
        if (image.shape[1], image.shape[0]) != self.size:
            raise RuntimeError(
                f"Stereo frame is {image.shape[1]}x{image.shape[0]}, "
                f"expected {self.size[0]}x{self.size[1]} side by side"
            )
        self.latest = Frame(image, stamp)

    def _video(self, source):
        device = source.startswith("/dev/")
        if device:
            capture = cv2.VideoCapture(source, cv2.CAP_V4L2)
        else:
            capture = cv2.VideoCapture(
                source, cv2.CAP_FFMPEG,
                [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 3000, cv2.CAP_PROP_READ_TIMEOUT_MSEC, 3000],
            )
        try:
            if not capture.isOpened():
                return False
            if device:
                capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))
                capture.set(cv2.CAP_PROP_FRAME_WIDTH, self.size[0])
                capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self.size[1])
                capture.set(cv2.CAP_PROP_FPS, 45)
                capture.set(cv2.CAP_PROP_BUFFERSIZE, 2)
            while not self._stop.is_set():
                ok, image = capture.read()
                if not ok:
                    return False
                stamp = time.monotonic()
                if device:
                    driver_stamp = capture.get(cv2.CAP_PROP_POS_MSEC) / 1000
                    if 0 <= stamp - driver_stamp < 0.25:
                        stamp = driver_stamp
                self.backend = "V4L2" if device else "video stream"
                self._accept(image, stamp)
            return True
        finally:
            capture.release()

    def _teleoperation(self):
        if self.size != SIZE:
            raise RuntimeError("The running teleoperation source uses 2560x960 YUYV")
        if self._stop.is_set():
            return
        command = [
            "docker", "exec", "-i", "-u", "0", "ex001-teleoperation-1", "python3", "-"
        ]
        self.backend = "EX001 teleoperation"
        with subprocess.Popen(
            command, stdin=subprocess.PIPE, stdout=subprocess.PIPE
        ) as process:
            self._process = process
            try:
                process.stdin.write(TELEOPERATION_READER.encode())
                process.stdin.close()
                while not self._stop.is_set():
                    header = process.stdout.read(FRAME_HEADER.size)
                    if len(header) != FRAME_HEADER.size:
                        break
                    raw = process.stdout.read(FRAME_BYTES)
                    if len(raw) != FRAME_BYTES:
                        break
                    packed = np.frombuffer(raw, dtype=np.uint8).reshape(SIZE[1], SIZE[0], 2)
                    image = cv2.cvtColor(packed, cv2.COLOR_YUV2BGR_YUY2)
                    self._accept(image, FRAME_HEADER.unpack(header)[0] / 1e9)
                if not self._stop.is_set():
                    raise RuntimeError(
                        "EX001 stereo is unavailable. Run on the robot host with Docker access "
                        "or specify a live source with --stereo-source"
                    )
            finally:
                if process.poll() is None:
                    process.terminate()
                self._process = None
