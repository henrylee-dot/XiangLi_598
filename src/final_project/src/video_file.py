"""Recorded video as camera source, played at its own speed.

The first frame is shown until play() is called (the robot stands up and takes over the
person's pose meanwhile). Frames that are due while pose detection is still busy are skipped, as with a live
camera, so the robot sees the motion at the speed it was recorded. Phone videos are
turned upright by OpenCV from their metadata.
"""
import os
import time

import cv2


class VideoFile:
    def __init__(self, path):
        self.path = os.path.expanduser(path)
        if not os.path.isfile(self.path):
            raise IOError(f"找不到视频文件 {self.path}")
        self.cap = cv2.VideoCapture(self.path)
        if not self.cap.isOpened():
            raise IOError(f"打不开视频 {self.path}")
        self.fps = self.cap.get(cv2.CAP_PROP_FPS)
        if not 1.0 <= self.fps <= 240.0:  # missing or nonsense in the file
            self.fps = 30.0
        self.duration = self.cap.get(cv2.CAP_PROP_FRAME_COUNT) / self.fps
        self.start = None    # wall time of frame 0, set by play()
        self.first, self.next_still = None, 0.0
        self.index = -1      # frame last grabbed
        self.skipped = 0

    def play(self):
        self.start = time.monotonic()

    @property
    def playing(self):
        return self.start is not None

    def read(self):
        now = time.monotonic()
        if not self.playing:
            if self.first is None:
                ok, self.first = self.cap.read()
                if not ok:
                    return False, None
                self.index = 0
            time.sleep(max(0.0, self.next_still - now))
            self.next_still = time.monotonic() + 1.0 / 30
            return True, self.first.copy()
        due = max(self.index + 1, int((now - self.start) * self.fps))
        self.skipped = due - self.index - 1
        while self.index < due:
            if not self.cap.grab():
                return False, None
            self.index += 1
        wait = self.start + due / self.fps - time.monotonic()
        if wait > 0:
            time.sleep(wait)
        return self.cap.retrieve()

    def release(self):
        self.cap.release()
