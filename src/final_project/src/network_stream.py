"""Network camera (e.g. a phone running an IP-camera app) read by URL.

OpenCV opens HTTP MJPEG and RTSP streams directly. A background thread keeps
reading and only the newest frame is kept, so frames never queue up when pose
detection is slower than the stream (same idea as windows_stream.py). The
stream is reopened automatically if it drops.

WSL can open connections to devices on the local network, so no port
forwarding is needed. Some campus Wi-Fi isolates clients from each other; use
a phone hotspot or a home router in that case.
"""
import threading
import time

import cv2


class NetworkStream:
    def __init__(self, url, reconnect_delay=1.0):
        self.url = url
        self.reconnect_delay = reconnect_delay
        self.lock = threading.Lock()
        self.frame = None
        self.frame_id = 0
        self.read_id = 0
        self.skipped = 0  # stale frames dropped since the previous successful read()
        self.alive = True
        print(f"连接网络摄像头 {url} ...")
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while self.alive:
            cap = cv2.VideoCapture(self.url)
            if not cap.isOpened():
                print(f"打不开 {self.url}，{self.reconnect_delay:.0f} 秒后重试"
                      "（检查手机 App 是否在推流、地址是否正确、是否在同一网络）")
                time.sleep(self.reconnect_delay)
                continue
            print("网络摄像头已连接")
            while self.alive:
                ok, frame = cap.read()
                if not ok:
                    print("网络摄像头断开，重新连接 ...")
                    break
                with self.lock:
                    self.frame = frame
                    self.frame_id += 1
            cap.release()
            time.sleep(self.reconnect_delay)

    def read(self, timeout=0.5):
        """Newest frame not returned before; (False, None) if none arrives in time."""
        deadline = time.time() + timeout
        while time.time() < deadline:
            with self.lock:
                if self.frame_id != self.read_id:
                    self.skipped = self.frame_id - self.read_id - 1
                    self.read_id = self.frame_id
                    return True, self.frame
            time.sleep(0.005)
        return False, None

    def release(self):
        self.alive = False
