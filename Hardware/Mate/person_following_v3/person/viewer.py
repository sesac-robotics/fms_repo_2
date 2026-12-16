"""MJPEG viewer: http://<pinky>:PORT shows the latest annotated frame (<= 8 fps, read-only)."""
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

_lock, _jpeg, _last = threading.Lock(), None, 0.


def update(img, max_fps=8):
    global _jpeg, _last
    if time.monotonic() - _last >= 1. / max_fps:
        import cv2
        _last = time.monotonic()
        ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 60])
        if ok:
            with _lock:
                _jpeg = buf.tobytes()


class _Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_GET(self):
        if self.path != '/':
            return self.send_error(404)
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.end_headers()
        try:
            while True:
                if _jpeg:
                    self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + _jpeg + b'\r\n')
                time.sleep(0.12)
        except (BrokenPipeError, ConnectionResetError):
            pass


def start(port=8080):
    server = ThreadingHTTPServer(('0.0.0.0', port), _Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
