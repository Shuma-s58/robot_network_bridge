"""HTTP ingress. Consume the latest prediction only."""
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from .core import parse


class LandingServer(ThreadingHTTPServer):
    def __init__(self, address):
        self.lock = threading.Lock()
        self.latest = None
        super().__init__(address, Handler)

    def take(self):
        with self.lock:
            data, self.latest = self.latest, None
            return data


class Handler(BaseHTTPRequestHandler):
    def setup(self):
        self.request.settimeout(2)
        super().setup()

    def do_POST(self):
        if self.path != '/landing':
            self.send_error(404)
            return
        try:
            size = int(self.headers.get('Content-Length', '0'))
            if not 0 < size <= 16384:
                raise ValueError
            data = parse(self.rfile.read(size))
            if type(data.get('valid')) is not bool:
                raise ValueError
        except (ValueError, RecursionError, OSError):
            self.send_error(400)
            return
        with self.server.lock:
            self.server.latest = data
        self.send_response(202)
        self.send_header('Content-Length', '0')
        self.end_headers()

    def log_message(self, *args):
        pass
