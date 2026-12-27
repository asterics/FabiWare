"""Local web server for the web GUI: http://localhost:8123 (optional parameter: port)
Browser caching is disabled, so that changed files are always used after reloading the page."""
import functools
import http.server
import os
import sys


class Handler(http.server.SimpleHTTPRequestHandler):
    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()


port = int(sys.argv[1]) if len(sys.argv) > 1 else 8123
folder = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "webgui")
print(f"http://localhost:{port}", flush=True)
http.server.ThreadingHTTPServer(("127.0.0.1", port), functools.partial(Handler, directory=folder)).serve_forever()
