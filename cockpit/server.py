"""HTTP gateway for the cockpit (policy role, standard library only).

Listens on 127.0.0.1 only. It holds four callables and nothing else: observe() -> whitelisted dict,
frame(frame_id, cam) -> JPEG bytes or None, submit(obj) -> receipt, beat() and set_view(cam).
There are no debug, file, score or truth endpoints: anything not listed in ROUTES is 404.

Cross-site protection, all required on /api/*:
  Host must be 127.0.0.1:<port> or localhost:<port> (blocks DNS rebinding);
  X-Cockpit-Session must equal the session challenge, which is only delivered inside the page (a cross-site page
  cannot read it);
  Sec-Fetch-Site, when the browser sends it, must be same-origin or none;
  POST needs Content-Type application/json, an Origin equal to our own when present, and a body under 8 KiB.
"""

import http.server
import json
import pathlib
import threading
import urllib.parse

import protocol

WEB = pathlib.Path(__file__).resolve().parent / "web"
STATIC = {
    "/reply.js": ("reply.js", "text/javascript"),
    "/app.js": ("app.js", "text/javascript"),
    "/app.css": ("app.css", "text/css"),
}
MAX_BODY = 8192
HEADERS = {
    "Cache-Control": "no-store",
    "X-Content-Type-Options": "nosniff",
    "X-Frame-Options": "DENY",
    "Referrer-Policy": "no-referrer",
    "Content-Security-Policy": (
        "default-src 'self'; img-src 'self' blob: data:; frame-ancestors 'none'; base-uri 'none'"
    ),
    "Cross-Origin-Resource-Policy": "same-origin",
}


def make_handler(observe, frame, submit, beat, set_view, token, port):
    hosts = {f"127.0.0.1:{port}", f"localhost:{port}"}
    origins = {"http://" + h for h in hosts}
    page = (WEB / "index.html").read_text(encoding="utf-8").replace("__SESSION__", token)

    class Handler(http.server.BaseHTTPRequestHandler):
        read_only = False
        completed = None
        server_version = "cockpit"
        sys_version = ""

        def log_message(self, *a):  # the station keeps its own operator log
            pass

        def _send(self, code, body=b"", ctype="application/json; charset=utf-8"):
            if isinstance(body, dict | list):
                body = json.dumps(body, ensure_ascii=False).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            for k, v in HEADERS.items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def _guard(self, api):
            if self.headers.get("Host") not in hosts:
                return 421, "bad_host"
            site = self.headers.get("Sec-Fetch-Site")
            if site is not None and site not in ("same-origin", "none"):
                return 403, "cross_site"
            if api and self.headers.get("X-Cockpit-Session") != token:
                return 403, "bad_session"
            return None

        def do_GET(self):
            url = urllib.parse.urlsplit(self.path)
            q = urllib.parse.parse_qs(url.query)
            bad = self._guard(url.path.startswith("/api/"))
            if bad:
                return self._send(bad[0], {"error": bad[1]})
            if url.path == "/":
                return self._send(200, page.encode(), "text/html; charset=utf-8")
            if url.path in STATIC:
                name, ctype = STATIC[url.path]
                return self._send(200, (WEB / name).read_bytes(), ctype + "; charset=utf-8")
            if url.path == "/api/state":
                if self.completed is not None:
                    return self._send(410, self.completed)
                beat()
                if q.get("view"):
                    set_view(q["view"][0])
                return self._send(200, observe())
            if url.path == "/api/frame":
                try:
                    fid, cam = int(q["id"][0]), q["cam"][0]
                except (KeyError, ValueError):
                    return self._send(400, {"error": "bad_query"})
                img = frame(fid, cam) if cam in protocol.CAMERAS else None
                return self._send(200, img, "image/jpeg") if img else self._send(404, {"error": "no_frame"})
            return self._send(404, {"error": "not_found"})

        def do_POST(self):
            bad = self._guard(True)
            if bad:
                return self._send(bad[0], {"error": bad[1]})
            if self.path != "/api/cmd":
                return self._send(404, {"error": "not_found"})
            origin = self.headers.get("Origin")
            if origin is not None and origin not in origins:
                return self._send(403, {"error": "bad_origin"})
            if (self.headers.get("Content-Type") or "").split(";")[0].strip() != "application/json":
                return self._send(415, {"error": "json_only"})
            try:
                n = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                n = -1
            if not 0 < n <= MAX_BODY:
                return self._send(413, {"error": "bad_length"})
            try:
                obj = json.loads(self.rfile.read(n))
            except (json.JSONDecodeError, UnicodeDecodeError):
                return self._send(400, {"error": "bad_json"})
            if self.read_only:
                return self._send(410, {"error": "session_closed"})
            return self._send(200, submit(obj))

        def do_PUT(self):
            self._send(405, {"error": "method"})

        do_DELETE = do_PATCH = do_OPTIONS = do_PUT

    return Handler


def serve(observe, frame, submit, beat, set_view, port=0):
    """Start the gateway on 127.0.0.1:port in a daemon thread; returns the server (call shutdown() to stop)."""
    token = observe()["session"]
    httpd = http.server.ThreadingHTTPServer(("127.0.0.1", port), None)
    httpd.RequestHandlerClass = make_handler(observe, frame, submit, beat, set_view, token, httpd.server_address[1])
    httpd.daemon_threads = True
    threading.Thread(target=httpd.serve_forever, name="gateway", daemon=True).start()
    return httpd
