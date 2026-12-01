"""Loopback experiment server. The browser requests absolute ticks, so retries are safe."""

import json
import mimetypes
import re
import shutil
from collections import OrderedDict
from dataclasses import asdict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Lock
from time import strftime
from urllib.parse import urlsplit
from uuid import uuid4

from .config import MEASUREMENT_SOURCES, Experiment
from .model import Simulation
from .policies import POLICIES
from .results import FILES, save_run
from .tracking import TRACKERS

WEB = Path(__file__).with_name("web")


def run_name():
    return strftime("%Y%m%d-%H%M%S-") + uuid4().hex[:8]


class Session:
    def __init__(self, cfg, root):
        self.model = Simulation(cfg)
        self.id = run_name()
        self.path = root / self.id
        self.lock = Lock()
        self.saved = False

    def advance(self, action):
        with self.lock:
            sim = self.model
            if "estimator" in action or "scan_policy" in action:
                # Validate the second selection before applying a combined handoff.
                if "scan_policy" in action and action["scan_policy"] not in POLICIES:
                    raise ValueError("Unknown plume scan policy.")
                if "estimator" in action:
                    sim.set_estimator(action["estimator"])
                if "scan_policy" in action:
                    sim.set_scan_policy(action["scan_policy"])
            elif action.get("finish") is True:
                while not sim.done:
                    sim.advance()
            else:
                target = action.get("tick")
                if type(target) is not int or target < 0:
                    raise ValueError("Supply a nonnegative integer tick.")
                while sim.tick < target and not sim.done:
                    sim.advance()
            if sim.done and not self.saved:
                save_run(sim, self.path)
                self.saved = True
            return sim.frame()


def create_server(cfg, root, port, *, capture=None):
    sessions = OrderedDict()
    lock = Lock()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            if capture is not None:
                return
            if hasattr(self, "path") and self.path.startswith("/api/runs/") and "200" in args:
                return
            super().log_message(fmt, *args)

        def reply(self, code, data):
            body = json.dumps(data, allow_nan=False, separators=(",", ":")).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def file(self, path):
            if not path.is_file():
                return self.send_error(404)
            self.send_response(200)
            self.send_header(
                "Content-Type", mimetypes.guess_type(path.name)[0] or "application/octet-stream"
            )
            self.send_header("Content-Length", str(path.stat().st_size))
            self.end_headers()
            with path.open("rb") as stream:
                shutil.copyfileobj(stream, self.wfile)

        def do_GET(self):
            route = urlsplit(self.path).path
            if route == "/api/defaults":
                return self.reply(200, asdict(cfg))
            if route == "/api/options":
                return self.reply(200, {
                    "estimator": {key: tracker.label for key, tracker in TRACKERS.items()},
                    "scan_policy": {key: policy.label for key, policy in POLICIES.items()},
                    "measurement_source": MEASUREMENT_SOURCES,
                    "capture": capture is not None,
                    "crosswind_policies": [key for key, policy in POLICIES.items() if policy.crosswind_offset],
                })
            paths = route.strip("/").split("/")
            if len(paths) == 3 and paths[0] == "runs":
                _, key, name = paths
                if re.fullmatch(r"\d{8}-\d{6}-[0-9a-f]{8}", key) and name in (*FILES, "results.zip"):
                    return self.file(root / key / name)
                return self.send_error(404)
            asset = (WEB / (route.lstrip("/") or "index.html")).resolve()
            if WEB.resolve() not in asset.parents:
                return self.send_error(404)
            self.file(asset)

        def do_POST(self):
            try:
                route = urlsplit(self.path).path
                origin = self.headers.get("Origin")
                if origin and urlsplit(origin).netloc != self.headers.get("Host"):
                    return self.reply(403, {"error": "Request must originate from the simulator."})
                length = int(self.headers.get("Content-Length", "0"))
                if capture is not None and route == "/api/capture/frame":
                    if self.headers.get("Content-Type") != "image/png" or not 0 < length <= 4_000_000:
                        raise ValueError("Expected a PNG preview frame.")
                    capture.add_frame(float(self.headers.get("X-Frame-Time", "nan")), self.rfile.read(length))
                    return self.reply(200, {})
                if not 0 < length <= 256_000:
                    raise ValueError("Invalid request size.")
                data = json.loads(self.rfile.read(length))
                if not isinstance(data, dict):
                    raise TypeError("Expected a JSON object.")
                if capture is not None and route == "/api/capture/finish":
                    self.reply(200, {})
                    capture.finish(data.get("error"))
                    return
                if route == "/api/runs":
                    session = Session(Experiment(**data), root)
                    with lock:
                        sessions[session.id] = session
                        if len(sessions) > 6:
                            sessions.popitem(last=False)
                    return self.reply(
                        201,
                        {
                            "id": session.id,
                            "meta": session.model.metadata(),
                            "frame": session.advance({"tick": 0}),
                        },
                    )
                if route.startswith("/api/runs/"):
                    key = route.removeprefix("/api/runs/")
                    with lock:
                        session = sessions.get(key)
                        if session is not None:
                            sessions.move_to_end(key)
                    if session is None:
                        return self.reply(404, {"error": "This run has expired. Start a new run."})
                    return self.reply(200, session.advance(data))
                self.reply(404, {"error": "Unknown simulation endpoint."})
            except (ValueError, TypeError, OverflowError) as exc:
                self.reply(400, {"error": str(exc)})
            except (BrokenPipeError, ConnectionResetError):
                pass
            except OSError as exc:
                self.reply(500, {"error": f"Could not save the run: {exc}"})

    return ThreadingHTTPServer(("127.0.0.1", port), Handler)


def serve(cfg, root, port):
    with create_server(cfg, root, port) as server:
        url = f"http://127.0.0.1:{server.server_port}/"
        print(f"Plume scan simulator   {url}", flush=True)
        print(f"Completed runs         {root.resolve()}", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
