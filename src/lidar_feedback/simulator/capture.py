"""Record the actual lidar-sim field view using a disposable local browser."""

import math
import os
import shutil
import signal
import subprocess
from contextlib import contextmanager, suppress
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event, Lock, Thread
from time import monotonic

from PIL import Image

from .server import create_server


class Capture:
    def __init__(self, staging):
        self.staging = staging
        self.frames = []
        self.lock = Lock()
        self.done = Event()
        self.error = None

    def add_frame(self, time_s, png):
        with self.lock:
            if (self.done.is_set() or len(self.frames) >= 120 or not math.isfinite(time_s) or time_s < 0
                    or (self.frames and time_s <= self.frames[-1][0]) or not png.startswith(b"\x89PNG\r\n\x1a\n")):
                raise ValueError("Invalid preview frame or timestamp.")
            path = self.staging / f"frame-{len(self.frames):03d}.png"
            path.write_bytes(png)
            self.frames.append((time_s, path))

    def finish(self, error):
        self.error = error
        self.done.set()

    def save(self, output):
        if self.error:
            raise RuntimeError(str(self.error))
        if len(self.frames) < 2:
            raise RuntimeError("The viewer did not capture enough frames to make an animation.")
        frames = []
        for _, path in self.frames:
            with Image.open(path) as image:
                frames.append(image.convert("RGB").quantize(colors=256))
        times = [time_s for time_s, _ in self.frames]
        durations = [max(10, round(1000 * (b - a))) for a, b in zip(times, times[1:])] + [600]
        temporary = self.staging / output.name
        frames[0].save(temporary, save_all=True, append_images=frames[1:], duration=durations,
                       loop=0, optimize=False)
        temporary.replace(output)


def _browser_command(staging):
    for name in ("firefox", "firefox-esr", "zen"):
        if path := shutil.which(name):
            return [path]
    if flatpak := shutil.which("flatpak"):
        for app in ("app.zen_browser.zen", "org.mozilla.firefox"):
            if subprocess.run([flatpak, "info", app], stdout=subprocess.DEVNULL,
                              stderr=subprocess.DEVNULL).returncode == 0:
                return [flatpak, "run", f"--filesystem={staging}", "--env=LIBGL_ALWAYS_SOFTWARE=1", app]
    raise RuntimeError("Install Firefox or Zen on the LiDAR host to export the lidar-sim animation.")


@contextmanager
def _local_browser(staging, url, log):
    profile = staging / "browser-profile"
    profile.mkdir()
    (profile / "user.js").write_text('user_pref("webgl.force-enabled", true);\n'
                                    'user_pref("toolkit.telemetry.enabled", false);\n'
                                    'user_pref("network.captive-portal-service.enabled", false);\n')
    args = _browser_command(staging) + ["--headless", "--no-remote", "--profile", str(profile), url]
    env = dict(os.environ, LIBGL_ALWAYS_SOFTWARE="1")
    xvfb_run = shutil.which("xvfb-run")
    if not xvfb_run:
        local_bin = Path(__file__).resolve().parents[3] / ".deps/xvfb/usr/bin"
        if (local_bin / "xvfb-run").is_file():
            env["PATH"] = os.pathsep.join([str(local_bin), env.get("PATH", os.defpath)])
            xvfb_run = str(local_bin / "xvfb-run")
    if xvfb_run:
        env.pop("WAYLAND_DISPLAY", None)
        args = [xvfb_run, "-a", "-f", str(staging / "Xauthority"), "-e", "/dev/stderr", *args]
    elif not env.get("DISPLAY"):
        raise RuntimeError("GIF export over SSH requires Xvfb. Install the xvfb package on the LiDAR host.")
    with log.open("w") as stream:
        process = subprocess.Popen(args, stdin=subprocess.DEVNULL, stdout=stream, stderr=stream,
                                   env=env, start_new_session=True)
        try:
            yield process
        finally:
            with suppress(ProcessLookupError):
                os.killpg(process.pid, signal.SIGTERM)
            try:
                process.wait(timeout=4)
            except subprocess.TimeoutExpired:
                with suppress(ProcessLookupError):
                    os.killpg(process.pid, signal.SIGKILL)
                process.wait()


@contextmanager
def _cleanup_on_signal():
    def interrupt(signum, frame):
        raise KeyboardInterrupt

    previous = {sig: signal.signal(sig, interrupt) for sig in (signal.SIGTERM, signal.SIGHUP)}
    try:
        yield
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)


def export_viewer(experiment, output, *, kind="preview"):
    """Run one normal viewer session to completion and release its local processes."""
    gif = output / f"scan-{kind}.gif"
    log = output / f"logs/{kind}-browser.log"
    with _cleanup_on_signal(), TemporaryDirectory(dir=output, prefix=".capture-") as directory:
        staging = Path(directory).resolve()
        capture = Capture(staging)
        with create_server(experiment, output, port=0, capture=capture) as server:
            url = f"http://127.0.0.1:{server.server_port}/"
            serving = Thread(target=server.serve_forever, daemon=True)
            serving.start()
            try:
                with _local_browser(staging, url, log) as browser:
                    deadline = monotonic() + 180
                    while not capture.done.wait(.1):
                        if browser.poll() is not None or monotonic() >= deadline:
                            raise RuntimeError(f"The viewer did not finish capturing. See {log}.")
            finally:
                server.shutdown()
                serving.join()
        try:
            capture.save(gif)
        except RuntimeError as error:
            raise RuntimeError(f"{error} See {log}.") from error
    return gif
