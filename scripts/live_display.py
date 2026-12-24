"""Run a command using a reachable desktop socket."""
import os
from pathlib import Path
import socket
import sys


def listening(path):
    try:
        if not path.is_socket():
            return False
        with socket.socket(socket.AF_UNIX,socket.SOCK_STREAM) as probe:
            probe.settimeout(.2)
            probe.connect(str(path))
        return True
    except OSError:
        return False


def display_environment(environ, x11_dir=Path("/tmp/.X11-unix")):
    env = dict(environ)
    runtime = Path(env.get("XDG_RUNTIME_DIR") or f"/run/user/{os.getuid()}")
    env["XDG_RUNTIME_DIR"] = str(runtime)
    inherited = env.pop("WAYLAND_DISPLAY", "")
    env.pop("WAYLAND_SOCKET",None)
    env.pop("WINIT_UNIX_BACKEND",None)
    candidates = [runtime/inherited] if inherited else []
    candidates.extend([runtime/"wayland-0", *sorted(runtime.glob("wayland-*"))])
    for path in dict.fromkeys(candidates):
        if listening(path):
            env["WAYLAND_DISPLAY"] = path.name if path.parent == runtime else str(path)
            env["WINIT_UNIX_BACKEND"] = "wayland"
            env.pop("DISPLAY",None)
            return env
    display = env.get("DISPLAY")
    if not display:
        for path in sorted(x11_dir.glob("X*")):
            if path.name[1:].isdigit() and listening(path):
                display = ":"+path.name[1:]
                break
    if display:
        env["DISPLAY"] = display
        env["WINIT_UNIX_BACKEND"] = "x11"
    return env


if __name__ == "__main__":
    args = sys.argv[1:]
    if not args:
        sys.exit("usage: live_display.py COMMAND [ARGS ...]")
    os.execvpe(args[0],args,display_environment(os.environ))
