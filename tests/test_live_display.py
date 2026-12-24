from pathlib import Path
import socket
import sys
import tempfile
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
from live_display import display_environment


class DisplayTests(unittest.TestCase):
    def test_stale_sockets_do_not_override_live_wayland(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for name in ("wayland-0","wayland-stale"):
                with socket.socket(socket.AF_UNIX) as stale:
                    stale.bind(str(root/name))
            (root/"wayland-1.lock").touch()
            with socket.socket(socket.AF_UNIX) as live:
                live.bind(str(root/"wayland-1"))
                live.listen()
                env = display_environment({"XDG_RUNTIME_DIR":directory,"WAYLAND_DISPLAY":"wayland-stale",
                    "WAYLAND_SOCKET":"9","DISPLAY":":9","WINIT_UNIX_BACKEND":"x11"})
            self.assertEqual(env["WAYLAND_DISPLAY"],"wayland-1")
            self.assertEqual(env["WINIT_UNIX_BACKEND"],"wayland")
            self.assertNotIn("DISPLAY",env)
            self.assertNotIn("WAYLAND_SOCKET",env)

    def test_inherited_absolute_compositor_is_preferred(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            path = str(root/"compositor.sock")
            with socket.socket(socket.AF_UNIX) as live:
                live.bind(path)
                live.listen()
                env = display_environment({"XDG_RUNTIME_DIR":str(root/"runtime"),"WAYLAND_DISPLAY":path})
            self.assertEqual(env["WAYLAND_DISPLAY"],path)

    def test_uses_live_x11_and_does_not_invent_an_absent_display(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            env = {"XDG_RUNTIME_DIR":directory,"WAYLAND_DISPLAY":"wayland-stale","WINIT_UNIX_BACKEND":"wayland"}
            self.assertNotIn("WINIT_UNIX_BACKEND",display_environment(env,x11_dir=root))
            with socket.socket(socket.AF_UNIX) as server:
                server.bind(str(root/"X0"))
                server.listen()
                chosen = display_environment(env,x11_dir=root)
            self.assertEqual(chosen["DISPLAY"],":0")
            self.assertEqual(chosen["WINIT_UNIX_BACKEND"],"x11")
            self.assertNotIn("WAYLAND_DISPLAY",chosen)


if __name__ == "__main__":
    unittest.main()
