"""Viser scenes: URDF meshes in the browser, driven from server-side pose updates.

Two instances are served on localhost: the real robot (left) and the MuJoCo mirror
(right). The console page embeds each through an iframe proxy on the web port.
"""

from pathlib import Path

import numpy as np

from . import paths

REAL_COLOR = (0.80, 0.82, 0.85)
SIM_COLOR = (0.95, 0.72, 0.45)


class RobotScene:
    """One ViserServer on localhost with the robot URDF under /base."""

    def __init__(self, port, label, urdf_path=None, color=None):
        import viser
        from viser.extras import ViserUrdf

        path = Path(urdf_path or paths.URDF)
        self.server = viser.ViserServer(host="127.0.0.1", port=int(port), label=label)
        self.server.gui.configure_theme(dark_mode=True, show_logo=False, show_share_button=False)
        self.server.gui.main_panel.minimize()
        self.server.scene.configure_default_lights(cast_shadow=False)
        self.server.scene.add_grid(
            "/floor", width=4.0, height=4.0, plane="xy", cell_size=0.1, position=(0.0, 0.0, 0.0)
        )
        self.base = self.server.scene.add_frame("/base", show_axes=False)
        self.urdf = ViserUrdf(
            self.server, path, root_node_name="/base", mesh_color_override=color or REAL_COLOR
        )
        self._last = None
        self.error = ""

    def update(self, q, quat_wxyz, position=(0.0, 0.0, 0.0)):
        q = np.asarray(q, dtype=np.float64)
        quat = np.asarray(quat_wxyz, dtype=np.float64)
        position = np.asarray(position, dtype=np.float64)
        key = (
            tuple(np.round(q, 5)),
            tuple(np.round(quat, 5)),
            tuple(np.round(position, 4)),
        )
        if key == self._last:
            return
        self._last = key
        try:
            self.urdf.update_cfg(q)
            self.base.wxyz = quat
            self.base.position = position
            self.error = ""
        except Exception as exc:  # noqa: BLE001 - a display error must not stop the loop
            self.error = str(exc)

    def stop(self):
        self.server.stop()
