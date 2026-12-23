"""Installation layout and resource lookup. No dependency on any source checkout."""

import os
from pathlib import Path

PREFIX = Path(os.environ.get("PLAY_MIMIC_INFER_PREFIX", Path(__file__).resolve().parents[1]))
ROOT = Path(os.environ.get("PLAY_MIMIC_INFER_ROOT", "/opt/play_mimic_infer"))
ETC = Path(os.environ.get("PLAY_MIMIC_INFER_ETC", "/etc/play_mimic_infer"))

URDF = ROOT / "urdf/go2_airbot_play.urdf"
MOTOR = ROOT / "config/motor.yaml"
CONTROLS = ROOT / "config/controls.yaml"
DEFAULT_POLICY = ROOT / "model/actor_c2bow_00250_batched-20261201T122209Z-15dcb666.onnx"
DEFAULT_MANIFEST = ROOT / "model/manifest.json"
MESHES = ROOT / "meshes"
SIM_SCENE = ROOT / "mjcf/go2_airbot_play_flat.xml"


def _web_root():
    override = os.environ.get("PLAY_MIMIC_INFER_WEB", "")
    if override:
        return Path(override)
    installed = ROOT / "web"
    if installed.is_dir():
        return installed
    # source checkout: PLAY_MIMIC_INFER_ROOT points at resources/, pages live at the repo root
    return Path(__file__).resolve().parents[2] / "web"


WEB = _web_root()
