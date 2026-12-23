"""Strict single-frame ONNX runner, plus manifest identity checks."""

import hashlib
import json
from pathlib import Path

import numpy as np
import onnxruntime as ort

from .contract import CONTRACT, finite


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


class OnnxPolicy:
    def __init__(self, path):
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        self.session = ort.InferenceSession(str(path), options, providers=["CPUExecutionProvider"])
        inputs, outputs = self.session.get_inputs(), self.session.get_outputs()
        if len(inputs) != 1 or len(outputs) != 1:
            raise ValueError("Expected exactly one input and one output")
        for item, name, shape in (
            (inputs[0], "obs", [1, 76]),
            (outputs[0], "actions", [1, 18]),
        ):
            if (item.name, item.shape, item.type) != (name, shape, "tensor(float)"):
                raise ValueError(
                    f"Incompatible policy contract: {item.name}, {item.shape}, {item.type}"
                )

    def __call__(self, obs):
        obs = finite(obs, (76,))
        if obs.dtype != np.float32:
            raise ValueError("Observation must be float32")
        return finite(self.session.run(["actions"], {"obs": obs[None]})[0][0], (18,))


def load_manifest(path):
    data = json.loads(Path(path).read_text())
    if data.get("contract") != CONTRACT:
        raise ValueError(f"Manifest contract {data.get('contract')!r} != {CONTRACT!r}")
    for key in ("onnx_sha256", "control", "run_id", "snapshot"):
        if key not in data:
            raise ValueError(f"Manifest is missing {key!r}")
    return data


def verify(path, manifest_path):
    """Return a report dict; raise on any identity mismatch."""
    manifest = load_manifest(manifest_path)
    actual = sha256(path)
    if actual != manifest["onnx_sha256"]:
        raise ValueError(f"Policy hash mismatch: {actual} != manifest {manifest['onnx_sha256']}")
    control = manifest["control"]
    if control.get("mode") != "sm_direct_v2":
        raise ValueError(f"Expected sm_direct_v2 control mode, got {control.get('mode')!r}")
    return {
        "contract": manifest["contract"],
        "run_id": manifest["run_id"],
        "snapshot": manifest["snapshot"],
        "onnx_sha256": actual,
        "leg_scale": control["leg_scale"],
        "arm_scale": control["arm_scale"],
        "status": manifest.get("status"),
        "deployment_approved": manifest.get("deployment_approved"),
    }
