#!/usr/bin/env python3
"""Build dist/arm64/play_mimic_infer_<ver>_arm64.deb and the delivery ZIP.

ZIP root contains exactly: the deb, install.bash, 使用说明.md, 更新说明.md, manifest.json.
The two documents live in the repository as usage.md and changelog.md; only the delivered
copies carry the Chinese names that AGENTS.md fixes for the ZIP.
No separate SHA file; install.bash does not verify against one.
"""

import hashlib
import json
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
VERSION = "0.1.1"
OUT = ROOT / "dist/arm64"
NAME = "play_mimic_infer"
STAGE = ROOT / "build/deb-stage"

PAYLOAD = {
    "src/play_mimic_infer": ROOT / "src/play_mimic_infer",
    "model": ROOT / "resources/model",
    "urdf": ROOT / "resources/urdf",
    "meshes": ROOT / "resources/meshes",
    "mjcf": ROOT / "resources/mjcf",
    "config": ROOT / "resources/config",
    "web": ROOT / "web",
    "wheels": ROOT / "packages",
    "lib/unitree_sdk2py": ROOT / "vendor/unitree_sdk2py",
}


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def tree_files(root):
    return sorted(p for p in Path(root).rglob("*") if p.is_file() and "__pycache__" not in p.parts)


def stage():
    if STAGE.exists():
        shutil.rmtree(STAGE)
    opt = STAGE / "opt" / NAME
    opt.mkdir(parents=True)
    for target, source in PAYLOAD.items():
        for path in tree_files(source):
            rel = path.relative_to(source)
            if path.suffix in (".pyc",) or path.name.startswith("."):
                continue
            destination = opt / target / rel
            destination.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(path, destination)
    bin_dir = STAGE / "usr/bin"
    bin_dir.mkdir(parents=True)
    launcher = bin_dir / NAME
    shutil.copy2(ROOT / "package/play_mimic_infer", launcher)
    launcher.chmod(0o755)
    debian = STAGE / "DEBIAN"
    debian.mkdir()
    size = sum(p.stat().st_size for p in tree_files(STAGE)) // 1024
    control = (ROOT / "package/control").read_text()
    (debian / "control").write_text(
        control.replace("@VERSION@", VERSION).replace("@SIZE@", str(size))
    )
    postinst = debian / "postinst"
    shutil.copy2(ROOT / "package/postinst", postinst)
    postinst.chmod(0o755)
    doc = STAGE / "usr/share/doc" / NAME
    doc.mkdir(parents=True)
    shutil.copy2(ROOT / "usage.md", doc / "使用说明.md")
    shutil.copy2(ROOT / "changelog.md", doc / "更新说明.md")
    return STAGE


def build_deb(stage_dir):
    deb = ROOT / "build/deb" / f"{NAME}_{VERSION}_arm64.deb"
    deb.parent.mkdir(parents=True, exist_ok=True)
    if deb.exists():
        deb.unlink()
    subprocess.run(
        ["dpkg-deb", "--root-owner-group", "-Zxz", "--build", str(stage_dir), str(deb)],
        check=True,
    )
    return deb


def build_zip(deb):
    stamp = time.strftime("%Y%m%d%H%M%S")
    base = f"{NAME}_v{VERSION}_{stamp}"
    work = ROOT / "build/zip" / base
    if work.exists():
        shutil.rmtree(work)
    work.mkdir(parents=True)
    shutil.copy2(deb, work / deb.name)
    shutil.copy2(ROOT / "package/install.bash", work / "install.bash")
    (work / "install.bash").chmod(0o755)
    shutil.copy2(ROOT / "usage.md", work / "使用说明.md")
    shutil.copy2(ROOT / "changelog.md", work / "更新说明.md")
    manifest = {
        "name": NAME,
        "version": VERSION,
        "built_at": stamp,
        "arch": "arm64",
        "host": "unitree go2 nx (Ubuntu 20.04, glibc 2.31, Python 3.12)",
        "source": {
            "repo": "play_mimic_infer",
            "git": subprocess.run(
                ["git", "rev-parse", "--short", "HEAD"],
                cwd=ROOT,
                capture_output=True,
                text=True,
                check=False,
            ).stdout.strip(),
            "dirty": bool(
                subprocess.run(
                    ["git", "status", "--porcelain"],
                    cwd=ROOT,
                    capture_output=True,
                    text=True,
                    check=False,
                ).stdout.strip()
            ),
        },
        "policy": json.loads((ROOT / "resources/model/manifest.json").read_text())["onnx_sha256"],
        "files": {
            p.name: sha256(p)
            for p in (
                work / deb.name,
                work / "install.bash",
                work / "使用说明.md",
                work / "更新说明.md",
            )
        },
        "wheels": {p.name: sha256(p) for p in sorted((ROOT / "packages").glob("*.whl"))},
        "deployment_approved": False,
        "scope": "diagnostic build; model status diagnostic_only, V0 check only",
    }
    (work / "manifest.json").write_text(json.dumps(manifest, indent=1, ensure_ascii=False))
    OUT.mkdir(parents=True, exist_ok=True)
    zip_path = OUT / f"{base}.zip"
    subprocess.run(["zip", "-qr", str(zip_path), base], cwd=ROOT / "build/zip", check=True)
    return zip_path, work


def prune(keep):
    """AGENTS.md: after a successful build dist/<arch>/ holds exactly the newest ZIP."""
    removed = []
    for path in OUT.iterdir():
        if path == keep:
            continue
        shutil.rmtree(path) if path.is_dir() else path.unlink()
        removed.append(path.name)
    return removed


def main():
    stage_dir = stage()
    deb = build_deb(stage_dir)
    zip_path, work = build_zip(deb)
    root = sorted(p.name for p in work.iterdir())
    expected = sorted([deb.name, "install.bash", "manifest.json", "使用说明.md", "更新说明.md"])
    if root != expected:
        raise SystemExit(f"ZIP root mismatch: {root}")
    removed = prune(zip_path)
    print(
        json.dumps(
            {
                "deb": deb.name,
                "deb_sha256": sha256(deb),
                "zip": str(zip_path),
                "zip_sha256": sha256(zip_path),
                "zip_root": root,
                "removed_old": removed,
            },
            indent=1,
            ensure_ascii=False,
        )
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
