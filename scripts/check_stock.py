"""Review stock-model probe sources and asset manifests without importing any robotics package."""

import hashlib
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1] / "research"
# Source, asset list, local checkout relative to research/. Archives intentionally omit local checkouts.
STOCK = {
    "nero": (
        "d12cbd854bb02531fc89bcaf604e94b598eb22b8e25f32dbdffc51e0d61a542a",
        "127e4032d2743a9cae5b79f5de3b3f25ff024d5eaa429e086d38b2ae4670b979",
        "work/grip8e1/a/mujoco/agilex_arm/agilex_nero",
    ),
    "openarm": (
        "e5fef174a5d37ffb56a1b4a791b00af530625c98a52150758c82f6852fa6e904",
        "fead1bef2eae4881e5307cb147cab7eba550bad98fcdd473283b0f23a2e91d90",
        "work/quote173/openarm_mujoco",
    ),
    "omy": (
        "100eaf1f9b3867c829518fed87229d8d118b3b49214957b5ec3b341863f89684",
        "437cc5af0000d6e5700fc149b3ed6f0684582940aec7ffcbc42de1da22f3c8d3",
        "work/quote173/open_manipulator",
    ),
}


# Paths are relative to the local research/work checkout, never to a selected scene.
MAINLAND = {
    "piper": (
        "grip8e1/a/mujoco/agilex_arm/agilex_piper/piper.xml",
        "3bd6d855b839b4e05a67bac8330da2d5bd9566efe9ac4b11b28c6fcb1f886675",
    ),
    "piper_x": (
        "grip8e1/a/mujoco/agilex_arm/agilex_piper_x/piper_x.xml",
        "7b832aabfe48da20dc61d521a8bec38239fd28ffb071e5d7009bde0bd3065a72",
    ),
    "rs173": (
        "b7/rs/Rebot_Arm_description/RS/mjcf/rs_arm.xml",
        "a086d9a108cc45cd069d81ab76c418b6cd235afd57efd8eb805a8ec6bb532cb3",
    ),
}


def verify(path, digest):
    if not path.is_file() or path.resolve() != path:
        raise ValueError(f"missing or redirected stock input: {path}")
    with path.open("rb") as stream:
        if hashlib.file_digest(stream, "sha256").hexdigest() != digest:
            raise ValueError(f"review changed model, probe or manifest: {path}")


def verify_meshes(root, xml, lines):
    files = {}
    for line in lines:
        digest, rel = line.split(maxsplit=1)
        if Path(rel).is_absolute() or ".." in Path(rel).parts or rel != Path(rel).as_posix() or rel in files:
            raise ValueError("duplicate or redirected asset path")
        files[rel] = digest
    if xml not in files:
        raise ValueError("stock XML absent")
    verify(root / xml, files[xml])
    model = ET.parse(root / xml)
    meshdir = Path(xml).parent / model.find("compiler").attrib["meshdir"]
    expected = {xml}
    for node in model.findall(".//*[@file]"):
        if node.tag != "mesh":
            raise ValueError("unexpected external resource")
        expected.add(os.path.normpath(meshdir / node.attrib["file"]))
    if expected != files.keys():
        raise ValueError("stock manifest differs from XML references")
    for name in sorted(expected - {xml}):
        verify(root / name, files[name])


def check_scene(assets):
    verify(ROOT / "rs173_scene.py", "907f3bce74acf7710028393ebcb18baa5a042fd63efb8ed190bf0f666a8f8907")
    verify(ROOT / "rs173_scene.jsonl", "b0f8b6e95e58b68f3e8bbcc1fa1e35eb243ac257fcfc767d10837964a3f577a6")
    path = ROOT / "rs173_scene.sha256"
    verify(path, "632eec5f59bfdaa445f58e1d2830e01f70ecb1c761b4e5f486ae415fc313514f")
    lines = path.read_text().splitlines()
    scene = Path(MAINLAND["rs173"][0]).with_name("rs_grasp_scene.xml")
    digest, rel = lines[-1].split(maxsplit=1)
    if lines[:-1] != (ROOT / "rs173.sha256").read_text().splitlines() or rel != scene.as_posix():
        raise ValueError("scene must use the identical stock arm and meshes")
    if assets:
        xml = ROOT / "work" / scene
        verify(xml, digest)
        refs = [(n.tag, n.attrib["file"]) for n in ET.parse(xml).findall(".//*[@file]")]
        if refs != [("include", "rs_arm.xml")]:
            raise ValueError("unexpected RS scene dependency")
        print("rs173_scene: verified stock scene and shared arm dependency")


def check(assets):
    verify(ROOT / "rs173.py", "05fae80e9ec3371866f9f483d1e8972e746dcd7984f6e9915ba23d5bd47599b0")
    verify(ROOT / "mainland173.jsonl", "9fadd03873029b27e6dc8c362538fadde50b3177c02236ee1a0333c345d5a988")
    verify(ROOT / "rs173.jsonl", "81a377694e0887600affa37665de377de405094fc182d7e19badb28dddae9b2e")
    for name, (xml, digest) in MAINLAND.items():
        path = ROOT / f"{name}.sha256"
        verify(path, digest)
        if assets:
            lines = path.read_text().splitlines()
            verify_meshes(ROOT / "work", xml, lines)
            print(f"{name}: {len(lines)} stock files verified")
    check_scene(assets)
    verify(ROOT / "b7_static.py", "01607b275baad309636801fcc92a77cc1213a8a527874a7a451c5b56b704bab0")
    verify(ROOT / "faces173.py", "24c860a46d7b2453772f7b01d5961d50fc6a8b103c92494cd23c4f2e06a992fd")
    verify(ROOT / "bench173.py", "dd96a4b2bbbb7f7111b6d13a5b1dc87adf03910e30ee005a240d58ca3df0ec02")
    for name, (probe, manifest, directory) in STOCK.items():
        verify(ROOT / f"{name}_probe.py", probe)
        path = ROOT / f"{name}.sha256"
        verify(path, manifest)
        if assets:
            lines = path.read_text().splitlines()
            if name == "nero":
                verify_meshes(ROOT / directory, "nero_arm.xml", lines)
            else:
                for line in lines:
                    digest, rel = line.split(maxsplit=1)
                    verify(ROOT / directory / rel, digest)
            print(f"{name}: {len(lines)} stock files verified")


if __name__ == "__main__":
    if sys.argv[1:] not in ([], ["--assets"]):
        sys.exit("usage: check_stock.py [--assets]")
    check(bool(sys.argv[1:]))
