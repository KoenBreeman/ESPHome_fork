import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import sys

import yaml


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


here = Path(__file__).resolve().parent
variant = os.environ["AB_VARIANT"]
if variant not in ("A", "B"):
    raise ValueError("Invalid variant")
root = Path(os.environ["RUNNER_TEMP"])
result = root / "dmx-22m-results"
result.mkdir()
source = root / "dmx-22m-source"
component = source / "esphome/components/dmx"
component.mkdir(parents=True)
baseline = {
    "__init__.py": "43eb07dcd078ac56c317bec233f74afaf809c7fd",
    "dmx.cpp": "1d2ec44eb674b40ec2ea38d11070ed5edb5c5985",
    "dmx.h": "8c925a561eb152924b3b64c46b4dc567c3cc8fc0",
    "dmx_light.cpp": "a1d66e725395c7c273ca15e90069c46bc063c55a",
    "dmx_light.h": "061c05b6b35bd60fcde6f24fa2a482821c654b55",
    "light.py": "840d07206affa03c890a6f39fe06e5c73083bc27",
    "number.py": "16de1cf2c319b42d3862ed4777eca00d9aab0891",
    "output.py": "b93d8709915f49dd0864a0e3a9999aaa0564f089",
    "sensor.py": "a86aecc93c3dbac48ce30974171a19a00aade49e",
}
# Always reproduce the original experiment, even when the integration branch advances.
repo = here.parents[1]
baseline_commit = "fd9cb1e60764a35884f4ae230545e7020076152e"
if subprocess.run(
    ["git", "cat-file", "-e", f"{baseline_commit}^{{commit}}"],
    cwd=repo,
    stdout=subprocess.DEVNULL,
    stderr=subprocess.DEVNULL,
    check=False,
).returncode:
    subprocess.run(
        ["git", "fetch", "--no-tags", "--depth=1", "origin", baseline_commit],
        cwd=repo,
        check=True,
    )
for name, blob in baseline.items():
    data = subprocess.check_output(
        ["git", "show", f"{baseline_commit}:esphome/components/dmx/{name}"],
        cwd=repo,
    )
    if name == "dmx.cpp":
        # Reconstruct the frozen pre-rebase experiment in the temporary copy.
        before = b"        this->rx_timeout_triggered_ = true;\n        this->publish_timeout_();"
        after = b"        this->publish_timeout_();\n        this->rx_timeout_triggered_ = true;"
        if data.count(before) != 1:
            raise RuntimeError("Unexpected timeout code")
        data = data.replace(before, after)
    dst = component / name
    dst.write_bytes(data)
    actual = subprocess.check_output(
        ["git", "hash-object", "--no-filters", str(dst)], text=True
    ).strip()
    if actual != blob:
        raise RuntimeError(f"Baseline mismatch: {name}")
patch = source / "candidate.patch"
patch.write_bytes(
    yaml.safe_load((here / "fixture.yaml").read_text(encoding="utf-8"))[
        "patch"
    ].encode()
)
if digest(patch) != "04e4bbd7dd777d2c154f40d00254e146f0435ffd31e23377d898b851357fc0cf":
    raise RuntimeError("Patch hash mismatch")
for args in (["--check", "--whitespace=error"], ["--whitespace=error"]):
    subprocess.run(
        ["git", "-c", "core.autocrlf=false", "apply", *args, str(patch)],
        cwd=source,
        check=True,
    )
if variant == "B":
    cpp = component / "dmx.cpp"
    data = cpp.read_bytes()
    flag = b"static constexpr bool RDM_AB_USE_DRIVER_HANDLER = false;"
    if data.count(flag) != 1:
        raise RuntimeError("A/B flag mismatch")
    cpp.write_bytes(data.replace(flag, flag.replace(b"false", b"true")))
expected = {
    "dmx.cpp": {
        "A": "79b515ab578d6a83dbe21da7d32334cf464189eac83654b8703fad79bc8f13c8",
        "B": "f3e71c17a514c2a25136201ee617c37ab823d5e60a7462c719071f17b600ad77",
    }[variant],
    "dmx.h": "cce5640e8a8c26cfb3215fe0bcc6ecc50904b8fe73718d510737a40cd843d2f1",
    "__init__.py": "63014ecd74e986bd60ec9f0ab9dc8ca267df7623e0337608ebfa25076cf6af7c",
}
for name, value in expected.items():
    if digest(component / name) != value:
        raise RuntimeError(f"Candidate hash mismatch: {name}")
if (
    digest(here / "smoke.yaml")
    != "a041c17c1a7d91c5616f8f595e19b02d7f08044a7eca03ac80e7871cc3986f62"
):
    raise RuntimeError("Smoke config hash mismatch")
config = result / "ab.yaml"
config.write_text(
    (here / "smoke.yaml")
    .read_text(encoding="utf-8")
    .replace("@COMPONENTS@", component.parent.as_posix()),
    encoding="utf-8",
)
(result / "provenance.txt").write_text(
    f"COMPILE ONLY - DO NOT FLASH\nVariant {variant}\n"
    "Driver cf7966b2682a3d9afe82391b7cf842c81a66d376\n"
    "Baseline 5a08b0b262d583dc4e785d0a55817f2396b13ad3\n"
    f"CI {os.environ.get('GITHUB_SHA')}\n"
    + "\n".join(f"{h}  {n}" for n, h in expected.items()),
    encoding="utf-8",
)
print(f"Verified A/B candidate {variant}: all source hashes match")
if sys.argv[1:] == ["--prepare-only"]:
    sys.exit(0)
for action in ("config", "compile"):
    with (result / f"{action}.log").open("wb") as log:
        proc = subprocess.run(
            [sys.executable, "-m", "esphome", action, str(config)],
            cwd=result,
            stdout=log,
            stderr=subprocess.STDOUT,
            check=False,
        )
    if proc.returncode:
        print((result / f"{action}.log").read_text(errors="replace")[-8000:])
        sys.exit(proc.returncode)
build = result / ".esphome/build/dmx-ab-test/build"
export = result / "firmware"
export.mkdir()
names = (
    "dmx-ab-test.bin",
    "firmware.factory.bin",
    "firmware.ota.bin",
    "firmware.elf",
    "dmx-ab-test.map",
)
for name in names:
    path = build / name
    if not path.is_file() or path.stat().st_size == 0:
        raise RuntimeError(f"Missing build output: {name}")
    shutil.copy2(path, export / name)
(result / "SHA256SUMS.txt").write_text(
    "\n".join(f"{digest(f)}  {f.name}" for f in sorted(export.iterdir())) + "\n",
    encoding="utf-8",
)
