"""Compile synthetic DMX scale fixtures in an isolated runner directory."""

import argparse
import hashlib
import os
from pathlib import Path
import re
import subprocess
import sys

import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
DRIVER = "77360720a81f8e2d25afcf52382a096550f21a23"


def prepare(root: Path, count: int, index: str) -> Path:
    fixture = yaml.safe_load((HERE / "overlay.yaml").read_bytes())
    component = root / "components/dmx"
    component.mkdir(parents=True)
    for name in fixture["hashes"]:
        source = REPO / name
        if source.name != "idf_component.yml":
            (component / source.name).write_bytes(
                source.read_bytes().replace(b"\r\n", b"\n")
            )
    for options in (["--check"], []):
        subprocess.run(
            ["git", "-c", "core.autocrlf=false", "apply", "--unidiff-zero", *options],
            cwd=component,
            input=fixture["patch"].encode(),
            check=True,
        )
    cpp = component / "dmx.cpp"
    if index == "disabled":
        cpp.write_bytes(
            cpp.read_bytes().replace(
                b"RDM_SCALE_USE_INDEX = true;", b"RDM_SCALE_USE_INDEX = false;"
            )
        )
    for name, expected in fixture["hashes"].items():
        source = (
            REPO / name
            if name.endswith("idf_component.yml")
            else component / Path(name).name
        )
        digest = hashlib.sha256(source.read_bytes().replace(b"\r\n", b"\n")).hexdigest()
        if digest != (expected[index] if isinstance(expected, dict) else expected):
            raise ValueError(f"Unexpected scale source {name}")
    smoke = (HERE.parent / "dmx-22m-ab/smoke.yaml").read_bytes().replace(b"\r\n", b"\n")
    if (
        hashlib.sha256(smoke).hexdigest()
        != "a041c17c1a7d91c5616f8f595e19b02d7f08044a7eca03ac80e7871cc3986f62"
    ):
        raise ValueError("Unexpected smoke configuration")
    config = yaml.safe_load(smoke)
    config["esphome"]["name"] = "dmx-scale-test"
    config["external_components"][0]["source"]["path"] = component.parent.as_posix()
    sensors = config["sensor"]
    # The hashed A/B input belongs to the historical component. Convert just
    # its four selectors for the current integration branch.
    selectors = {number["id"]: number for number in config.pop("number")}
    for sensor in sensors:
        if selector_id := sensor.pop("channel_id", None):
            selector = selectors.pop(selector_id)
            sensor["dynamic_channel"] = {
                key: selector[key]
                for key in ("id", "name", "initial_value", "restore_value")
                if key in selector
            }
    if selectors:
        raise ValueError(f"Unused scale selectors: {list(selectors)}")
    for channel in range(105, count + 1):
        sensors.append({**sensors[0], "name": f"Channel {channel}", "channel": channel})
    path = root / "scale.yaml"
    path.write_text(
        "# Synthetic GPIOs. Never flash.\n" + yaml.safe_dump(config, sort_keys=False),
        encoding="utf-8",
    )
    print(
        f"Compile only. Never flash. {count} sensors, index {index}, source {hashlib.sha256(cpp.read_bytes()).hexdigest()}"
    )
    return path


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("count", type=int, choices=[104, 256, 512])
    parser.add_argument("index", choices=["enabled", "disabled"])
    parser.add_argument("--prepare-only", action="store_true")
    args = parser.parse_args()
    root = Path(os.environ["RUNNER_TEMP"]) / f"dmx-scale-{args.count}-{args.index}"
    path = prepare(root, args.count, args.index)
    if args.prepare_only:
        return
    for action in ("config", "compile"):
        log = root / f"{action}.log"
        with log.open("wb") as stream:
            result = subprocess.run(
                [sys.executable, "-m", "esphome", action, str(path)],
                cwd=root,
                stdout=stream,
                stderr=subprocess.STDOUT,
                check=False,
            )
        output = log.read_text(encoding="utf-8", errors="replace")
        if result.returncode:
            print(output[-8000:])
            result.check_returncode()
    # Verify that code generation selected the isolated overlay and all sensors.
    generated = root / ".esphome/build/dmx-scale-test/src/esphome"
    if (generated / "components/dmx/dmx.cpp").read_bytes() != (
        root / "components/dmx/dmx.cpp"
    ).read_bytes():
        raise ValueError("Unexpected DMX source in target build")
    defines = (generated / "core/defines.h").read_text(encoding="utf-8").splitlines()
    if (
        f"#define DMX_STATIC_SENSOR_COUNT {args.count - 4}" not in defines
        or "#define DMX_DYNAMIC_SENSOR_COUNT 4" not in defines
    ):
        raise ValueError("Unexpected sensor counts in target build")
    versions = set(re.findall(r"esp_dmx \(([^)]+)\)", output))
    if versions != {DRIVER}:
        raise ValueError(f"Unexpected resolved driver versions {versions}")
    print(f"Resolved esp_dmx {DRIVER}")
    for line in output.splitlines():
        if "RAM:" in line or "Flash:" in line:
            print(line)


if __name__ == "__main__":
    main()
