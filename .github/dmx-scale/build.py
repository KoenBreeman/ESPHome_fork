"""Compile synthetic DMX scale fixtures in an isolated runner directory."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
from typing import Any

import yaml

from esphome.const import SOURCE_FILE_EXTENSIONS

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
DMX = Path("esphome/components/dmx")
IDF_MANIFEST = Path("esphome/idf_component.yml")
SMOKE = Path(".github/dmx-22m-ab/smoke.yaml")
DRIVER = "791f135ff056286979f97c5ecdae488588de55e5"
DRIVER_REPO = "https://github.com/KoenBreeman/esp_dmx.git"


def digest(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def source_bytes(path: Path) -> bytes:
    return path.read_bytes().replace(b"\r\n", b"\n")


def apply_overlay(source: bytes, overlay: bytes, index: str) -> bytes:
    token = b"@USE_INDEX@"
    if overlay.count(token) != 1:
        raise ValueError("Expected one index setting in the scale overlay")
    edits = yaml.safe_load(
        overlay.replace(token, b"true" if index == "enabled" else b"false")
    )
    spans = []
    for name, edit in edits.items():
        before = edit["before"].encode()
        positions = [
            match.start()
            for match in re.finditer(rb"^" + re.escape(before), source, re.MULTILINE)
        ]
        if len(positions) != 1:
            raise ValueError(
                f"Scale overlay anchor {name!r}: expected 1 match, found {len(positions)}"
            )
        start = positions[0]
        spans.append((start, start + len(before), edit["after"].encode(), name))

    # Copy untouched intervals directly from the original. Match every anchor
    # before applying any edit, so edits cannot introduce matches for one another.
    patched = bytearray()
    cursor = 0
    for start, end, replacement, name in sorted(spans):
        if start < cursor:
            raise ValueError(f"Overlapping scale overlay anchor {name!r}")
        patched.extend(source[cursor:start])
        patched.extend(replacement)
        cursor = end
    patched.extend(source[cursor:])
    return bytes(patched)


def prepare(root: Path, count: int, index: str, manifest: dict[str, Any]) -> Path:
    overlay = source_bytes(HERE / "overlay.yaml")
    manifest["overlay_sha256"] = digest(overlay)
    original = {
        path.relative_to(REPO): source_bytes(path)
        for path in sorted((REPO / DMX).rglob("*"))
        if path.is_file() and "__pycache__" not in path.parts
    }
    original[IDF_MANIFEST] = source_bytes(REPO / IDF_MANIFEST)
    original[SMOKE] = source_bytes(REPO / SMOKE)
    manifest["original_sha256"] = {
        name.as_posix(): digest(data) for name, data in original.items()
    }

    driver = yaml.safe_load(original[IDF_MANIFEST])["dependencies"]["esp_dmx"]
    if driver["git"] != DRIVER_REPO or driver["version"] != DRIVER:
        raise ValueError(f"Unexpected ESP-DMX dependency in {IDF_MANIFEST}: {driver}")
    smoke = original[SMOKE]
    if (
        digest(smoke)
        != "a041c17c1a7d91c5616f8f595e19b02d7f08044a7eca03ac80e7871cc3986f62"
    ):
        raise ValueError("Unexpected smoke configuration")

    cpp = DMX / "dmx.cpp"
    expected = {
        name: data for name, data in original.items() if name.is_relative_to(DMX)
    }
    expected[cpp] = apply_overlay(expected[cpp], overlay, index)
    component = root / "components/dmx"
    component.mkdir(parents=True)
    prepared_hashes = manifest["prepared_sha256"]
    for name, data in expected.items():
        path = component / name.relative_to(DMX)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
        actual = path.read_bytes()
        prepared_hashes[name.as_posix()] = digest(actual)
        if actual != data:
            raise ValueError(f"Unexpected prepared scale source {name}")

    config = yaml.safe_load(smoke)
    config["esphome"]["name"] = "dmx-scale-test"
    config["external_components"][0]["source"]["path"] = "components"
    sensors = config["sensor"]
    # Convert the frozen A/B fixture's four selectors for the integration branch.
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

    static = [sensor["channel"] for sensor in sensors if "channel" in sensor]
    dynamic = [
        sensor["dynamic_channel"]["initial_value"]
        for sensor in sensors
        if "dynamic_channel" in sensor
    ]
    if (
        len(sensors) != count
        or len(static) != count - 4
        or sorted(dynamic) != [101, 102, 103, 104]
    ):
        raise ValueError("Unexpected scale sensor counts or dynamic channels")
    if sorted(static + dynamic) != list(range(1, count + 1)):
        raise ValueError("Unexpected DMX channel coverage")
    manifest["static_sensors"] = len(static)
    manifest["dynamic_sensors"] = len(dynamic)
    path = root / "scale.yaml"
    path.write_text(
        "# Synthetic GPIOs. Never flash.\n" + yaml.safe_dump(config, sort_keys=False),
        encoding="utf-8",
        newline="\n",
    )
    print(
        f"Compile only. Never flash. {count} sensors, index {index}, source {prepared_hashes[cpp.as_posix()]}"
    )
    return path


def generated_hashes(build: Path) -> dict[str, str]:
    sources = build / "src"
    return {
        path.relative_to(sources).as_posix(): digest(path.read_bytes())
        for path in sorted((sources / DMX).rglob("*"))
        if path.is_file() and path.suffix in SOURCE_FILE_EXTENSIONS
    }


def verify_generated(build: Path, manifest: dict[str, Any]) -> None:
    # The RX-only fixture does not enable USE_LIGHT, so DMX omits this source.
    light_source = (DMX / "dmx_light.cpp").as_posix()
    expected = {
        name: sha256
        for name, sha256 in manifest["prepared_sha256"].items()
        if Path(name).suffix in SOURCE_FILE_EXTENSIONS and name != light_source
    }
    actual = manifest["generated_sha256"]
    if mismatches := sorted(
        name
        for name in expected.keys() | actual.keys()
        if expected.get(name) != actual.get(name)
    ):
        raise ValueError(
            f"Unexpected DMX sources in target build: {', '.join(mismatches)}"
        )
    defines = (
        (build / "src/esphome/core/defines.h").read_text(encoding="utf-8").splitlines()
    )
    for kind in ("static", "dynamic"):
        if (
            f"#define DMX_{kind.upper()}_SENSOR_COUNT {manifest[f'{kind}_sensors']}"
            not in defines
        ):
            raise ValueError(f"Unexpected {kind} sensor count in target build")


def verify_driver(build: Path, output: str, manifest: dict[str, Any]) -> None:
    lock = yaml.safe_load((build / "dependencies.lock").read_bytes())
    driver = lock["dependencies"]["esp_dmx"]
    manifest["resolved_esp_dmx"] = driver["version"]
    versions = set(re.findall(r"esp_dmx \(([^)]+)\)", output))
    if (
        driver["version"] != DRIVER
        or driver["source"]["git"] != DRIVER_REPO
        or versions != {DRIVER}
    ):
        raise ValueError(
            f"Unexpected resolved ESP-DMX dependency: {driver}; resolver log versions: {sorted(versions)}"
        )
    print(f"Resolved esp_dmx {DRIVER}")


def run_esphome(root: Path, path: Path, action: str) -> str:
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
    return output


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("count", type=int, choices=[104, 256, 512])
    parser.add_argument("index", choices=["enabled", "disabled"])
    parser.add_argument("--prepare-only", action="store_true")
    args = parser.parse_args()
    root = (
        Path(os.environ["RUNNER_TEMP"]).resolve()
        / f"dmx-scale-{args.count}-{args.index}"
    )
    root.mkdir(parents=True, exist_ok=True)
    manifest = {
        "esp_dmx_pin": DRIVER,
        "sensor_count": args.count,
        "index": args.index,
        "input_line_endings": "LF",
        "original_sha256": {},
        "prepared_sha256": {},
        "generated_sha256": {},
    }
    phase = "prepare"
    try:
        manifest["git_commit"] = subprocess.check_output(
            ["git", "rev-parse", "HEAD"], cwd=REPO, text=True
        ).strip()
        path = prepare(root, args.count, args.index, manifest)
        if not args.prepare_only:
            phase = "config"
            run_esphome(root, path, "config")
            phase = "compile"
            build = root / ".esphome/build/dmx-scale-test"
            try:
                output = run_esphome(root, path, "compile")
            finally:
                manifest["generated_sha256"] = generated_hashes(build)
            phase = "verify"
            verify_driver(build, output, manifest)
            verify_generated(build, manifest)
            for line in output.splitlines():
                if "RAM:" in line or "Flash:" in line:
                    print(line)
    except Exception as error:
        manifest.update(status="failed", phase=phase, error=str(error))
        raise
    else:
        manifest["status"] = "prepared" if args.prepare_only else "verified"
    finally:
        (root / "manifest.json").write_text(
            json.dumps(manifest, indent=2, sort_keys=True) + "\n",
            encoding="utf-8",
            newline="\n",
        )


if __name__ == "__main__":
    main()
