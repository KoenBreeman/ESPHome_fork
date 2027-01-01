"""Run DMX against component-local host doubles."""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.core import CORE
from esphome.types import ConfigType
from tests.testing_helpers import ComponentManifestOverride


def override_manifest(manifest: ComponentManifestOverride) -> None:
    manifest.dependencies = ["sensor", "number", "ota"]
    manifest.auto_load = []
    manifest.multi_conf = False
    manifest.config_schema = cv.Schema({})
    manifest.resources = [
        resource
        for resource in manifest.resources
        if resource.resource not in {"dmx.cpp", "dmx_identify.h"}
    ]

    async def to_code_testing(config: ConfigType) -> None:
        cg.add_build_flag(f"-I{CORE.relative_src_path('dmx', '__sdk')}")
        cg.add_build_flag(f"-idirafter{CORE.config_path.parent.parent.parent}")
        cg.add_define("USE_SENSOR")
        cg.add_define("USE_NUMBER")
        cg.add_define("USE_SENSOR_FILTER")
        cg.add_define("USE_MD5")
        cg.add_build_flag("-lcrypto")
        # Optional real ESP-DMX host object from the existing responder fixture.
        import os

        if obj := os.environ.get("DMX_HOST_COMMIT_LIB"):
            from pathlib import Path

            obj = Path(obj).resolve(strict=True)
            cg.add_build_flag(f"-Wl,{obj},--gc-sections")
            cg.add_build_flag("-DESP_DMX_V51_DIAGNOSTICS=1")
            cg.add_build_flag("-DDMX_HOST_COMMIT_TEST=1")
        if obj := os.environ.get("DMX_HOST_IDENTIFY_LIB"):
            from pathlib import Path

            obj = Path(obj).resolve(strict=True)
            include = Path(os.environ["DMX_HOST_IDENTIFY_INCLUDE"]).resolve(strict=True)
            cg.add_build_flag(f"-Wl,{obj},--gc-sections")
            cg.add_build_flag(f"-idirafter{include}")
            cg.add_build_flag("-DESP_DMX_V51_CONTROLS=1")
            cg.add_build_flag("-DDMX_HOST_IDENTIFY_TEST=1")
            cg.add_define("USE_DMX_RDM_IDENTIFY_AUTOMATION")
        cg.add_define("USE_OTA_STATE_LISTENER")
        cg.add_define("ESPHOME_OTA_GLOBAL_LISTENER_COUNT", 1)

    manifest.to_code = to_code_testing
