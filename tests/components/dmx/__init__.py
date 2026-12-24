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
        resource for resource in manifest.resources if resource.resource != "dmx.cpp"
    ]

    async def to_code_testing(config: ConfigType) -> None:
        cg.add_build_flag(f"-I{CORE.relative_src_path('dmx', '__sdk')}")
        cg.add_build_flag(f"-idirafter{CORE.config_path.parent.parent.parent}")
        cg.add_define("USE_SENSOR")
        cg.add_define("USE_NUMBER")
        cg.add_define("USE_SENSOR_FILTER")
        cg.add_define("USE_MD5")
        cg.add_build_flag("-lcrypto")
        cg.add_define("USE_OTA_STATE_LISTENER")
        cg.add_define("ESPHOME_OTA_GLOBAL_LISTENER_COUNT", 1)

    manifest.to_code = to_code_testing
