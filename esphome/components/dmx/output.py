import esphome.codegen as cg
from esphome.components import output
import esphome.config_validation as cv
from esphome.const import CONF_CHANNEL, CONF_ID
import esphome.final_validate as fv
from esphome.types import ConfigType

from . import (
    CONF_DMX_ID,
    CONF_MODE,
    CONF_RESOLUTION,
    MODE_RX,
    MODE_TX,
    DMXComponent,
    register_channel_claims,
    validate_unique_channels,
    validate_word_channel,
    word_resolution,
)

DEPENDENCIES = ["dmx"]

CONFIG_SCHEMA = output.FLOAT_OUTPUT_SCHEMA.extend(
    {
        cv.Required(CONF_ID): cv.declare_id(output.ApplyFloatOutput),
        cv.GenerateID(CONF_DMX_ID): cv.use_id(DMXComponent),
        cv.Required(CONF_CHANNEL): cv.int_range(min=1, max=512),
        cv.Optional(CONF_RESOLUTION): cv.one_of(8, 16, int=True),
    }
)


def _output_channel_claims(config):
    return [
        (config[CONF_CHANNEL] + offset, [CONF_CHANNEL])
        for offset in range(2 if word_resolution(config) else 1)
    ]


register_channel_claims("output", _output_channel_claims)


def _final_validate(config: ConfigType) -> ConfigType:
    hub_config = fv.get_declaring_config(config[CONF_DMX_ID])

    if hub_config.get(CONF_MODE, MODE_RX) != MODE_TX:
        raise cv.Invalid(
            "dmx output requires hub mode 'tx', not 'rx'",
            [CONF_DMX_ID],
        )

    return validate_word_channel(config, CONF_CHANNEL)


FINAL_VALIDATE_SCHEMA = cv.All(
    _final_validate,
    validate_unique_channels,
)


async def to_code(config: ConfigType) -> None:
    hub = await cg.get_variable(config[CONF_DMX_ID])
    word = word_resolution(config)
    if word:
        cg.add_define("USE_DMX_WORD_TX")
    await output.sub_float_outputs(config, parent=hub).create(
        config, None, config[CONF_CHANNEL],
        apply="set_word_level(index, state)" if word else "set_slot_level(index, state)",
    )
