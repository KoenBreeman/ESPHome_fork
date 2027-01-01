from dataclasses import replace

from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import number
import esphome.config_validation as cv
from esphome.const import CONF_CHANNEL, CONF_CHANNELS, ICON_BRIGHTNESS_5, UNIT_EMPTY
from esphome.core.entity_helpers import SubEntities
import esphome.final_validate as fv

from . import (
    CONF_DMX_ID,
    CONF_MODE,
    CONF_RESOLUTION,
    MODE_RX,
    MODE_TX,
    TX_NUMBER_PUBLISHER,
    TX_VALUES,
    DMXComponent,
    register_channel_claims,
    validate_unique_channels,
    validate_word_channel,
    word_resolution,
)

DEPENDENCIES = ["dmx"]

DMX_APPLY_ENTITY = replace(
    number.APPLY_ENTITY,
    publish="entity->publish_state(roundf(value));",
)

CHANNEL_SCHEMA = number.number_schema(
    number.ApplyNumber,
    unit_of_measurement=UNIT_EMPTY,
    icon=ICON_BRIGHTNESS_5,
).extend(
    {
        cv.Required(CONF_CHANNEL): cv.int_range(min=1, max=512),
        cv.Optional(CONF_RESOLUTION): cv.one_of(8, 16, int=True),
    }
)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_DMX_ID): cv.use_id(DMXComponent),
        cv.Required(CONF_CHANNELS): cv.ensure_list(CHANNEL_SCHEMA),
    }
)


def _number_channel_claims(config):
    return [
        (channel_config[CONF_CHANNEL] + offset, [CONF_CHANNELS, index, CONF_CHANNEL])
        for index, channel_config in enumerate(config[CONF_CHANNELS])
        for offset in range(2 if word_resolution(channel_config) else 1)
    ]


register_channel_claims("number", _number_channel_claims)


def _final_validate(config):
    hub_config = fv.get_declaring_config(config[CONF_DMX_ID])

    if hub_config.get(CONF_MODE, MODE_RX) != MODE_TX:
        raise cv.Invalid(
            "dmx number requires hub mode 'tx', not 'rx'",
            [CONF_DMX_ID],
        )

    for ch in config[CONF_CHANNELS]:
        validate_word_channel(ch, CONF_CHANNEL)
    return config


FINAL_VALIDATE_SCHEMA = cv.All(
    _final_validate,
    validate_unique_channels,
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_DMX_ID])
    numbers = SubEntities(
        number.new_number,
        config,
        parent,
        DMX_APPLY_ENTITY,
    )

    for channel_config in config[CONF_CHANNELS]:
        channel = channel_config[CONF_CHANNEL]

        word = word_resolution(channel_config)
        if word:
            cg.add_define("USE_DMX_WORD_TX")
        number_var = await numbers.create(
            channel_config,
            None,
            apply=f"set_word({channel}, value)" if word else f"set_slot({channel}, roundf(value))",
            publish="after",
            min_value=0,
            max_value=65535 if word else 255,
            step=1,
        )

        value = TX_VALUES[channel]
        if word:
            value = value * 256 + TX_VALUES[channel + 1]
        TX_NUMBER_PUBLISHER.add(parent, parent_ref(number_var).publish_state(value))
