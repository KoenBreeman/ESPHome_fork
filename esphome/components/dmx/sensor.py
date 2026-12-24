import esphome.codegen as cg
from esphome.components import number, sensor
import esphome.config_validation as cv
from esphome.const import (
    CONF_CHANNEL,
    CONF_INITIAL_VALUE,
    CONF_RESTORE_VALUE,
    ICON_BRIGHTNESS_5,
    STATE_CLASS_MEASUREMENT,
    UNIT_EMPTY,
)
import esphome.final_validate as fv
from esphome.types import ConfigType

from . import (
    CONF_DMX_ID,
    CONF_MODE,
    MODE_RX,
    DMXComponent,
    dmx_ns,
    register_channel_sensor,
    register_dynamic_channel_sensor,
)

DEPENDENCIES = ["dmx"]
AUTO_LOAD = ["number"]
CONF_DYNAMIC_CHANNEL = "dynamic_channel"
DMXChannelNumber = dmx_ns.class_("DMXChannelNumber", number.Number)
CHANNEL_RANGE = cv.int_range(min=1, max=512)
DYNAMIC_CHANNEL_SCHEMA = number.number_schema(DMXChannelNumber).extend(
    {
        cv.Optional(CONF_INITIAL_VALUE, default=1): CHANNEL_RANGE,
        cv.Optional(CONF_RESTORE_VALUE, default=False): cv.boolean,
    }
)


CONFIG_SCHEMA = cv.All(
    sensor.sensor_schema(
        unit_of_measurement=UNIT_EMPTY,
        icon=ICON_BRIGHTNESS_5,
        accuracy_decimals=0,
        state_class=STATE_CLASS_MEASUREMENT,
    ).extend(
        {
            cv.GenerateID(CONF_DMX_ID): cv.use_id(DMXComponent),
            cv.Optional(CONF_CHANNEL): CHANNEL_RANGE,
            cv.Optional(CONF_DYNAMIC_CHANNEL): DYNAMIC_CHANNEL_SCHEMA,
        }
    ),
    cv.has_exactly_one_key(CONF_CHANNEL, CONF_DYNAMIC_CHANNEL),
)


def _final_validate(config: ConfigType) -> ConfigType:
    hub_config = fv.get_declaring_config(config[CONF_DMX_ID])

    if hub_config.get(CONF_MODE, MODE_RX) != MODE_RX:
        raise cv.Invalid("dmx sensor requires hub mode 'rx', not 'tx'")

    return config


FINAL_VALIDATE_SCHEMA = _final_validate


async def to_code(config: ConfigType) -> None:
    var = await sensor.new_sensor(config)
    parent = await cg.get_variable(config[CONF_DMX_ID])

    if CONF_CHANNEL in config:
        cg.add(register_channel_sensor(parent, config[CONF_CHANNEL], var))
    else:
        dynamic = config[CONF_DYNAMIC_CHANNEL]
        channel_number = await number.new_number(
            dynamic,
            parent,
            dynamic[CONF_INITIAL_VALUE],
            dynamic[CONF_RESTORE_VALUE],
            min_value=1,
            max_value=512,
            step=1,
        )
        cg.add(register_dynamic_channel_sensor(parent, channel_number, var))
