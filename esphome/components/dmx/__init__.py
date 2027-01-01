import logging

from esphome import automation, pins
import esphome.codegen as cg
from esphome.components import logger, number, ota, sensor, switch, uart
from esphome.components.const import CONF_RTS_PIN
from esphome.components.esp32 import add_idf_component
from esphome.config_helpers import filter_source_files_from_defines
import esphome.config_validation as cv
from esphome.const import (
    CONF_ID,
    CONF_MODE,
    CONF_NAME,
    CONF_TRIGGER_ID,
    CONF_RX_PIN,
    CONF_TIMEOUT,
    CONF_TX_PIN,
)
import esphome.final_validate as fv

CODEOWNERS = ["@KoenBreeman"]
CONF_UART_NUM = "uart_num"
CONF_DMX_ID = "dmx_id"
CONF_TX_INTERVAL = "tx_interval"
CONF_RDM = "rdm"
CONF_RDM_IDENTIFY = "rdm_identify"
CONF_TARGETS = "targets"
CONF_ON_REQUEST = "on_request"
CONF_REQUEST = "request"
CONF_RESULT = "result"
CONF_RESPONSE_DELAY = "response_delay"
CONF_ENABLE_TIMEOUT = "enable_timeout"
CONF_RDM_PML = "rdm_pml"
CONF_RDM_UNIT_NUMBER = "rdm_unit_number"
CONF_RDM_COMMS = "rdm_comms_status"
CONF_RDM_STATUS = "rdm_status"
CONF_RDM_NETWORK = "rdm_network"
CONF_RDM_CONTROLLER = "rdm_controller"
CONF_IMMEDIATE_GET_RETRIES = "immediate_get_retries"
CONF_TRANSACTION_STATUS = "transaction_status"
CONF_INVENTORY_CAPACITY = "inventory_capacity"
CONF_TRANSACTION_SLOTS = "transaction_slots"
CONF_WIRE_COST_US = "wire_cost_us"
CONF_DISCOVERY_COST_US = "discovery_cost_us"
CONF_TRANSACTION_TIMEOUT = "transaction_timeout"
CONF_SCAN_TIMEOUT = "scan_timeout"
CONF_SCAN_BUDGET = "scan_budget"
CONF_ENTITIES = "entities"
CONF_UID = "uid"
CONF_SUB_DEVICE = "sub_device"
CONF_UPDATE_INTERVAL = "update_interval"
CONF_ENTITY_TYPE = "type"
CONF_INTERFACE = "interface"
CONF_INTERFACE_ID = "interface_id"
CONF_HARDWARE_TYPE = "hardware_type"
CONF_INTERFACE_LABEL = "interface_label"
CONF_REFRESH_INTERVAL = "refresh_interval"


def _rdm_network_period(value):
    if not 250 <= value.total_milliseconds <= 60000:
        raise cv.Invalid("RDM network refresh interval must be 250ms–60s")
    return value


def _rdm_network_label(value):
    value = cv.string_strict(value)
    if not value or len(value) > 32 or not value.isascii() or not value.isprintable():
        raise cv.Invalid("RDM network label must be 1–32 printable ASCII bytes")
    return value

CONF_PML_MANUFACTURER = "manufacturer_id"
CONF_PML_VERSION = "version"
CONF_AUTONOMOUS_TX = "autonomous_tx"
CONF_RESOLUTION = "resolution"


def word_resolution(config):
    return config.get(CONF_RESOLUTION, 8) == 16


def validate_word_channel(config, key):
    if word_resolution(config) and (key not in config or config[key] >= 512):
        raise cv.Invalid("16-bit DMX requires a fixed coarse channel 1–511; fine is coarse + 1", [key])
    return config

DEPENDENCIES = ["esp32"]
def AUTO_LOAD(config):
    loads = ["uart"]
    configs = config if isinstance(config, list) else [config]
    domains = {
        "address_sensor": "sensor",
        "personality_sensor": "sensor",
        "address_number": "number",
        "identify_switch": "switch",
    }
    required = set()
    for item in configs:
        if CONF_RDM_CONTROLLER in item:
            controller = item[CONF_RDM_CONTROLLER]
            if CONF_DOWNSTREAM_INVENTORY in controller or any(
                CONF_TRANSACTION_STATUS in entity for entity in controller[CONF_ENTITIES]
            ):
                required.add("sensor")
            required.update(
                domains[entity[CONF_ENTITY_TYPE]]
                for entity in controller[CONF_ENTITIES]
            )
    loads.extend(sorted(required))
    return loads
MULTI_CONF = True
DOMAIN = "dmx"
_LOGGER = logging.getLogger(__name__)

MODE_RX = "rx"
MODE_TX = "tx"
RDM_MAX_CHANNELS = 512

dmx_ns = cg.esphome_ns.namespace("dmx")
DMXComponent = dmx_ns.class_("DMXComponent", cg.Component)
DMXMode = dmx_ns.enum("DMXMode", is_class=True)
DMXStaticController = dmx_ns.class_("DMXStaticController")
DMXRdmPersonalitySensor = dmx_ns.class_("DMXRdmPersonalitySensor", sensor.Sensor)
DMXRdmAddressSensor = dmx_ns.class_("DMXRdmAddressSensor", sensor.Sensor)
DMXRdmAddressNumber = dmx_ns.class_("DMXRdmAddressNumber", number.Number)
DMXRdmIdentifySwitch = dmx_ns.class_("DMXRdmIdentifySwitch", switch.Switch)
DMXIdentifyTrigger = dmx_ns.class_("DMXIdentifyTrigger", automation.Trigger)
DMXIdentifyAutomationOwner = dmx_ns.class_("DMXIdentifyAutomationOwner")
DMXIdentifyConfirmAction = dmx_ns.class_("DMXIdentifyConfirmAction", automation.Action)
IdentifyRequest = dmx_ns.struct("DMXIdentifyRequest")


def _identify_response_delay(value):
    value = cv.positive_time_period_milliseconds(value)
    if not 1 <= value.total_milliseconds <= 6553500:
        raise cv.Invalid("Identify ACK_TIMER estimate must be 1ms–6553.5s")
    return value


_IDENTIFY_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(DMXIdentifyAutomationOwner),
        cv.Optional(CONF_RESPONSE_DELAY, default="100ms"): _identify_response_delay,
        cv.Optional(CONF_ENABLE_TIMEOUT, default=False): cv.boolean,
        cv.Required(CONF_TARGETS): cv.All(
            cv.ensure_list(
                cv.Schema(
                    {
                        cv.Required(CONF_SUB_DEVICE): cv.int_range(min=0, max=512),
                        cv.Required(CONF_ON_REQUEST): automation.validate_automation(
                            {
                                cv.GenerateID(CONF_TRIGGER_ID): cv.declare_id(
                                    DMXIdentifyTrigger
                                ),
                            },
                            single=True,
                        ),
                    }
                )
            ),
            cv.Length(min=1, max=513),
        ),
    }
)


@automation.register_action(
    "dmx.identify.confirm",
    DMXIdentifyConfirmAction,
    cv.Schema(
        {
            cv.Required(CONF_DMX_ID): cv.use_id(DMXComponent),
            cv.Required(CONF_REQUEST): cv.lambda_,
            cv.Required(CONF_RESULT): cv.one_of(
                "success", "rejected", "uncertain", "rolled_back", lower=True
            ),
        }
    ),
    synchronous=True,
)
async def identify_confirm_to_code(config, action_id, template_arg, args):
    parent = await cg.get_variable(config[CONF_DMX_ID])
    var = cg.new_Pvariable(action_id, template_arg, parent)
    request = await cg.process_lambda(
        config[CONF_REQUEST], args, return_type=IdentifyRequest
    )
    cg.add(var.set_request(request))
    result = config[CONF_RESULT]
    if result == "rolled_back":
        cg.add(var.set_rollback(True))
    else:
        cg.add(var.set_result(cg.RawExpression(f"V51_IDENTIFY_RESULT_{result.upper()}")))
    return var


def _controller_uid(value):
    value = cv.string_strict(value)
    try:
        manufacturer, device = value.split(":")
        if len(manufacturer) != 4 or len(device) != 8 or any(c not in "0123456789abcdefABCDEF" for c in manufacturer + device):
            raise ValueError
        uid = int(manufacturer + device, 16)
    except ValueError as exc:
        raise cv.Invalid("UID must be XXXX:XXXXXXXX in hexadecimal") from exc
    if not 0 < uid < 0xFFFFFFFFFFFF or uid & 0xFFFFFFFF == 0xFFFFFFFF or uid >> 32 == 0xFFFF:
        raise cv.Invalid("Controller UID must be unicast")
    return uid


_CONTROLLER_BINDING = {
    cv.Required(CONF_UID): _controller_uid,
    cv.Optional(CONF_SUB_DEVICE, default=0): cv.int_range(min=0, max=512),
    cv.Optional(CONF_UPDATE_INTERVAL, default="2s"): cv.All(
        cv.positive_time_period_milliseconds, _rdm_network_period
    ),
    cv.Optional(CONF_IMMEDIATE_GET_RETRIES, default=0): cv.int_range(min=0, max=3),
    cv.Optional(CONF_TRANSACTION_STATUS): sensor.sensor_schema(
        accuracy_decimals=0, icon="mdi:state-machine"
    ),
}
_CONTROLLER_ENTITIES = cv.typed_schema({
    "personality_sensor": sensor.sensor_schema(
        DMXRdmPersonalitySensor, accuracy_decimals=0
    ).extend(_CONTROLLER_BINDING),
    "address_sensor": sensor.sensor_schema(DMXRdmAddressSensor, accuracy_decimals=0    ).extend(_CONTROLLER_BINDING),
    "address_number": number.number_schema(DMXRdmAddressNumber).extend(_CONTROLLER_BINDING),
    "identify_switch": switch.switch_schema(DMXRdmIdentifySwitch, block_inverted=True, default_restore_mode="DISABLED").extend(_CONTROLLER_BINDING),
}, key=CONF_ENTITY_TYPE)
CONF_DOWNSTREAM_INVENTORY = "downstream_inventory"
_INVENTORY_SCHEMA = cv.Schema({
    cv.Required("endpoint"): cv.int_range(min=1, max=0xF9FF),
    cv.Required("responder_count"): sensor.sensor_schema(
        accuracy_decimals=0, icon="mdi:counter"
    ),
})
_CONTROLLER_SCHEMA = cv.Schema({
    cv.GenerateID(): cv.declare_id(DMXStaticController),
    cv.Optional(CONF_DOWNSTREAM_INVENTORY): _INVENTORY_SCHEMA,
    cv.Required(CONF_INVENTORY_CAPACITY): cv.int_range(min=1, max=512),
    cv.Optional(CONF_TRANSACTION_SLOTS, default=4): cv.int_range(min=1, max=16),
    cv.Required(CONF_WIRE_COST_US): cv.int_range(min=1, max=1000000),
    cv.Required(CONF_DISCOVERY_COST_US): cv.int_range(min=1, max=1000000),
    cv.Optional(CONF_TRANSACTION_TIMEOUT, default="2s"): cv.All(
        cv.positive_time_period_milliseconds, _rdm_network_period
    ),
    cv.Optional(CONF_SCAN_TIMEOUT, default="60s"): cv.All(
        cv.positive_time_period_milliseconds, _rdm_network_period
    ),
    cv.Optional(CONF_SCAN_BUDGET, default=4096): cv.int_range(min=1, max=65535),
    cv.Required(CONF_ENTITIES): cv.All(cv.ensure_list(_CONTROLLER_ENTITIES), cv.Length(min=1, max=512)),
})

FILTER_SOURCE_FILES = filter_source_files_from_defines({"dmx_light.cpp": "USE_LIGHT"})

MODE_TO_ENUM = {
    MODE_RX: DMXMode.DMX_MODE_RX,
    MODE_TX: DMXMode.DMX_MODE_TX,
}

register_channel_sensor = cg.slot_list(
    "DMX_STATIC_SENSOR_COUNT",
    "register_channel_sensor",
    DOMAIN,
)

register_word_sensor = cg.slot_list(
    "DMX_WORD_SENSOR_COUNT",
    "register_word_sensor",
    DOMAIN,
)

register_dynamic_channel_sensor = cg.slot_list(
    "DMX_DYNAMIC_SENSOR_COUNT",
    "register_dynamic_channel_sensor",
    DOMAIN,
)

TX_NUMBER_PUBLISHER = cg.HubFunction(
    "tx_number",
    cg.void,
    [(cg.uint8.operator("const").operator("ptr"), "values")],
    define="USE_DMX_TX_NUMBER_PUBLISHER",
)
TX_VALUES = TX_NUMBER_PUBLISHER.param("values")

# Platform domain -> function returning (channel, config_path) claims.
_CHANNEL_CLAIM_EXTRACTORS = {}


def register_channel_claims(domain, extractor):
    """Register a function that extracts DMX channel claims from a platform config."""
    _CHANNEL_CLAIM_EXTRACTORS[domain] = extractor


def _claim_label(domain, entry, path):
    """Describe the entry that owns a claim, e.g. light 'B'."""
    owner = entry
    for key in path[:-1]:
        owner = owner[key]
    return f"{domain} '{owner.get(CONF_NAME) or owner.get(CONF_ID)}'"


def validate_unique_channels(config):
    """Reject DMX channels claimed more than once on the hub of this entry."""
    hub_id = config[CONF_DMX_ID]
    claims = {}

    for domain, extractor in _CHANNEL_CLAIM_EXTRACTORS.items():
        entries = fv.platform_entries(
            domain=domain,
            platform=DOMAIN,
            match={CONF_DMX_ID: hub_id},
        )

        for entry in entries:
            for channel, path in extractor(entry):
                claims.setdefault(channel, []).append((domain, entry, path))

    for channel, claimants in claims.items():
        own = [claim for claim in claimants if claim[1] is config]
        if len(claimants) > 1 and own:
            names = " and ".join(_claim_label(*claim) for claim in claimants)
            raise cv.Invalid(
                f"DMX channel {channel} is used more than once on this hub: {names}",
                own[-1][2],
            )

    return config


CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(DMXComponent),
        cv.Required(CONF_TX_PIN): pins.internal_gpio_pin_number,
        cv.Required(CONF_RX_PIN): pins.internal_gpio_input_pin_number,
        cv.Optional(CONF_RTS_PIN): pins.internal_gpio_pin_number,
        cv.Optional(CONF_UART_NUM, default=1): cv.int_range(min=0, max=2),
        cv.Optional(CONF_MODE, default=MODE_RX): cv.one_of(
            MODE_RX, MODE_TX, lower=True
        ),
        cv.Optional(
            CONF_TX_INTERVAL, default="25ms"
        ): cv.positive_time_period_milliseconds,
        cv.Optional(CONF_TIMEOUT): cv.positive_time_period_milliseconds,
        cv.Optional(CONF_AUTONOMOUS_TX, default=False): cv.boolean,
        cv.Optional(CONF_RDM): cv.boolean,
        cv.Optional(CONF_RDM_IDENTIFY): _IDENTIFY_SCHEMA,
        cv.Optional(CONF_RDM_UNIT_NUMBER): cv.uint32_t,
        cv.Optional(CONF_RDM_COMMS, default=False): cv.boolean,
        cv.Optional(CONF_RDM_STATUS, default=False): cv.boolean,
        cv.Optional(CONF_RDM_CONTROLLER): _CONTROLLER_SCHEMA,
        cv.Optional(CONF_RDM_NETWORK): cv.Schema({
            cv.Required(CONF_INTERFACE): cv.one_of("wifi", "ethernet", lower=True),
            cv.Required(CONF_INTERFACE_ID): cv.int_range(min=1, max=0xFFFFFF00),
            cv.Required(CONF_HARDWARE_TYPE): cv.int_range(min=1, max=65535),
            cv.Required(CONF_INTERFACE_LABEL): _rdm_network_label,
            cv.Optional(CONF_REFRESH_INTERVAL, default="1s"): cv.All(
                cv.positive_time_period_milliseconds, _rdm_network_period
            ),
        }),
        cv.Optional(CONF_RDM_PML): cv.Schema(
            {
                cv.Required(CONF_PML_MANUFACTURER): cv.int_range(min=1, max=65534),
                cv.Required(CONF_PML_VERSION): cv.int_range(min=0, max=65535),
            }
        ),
    }
).extend(cv.COMPONENT_SCHEMA)


def _final_validate(config) -> None:
    full_config = fv.full_config.get()
    uart_num = config[CONF_UART_NUM]

    uart.validate_uart_num(uart_num)

    mode = config[CONF_MODE]
    if mode != MODE_TX and config.get(CONF_AUTONOMOUS_TX, False):
        raise cv.Invalid("Autonomous TX requires TX mode", [CONF_AUTONOMOUS_TX])
    if mode == MODE_TX and config.get(CONF_RDM, False):
        raise cv.Invalid("RDM is only supported in RX mode", [CONF_RDM])

    if CONF_RDM_IDENTIFY in config:
        if mode != MODE_RX or not config.get(CONF_RDM, True):
            raise cv.Invalid("Local Identify requires an RX RDM responder", [CONF_RDM_IDENTIFY])
        esp_components = full_config["esp32"].get("framework", {}).get("components", [])
        if not any(item[CONF_NAME] == "esp_dmx" for item in esp_components):
            raise cv.Invalid(
                "Local Identify requires an esp_dmx v5-next override in esp32.framework.components",
                [CONF_RDM_IDENTIFY],
            )
        channels = fv.platform_entries(
            domain="sensor", platform=DOMAIN, match={CONF_DMX_ID: config[CONF_ID]}
        )
        seen = set()
        for i, target in enumerate(config[CONF_RDM_IDENTIFY][CONF_TARGETS]):
            sd = target[CONF_SUB_DEVICE]
            path = [CONF_RDM_IDENTIFY, CONF_TARGETS, i, CONF_SUB_DEVICE]
            if sd in seen:
                raise cv.Invalid("Duplicate local Identify target", path)
            if sd > len(channels):
                raise cv.Invalid("Local Identify target has no configured RDM sub-device", path)
            if config[CONF_RDM_IDENTIFY][CONF_ENABLE_TIMEOUT] and (
                automation.has_non_synchronous_actions(target[CONF_ON_REQUEST])
            ):
                raise cv.Invalid(
                    "Identify timeout requires inline confirmation; deferring actions are not supported",
                    [CONF_RDM_IDENTIFY, CONF_TARGETS, i, CONF_ON_REQUEST],
                )
            seen.add(sd)

    if CONF_RDM_CONTROLLER in config:
        c = config[CONF_RDM_CONTROLLER]
        if mode != MODE_TX or config.get(CONF_RDM, False) or config.get(CONF_AUTONOMOUS_TX):
            raise cv.Invalid("RDM controller requires legacy TX without RDM responder or autonomous TX", [CONF_RDM_CONTROLLER])
        if max(c[CONF_WIRE_COST_US], c[CONF_DISCOVERY_COST_US]) >= config[CONF_TX_INTERVAL].total_milliseconds * 1000:
            raise cv.Invalid("RDM action cost must fit TX interval; hardware slack must also be validated", [CONF_RDM_CONTROLLER])
        uids = {i[CONF_UID] for i in c[CONF_ENTITIES]}
        if len(uids) > c[CONF_INVENTORY_CAPACITY]:
            raise cv.Invalid("Controller inventory smaller than configured UID set", [CONF_RDM_CONTROLLER])
        claims = set()
        for index, i in enumerate(c[CONF_ENTITIES]):
            if i[CONF_IMMEDIATE_GET_RETRIES] and CONF_DOWNSTREAM_INVENTORY in c:
                raise cv.Invalid(
                    "Immediate GET retries require a direct controller binding without downstream_inventory",
                    [CONF_RDM_CONTROLLER, CONF_ENTITIES, index, CONF_IMMEDIATE_GET_RETRIES],
                )
            pid = {"identify_switch": 0x1000, "personality_sensor": 0x00E0}.get(i[CONF_ENTITY_TYPE], 0x00F0)
            claim = (i[CONF_UID], i[CONF_SUB_DEVICE], pid)
            if claim in claims:
                raise cv.Invalid("Duplicate static RDM entity binding", [CONF_RDM_CONTROLLER, CONF_ENTITIES])
            claims.add(claim)
    if CONF_RDM_NETWORK in config:
        if mode != MODE_RX or not config.get(CONF_RDM, True):
            raise cv.Invalid("RDM network requires RX mode with RDM enabled", [CONF_RDM_NETWORK])
        if config[CONF_RDM_NETWORK][CONF_INTERFACE] not in full_config:
            raise cv.Invalid("Selected network component is not configured", [CONF_RDM_NETWORK, CONF_INTERFACE])

    if CONF_RDM_UNIT_NUMBER in config and (mode != MODE_RX or not config.get(CONF_RDM, True)):
        raise cv.Invalid("UNIT_NUMBER requires RX and RDM", [CONF_RDM_UNIT_NUMBER])

    if config.get(CONF_RDM_COMMS) and (mode != MODE_RX or not config.get(CONF_RDM, True)):
        raise cv.Invalid("COMMS_STATUS requires RX and RDM", [CONF_RDM_COMMS])

    if config.get(CONF_RDM_STATUS) and (
        mode != MODE_RX or not config.get(CONF_RDM, True) or CONF_TIMEOUT not in config
    ):
        raise cv.Invalid("RDM status requires RX, RDM and a positive timeout", [CONF_RDM_STATUS])

    if CONF_RDM_PML in config and (mode != MODE_RX or not config.get(CONF_RDM, True)):
        raise cv.Invalid("RDM PML requires RX mode with RDM enabled", [CONF_RDM_PML])

    if mode == MODE_RX and config.get(CONF_RDM, True):
        channels = fv.platform_entries(
            domain="sensor", platform=DOMAIN, match={CONF_DMX_ID: config[CONF_ID]}
        )
        if CONF_RDM_PML in config and not channels:
            raise cv.Invalid("RDM PML requires at least one RX channel", [CONF_RDM_PML])
        if len(channels) > RDM_MAX_CHANNELS:
            raise cv.Invalid(
                f"RDM supports at most {RDM_MAX_CHANNELS} RX sensor sub-devices "
                f"per DMX hub (configured {len(channels)})",
                [CONF_RDM],
            )

    if mode == MODE_TX and CONF_RTS_PIN not in config:
        _LOGGER.warning(
            "dmx: transmitter mode without rts_pin — direction is controlled by "
            "the transceiver (OK for M5 Unit DMX; boards with DE/RE should set rts_pin)"
        )

    logger_uart = logger.serial_hardware_uart()
    if logger_uart is not None and logger_uart == f"UART{uart_num}":
        raise cv.Invalid(
            f"uart_num: {uart_num} conflicts with the logger hardware UART. "
            f"Choose a different uart_num, or set logger baud_rate: 0 / "
            f"hardware_uart to a USB option.",
            [CONF_UART_NUM],
        )

    claimed = full_config.data.setdefault("dmx_uart_ports", set())
    if uart_num in claimed:
        raise cv.Invalid(
            f"uart_num: {uart_num} is already used by another dmx instance.",
            [CONF_UART_NUM],
        )
    claimed.add(uart_num)


FINAL_VALIDATE_SCHEMA = _final_validate


def _dmx_idf_features(flags):
    enabled = {flag[2:].removesuffix("=1") for flag in flags if flag.startswith("-DESP_DMX_")}
    features = {
        "V51_SESSION": ("V51_SESSION",),
        "V51_OWNER": ("V51_SESSION", "V51_OWNER"),
        "V52_NETWORK": ("V51_SESSION", "V52_NETWORK"),
        "V53_OTA": ("V53_TRANSFER_CORE",),
        "V54_ROUTE": ("V51_SESSION", "V51_OWNER", "V54_INVENTORY_CORE"),
    }
    return sorted({
        "ESP_DMX_ENABLE_" + option
        for flag, options in features.items()
        if "ESP_DMX_" + flag in enabled
        for option in options
    })


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)

    cg.add(var.set_tx_pin(config[CONF_TX_PIN]))
    cg.add(var.set_rx_pin(config[CONF_RX_PIN]))
    cg.add_optional(var.set_rts_pin, config.get(CONF_RTS_PIN))
    cg.add(var.set_uart_num(config[CONF_UART_NUM]))
    cg.add(var.set_mode(MODE_TO_ENUM[config[CONF_MODE]]))
    cg.add(var.set_tx_interval(config[CONF_TX_INTERVAL].total_milliseconds))
    if config.get(CONF_AUTONOMOUS_TX):
        cg.add(var.set_autonomous_tx(True))
        ota.request_ota_state_listeners()
    if timeout := config.get(CONF_TIMEOUT):
        cg.add(var.set_rx_timeout(timeout.total_milliseconds))
    cg.add(var.set_rdm_enabled(config.get(CONF_RDM, config[CONF_MODE] == MODE_RX)))

    if identify := config.get(CONF_RDM_IDENTIFY):
        cg.add_define("USE_DMX_RDM_IDENTIFY_AUTOMATION")
        cg.add_cmake_arg("ESP_DMX_ENABLE_V51_SESSION", "ON")
        cg.add_cmake_arg("ESP_DMX_ENABLE_V51_CONTROLS", "ON")
        targets = sorted(identify[CONF_TARGETS], key=lambda target: target[CONF_SUB_DEVICE])
        owner = cg.new_Pvariable(identify[CONF_ID], cg.TemplateArguments(len(targets)))
        for index, target in enumerate(targets):
            conf = target[CONF_ON_REQUEST]
            trigger = cg.new_Pvariable(conf[CONF_TRIGGER_ID], var, identify[CONF_ENABLE_TIMEOUT])
            cg.add(owner.set_target(index, target[CONF_SUB_DEVICE], trigger))
            await automation.build_automation(
                trigger, [(cg.bool_, "active"), (IdentifyRequest, "request")], conf
            )
        cg.add(owner.install(var, identify[CONF_RESPONSE_DELAY].total_milliseconds,
                             identify[CONF_ENABLE_TIMEOUT]))

    if config.get(CONF_RDM_COMMS) or CONF_RDM_UNIT_NUMBER in config:
        cg.add_cmake_arg("ESP_DMX_ENABLE_V51_DIAGNOSTICS", "ON")
        cg.add_build_flag("-DESP_DMX_V51_DIAGNOSTICS=1")
    if CONF_RDM_UNIT_NUMBER in config:
        cg.add(var.set_rdm_unit_number(config[CONF_RDM_UNIT_NUMBER]))
    if config.get(CONF_RDM_COMMS):
        cg.add(var.set_rdm_comms(True))

    if config.get(CONF_RDM_STATUS):
        cg.add_cmake_arg("ESP_DMX_ENABLE_V51_STATUS", "ON")
        cg.add(var.set_rdm_status(True))
    # Application -D flags alone cannot select IDF component sources.
    # This profile is also used by RX gateways without rdm_controller YAML.
    from esphome.core import CORE

    for option in _dmx_idf_features(CORE.config["esphome"].get("build_flags", [])):
        cg.add_cmake_arg(option, "ON")

    if CONF_RDM_NETWORK in config:
        n = config[CONF_RDM_NETWORK]
        # Reserve one slot on the configured owner, even on dual-interface nodes.
        if n[CONF_INTERFACE] == "ethernet":
            from esphome.components import ethernet

            ethernet.request_ethernet_ip_state_listener()
            cg.add_define("USE_DMX_ETH_IP_EVENTS")
        else:
            from esphome.components import wifi

            wifi.request_wifi_ip_state_listener()
            cg.add_define("USE_DMX_WIFI_IP_EVENTS")
        cg.add_define("USE_DMX_RDM_NETWORK")
        cg.add_cmake_arg("ESP_DMX_ENABLE_V51_SESSION", "ON")
        cg.add_cmake_arg("ESP_DMX_ENABLE_V52_NETWORK", "ON")
        cg.add(var.set_rdm_network(
            n[CONF_INTERFACE] == "ethernet", n[CONF_INTERFACE_ID],
            n[CONF_HARDWARE_TYPE], n[CONF_INTERFACE_LABEL],
            n[CONF_REFRESH_INTERVAL].total_milliseconds,
        ))

    if CONF_RDM_PML in config:
        pml = config[CONF_RDM_PML]
        cg.add_cmake_arg("ESP_DMX_ENABLE_V51_PML", "ON")
        cg.add(var.set_rdm_pml(pml[CONF_PML_MANUFACTURER], pml[CONF_PML_VERSION]))

    if CONF_RDM_CONTROLLER in config:
        c = config[CONF_RDM_CONTROLLER]
        cg.add_define("USE_DMX_RDM_CONTROLLER")
        cg.add_cmake_arg("ESP_DMX_ENABLE_V51_SESSION", "ON")
        cg.add_cmake_arg("ESP_DMX_ENABLE_V51_OWNER", "ON")
        controller = cg.new_Pvariable(c[CONF_ID])
        cg.add(controller.configure(
            c[CONF_INVENTORY_CAPACITY], c[CONF_TRANSACTION_SLOTS],
            c[CONF_WIRE_COST_US], c[CONF_DISCOVERY_COST_US],
            c[CONF_TRANSACTION_TIMEOUT].total_milliseconds,
            c[CONF_SCAN_TIMEOUT].total_milliseconds, c[CONF_SCAN_BUDGET],
        ))
        if CONF_DOWNSTREAM_INVENTORY in c:
            inventory = c[CONF_DOWNSTREAM_INVENTORY]
            cg.add_cmake_arg("ESP_DMX_ENABLE_V54_INVENTORY_CORE", "ON")
            cg.add_build_flag("-DESP_DMX_V54_ROUTE")
            counter = await sensor.new_sensor(inventory["responder_count"])
            cg.add(controller.configure_inventory(inventory["endpoint"], counter))
        for item in c[CONF_ENTITIES]:
            kind = item[CONF_ENTITY_TYPE]
            if kind in ("address_sensor", "personality_sensor"):
                entity = await sensor.new_sensor(item)
            elif kind == "address_number":
                entity = await number.new_number(item, min_value=1, max_value=512, step=1)
            else:
                entity = await switch.new_switch(item)
            cg.add(entity.configure(
                item[CONF_UID], item[CONF_SUB_DEVICE],
                item[CONF_UPDATE_INTERVAL].total_milliseconds, item[CONF_IMMEDIATE_GET_RETRIES],
            ))
            if CONF_TRANSACTION_STATUS in item:
                terminal = await sensor.new_sensor(item[CONF_TRANSACTION_STATUS])
                cg.add(entity.set_terminal_sensor(terminal))
            cg.add(controller.add(entity))
        cg.add(var.set_static_controller(controller))

    add_idf_component(
        name="esp_dmx",
        repo="https://github.com/KoenBreeman/esp_dmx.git",
        # Test candidate; release tag only after review and hardware validation.
        ref="791f135ff056286979f97c5ecdae488588de55e5",
    )
