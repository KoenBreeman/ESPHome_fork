"""DMX UART configuration and code generation tests."""

from pathlib import Path
from unittest.mock import AsyncMock, patch

import pytest

from esphome import config
import esphome.codegen as cg
from esphome.components import dmx
import esphome.config_validation as cv
from esphome.core import CORE


def _validate(
    tmp_path: Path, dmx: dict, board: str = "esp32dev", **extra: object
) -> config.Config:
    CORE.config_path = tmp_path / "test.yaml"
    return config.validate_config(
        {
            "esphome": {"name": "test-dmx"},
            "esp32": {"board": board, "framework": {"type": "esp-idf"}},
            "dmx": {"id": "dmx_bus", "uart_num": 1, "tx_pin": 17, "rx_pin": 16} | dmx,
            **extra,
        },
        {},
    )


@pytest.mark.parametrize(
    ("board", "uart_num", "valid"),
    [
        ("esp32dev", 2, True),
        ("lolin_c3_mini", 1, True),
        ("lolin_c3_mini", 2, False),
        ("esp32-s3-devkitc-1", 2, True),
        ("esp32-c6-devkitc-1", 2, False),
    ],
)
def test_uart_chip_and_driver_limits(
    tmp_path: Path, board: str, uart_num: int, valid: bool
) -> None:
    pins = {"tx_pin": 21, "rx_pin": 20} if board == "lolin_c3_mini" else {}
    result = _validate(tmp_path, {"uart_num": uart_num} | pins, board=board)
    assert bool(result.errors) is not valid


def test_logger_uart_conflict(tmp_path: Path) -> None:
    result = _validate(tmp_path, {"uart_num": 0}, logger={"hardware_uart": "UART0"})
    assert any("conflicts with the logger" in str(err) for err in result.errors)


def test_usb_logger_does_not_conflict_with_uart_zero(tmp_path: Path) -> None:
    result = _validate(
        tmp_path,
        {"uart_num": 0, "tx_pin": 21, "rx_pin": 20},
        board="lolin_c3_mini",
        logger={"hardware_uart": "USB_SERIAL_JTAG"},
    )
    assert not result.errors


@pytest.mark.parametrize("bus_count", [0, 1, 2])
def test_c3_dmx_and_uart_configuration(tmp_path: Path, bus_count: int) -> None:
    buses = [
        {"id": f"bus_{index}", "tx_pin": 4 + index, "baud_rate": 9600}
        for index in range(bus_count)
    ]
    result = _validate(
        tmp_path,
        {"uart_num": 1, "tx_pin": 21, "rx_pin": 20},
        board="lolin_c3_mini",
        logger={"hardware_uart": "UART0"},
        uart=buses,
    )
    # Port exhaustion is handled by the UART component during setup.
    assert not result.errors


@pytest.mark.parametrize(("second_uart", "valid"), [(1, False), (2, True)])
def test_two_dmx_uart_claims(tmp_path: Path, second_uart: int, valid: bool) -> None:
    CORE.config_path = tmp_path / "test.yaml"
    result = config.validate_config(
        {
            "esphome": {"name": "test-dmx"},
            "esp32": {"board": "esp32dev", "framework": {"type": "esp-idf"}},
            "dmx": [
                {"id": "first_dmx", "uart_num": 1, "tx_pin": 17, "rx_pin": 16},
                {
                    "id": "second_dmx",
                    "uart_num": second_uart,
                    "tx_pin": 25,
                    "rx_pin": 26,
                },
            ],
        },
        {},
    )
    assert bool(result.errors) is not valid


@pytest.mark.asyncio
@pytest.mark.parametrize("uart_num", [0, 1, 2])
async def test_codegen_sets_uart_before_component_setup(uart_num: int) -> None:
    component = cg.MockObj("dmx_hub", "->")
    configuration = {
        "id": "dmx_hub",
        "tx_pin": 17,
        "rx_pin": 16,
        "uart_num": uart_num,
        "mode": dmx.MODE_RX,
        "tx_interval": cv.positive_time_period_milliseconds("25ms"),
    }
    with (
        patch.object(dmx.cg, "new_Pvariable", return_value=component),
        patch.object(dmx.cg, "register_component", AsyncMock()),
        patch.object(dmx, "add_idf_component"),
    ):
        await dmx.to_code(configuration)
    assert f"dmx_hub->set_uart_num({uart_num});" in str(CORE.cpp_main_section)
