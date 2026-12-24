"""Configuration validation tests for DMX."""

from pathlib import Path
from unittest.mock import AsyncMock, patch

import pytest

from esphome import config
import esphome.codegen as cg
from esphome.components.dmx import number as dmx_number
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
    ("mode", "rdm", "valid"),
    [
        ("rx", None, True),
        ("rx", True, True),
        ("rx", False, True),
        ("tx", None, True),
        ("tx", False, True),
        ("tx", True, False),
    ],
)
def test_rdm_mode(tmp_path: Path, mode: str, rdm: bool | None, valid: bool) -> None:
    dmx = {"mode": mode}
    if rdm is not None:
        dmx["rdm"] = rdm
    result = _validate(tmp_path, dmx)
    if valid:
        assert not result.errors
    else:
        assert any(
            "RDM is only supported in RX mode" in str(err) for err in result.errors
        )


@pytest.mark.parametrize("ms", [1, 10, 22, 23, 25, 1000, 5000])
def test_autonomous_tx_interval(tmp_path: Path, ms: int) -> None:
    result = _validate(
        tmp_path, {"mode": "tx", "autonomous_tx": True, "tx_interval": f"{ms}ms"}
    )
    assert not result.errors


def test_autonomous_rx_rejected(tmp_path: Path) -> None:
    result = _validate(tmp_path, {"mode": "rx", "autonomous_tx": True})
    assert any("Autonomous TX requires TX mode" in str(err) for err in result.errors)


@pytest.mark.parametrize(("uart_num", "valid"), [(2, True), (3, False)])
def test_esp_dmx_uart_limit(tmp_path: Path, uart_num: int, valid: bool) -> None:
    result = _validate(tmp_path, {"uart_num": uart_num})
    assert bool(result.errors) is not valid


def test_chip_uart_limit(tmp_path: Path) -> None:
    result = _validate(
        tmp_path, {"uart_num": 2, "tx_pin": 21, "rx_pin": 20}, board="lolin_c3_mini"
    )
    assert any("not available on ESP32C3" in str(err) for err in result.errors)


def test_duplicate_channels_across_platforms(tmp_path: Path) -> None:
    result = _validate(
        tmp_path,
        {"mode": "tx"},
        light=[
            {
                "platform": "dmx",
                "name": "RGB",
                "dmx_id": "dmx_bus",
                "type": "rgb",
                "first_channel": 30,
            }
        ],
        output=[
            {"platform": "dmx", "id": "duplicate", "dmx_id": "dmx_bus", "channel": 31}
        ],
    )
    assert any(
        "DMX channel 31 is used more than once" in str(err) for err in result.errors
    )


def test_duplicate_channel_reports_only_conflicting_lights(tmp_path: Path) -> None:
    result = _validate(
        tmp_path,
        {"mode": "tx"},
        light=[
            {
                "platform": "dmx",
                "name": name,
                "dmx_id": "dmx_bus",
                "type": "dimmer",
                "first_channel": channel,
            }
            for name, channel in [("A", 1), ("B", 5), ("C", 5)]
        ],
    )
    conflicts = [
        err
        for err in result.errors
        if "DMX channel 5 is used more than once" in str(err)
    ]
    assert conflicts
    for err in conflicts:
        assert "light 'B'" in str(err) and "light 'C'" in str(err)
        assert "light 'A'" not in str(err)
        assert err.path[:2] in (["light", 1], ["light", 2])


def test_duplicate_number_channel_reports_both_names(tmp_path: Path) -> None:
    result = _validate(
        tmp_path,
        {"mode": "tx"},
        number=[
            {
                "platform": "dmx",
                "dmx_id": "dmx_bus",
                "channels": [
                    {"name": "First", "channel": 5},
                    {"name": "Second", "channel": 5},
                ],
            }
        ],
    )
    conflicts = [
        err
        for err in result.errors
        if "DMX channel 5 is used more than once" in str(err)
    ]
    assert conflicts
    for err in conflicts:
        assert "number 'First'" in str(err)
        assert "number 'Second'" in str(err)
        assert "channels" in err.path


@pytest.mark.asyncio
async def test_tx_number_initial_states_use_their_channels() -> None:
    numbers = AsyncMock()
    numbers.create.side_effect = [cg.MockObj("first"), cg.MockObj("last")]
    hub = cg.MockObj("hub", "->")
    config = {
        "dmx_id": "hub",
        "channels": [{"channel": 1}, {"channel": 512}],
    }

    with (
        patch.object(dmx_number.cg, "get_variable", AsyncMock(return_value=hub)),
        patch.object(dmx_number, "SubEntities", return_value=numbers),
    ):
        await dmx_number.to_code(config)
    CORE.flush_tasks()

    assert "::first->publish_state(esphome__arg_values[1]);" in CORE.cpp_global_section
    assert "::last->publish_state(esphome__arg_values[512]);" in CORE.cpp_global_section
    assert (
        "hub->set_tx_number_publisher(esphome__hub__tx_number_fn);"
        in CORE.cpp_main_section
    )


@pytest.mark.parametrize(
    ("selection", "valid"),
    [
        ({"channel": 1}, True),
        ({"dynamic_channel": {"name": "RX address", "initial_value": 512}}, True),
        ({"dynamic_channel": {"name": "RX address", "initial_value": 0}}, False),
        ({"dynamic_channel": {"name": "RX address", "initial_value": 513}}, False),
        ({"dynamic_channel": {"name": "RX address", "initial_value": 1.5}}, False),
        ({"channel": 1, "dynamic_channel": {"name": "RX address"}}, False),
        ({}, False),
        ({"channel_id": "external_number"}, False),
    ],
)
def test_rx_channel_selection(tmp_path: Path, selection: dict, valid: bool) -> None:
    result = _validate(
        tmp_path, {"rdm": False}, sensor=[{"platform": "dmx", "name": "RX"} | selection]
    )
    assert bool(result.errors) is not valid


def test_dynamic_number_can_be_used_by_local_automation(tmp_path: Path) -> None:
    result = _validate(
        tmp_path,
        {"rdm": False},
        sensor=[
            {
                "platform": "dmx",
                "name": "DMX value",
                "dynamic_channel": {
                    "name": "RX address",
                    "id": "rx_address",
                    "initial_value": 17,
                    "restore_value": True,
                    "on_value": [{"then": [{"logger.log": "Address changed"}]}],
                },
            }
        ],
        esphome={
            "name": "test-dmx",
            "on_boot": [{"then": [{"number.set": {"id": "rx_address", "value": 512}}]}],
        },
        logger={},
    )
    assert not result.errors
