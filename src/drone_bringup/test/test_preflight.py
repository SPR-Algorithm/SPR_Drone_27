"""Inspect DDS diagnostic metadata without publishing synthetic sensor data."""
from pathlib import Path
from types import SimpleNamespace

import pytest

from drone_bringup.config import load_rig
from drone_bringup.preflight import SensorProbe


ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize("level", [0, b"\x00"])
def test_probe_decodes_only_the_bridge_diagnostic(level):
    probe = object.__new__(SensorProbe)
    probe.sync = {}
    probe.node = SimpleNamespace(get_clock=lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=123)))
    status = SimpleNamespace(name="px4_bridge/imu", level=level, message="synchronized", values=[
        SimpleNamespace(key="sync_ready", value="True"),
        SimpleNamespace(key="host_minus_px4_offset_us", value="12.5")])
    ignored = SimpleNamespace(name="unrelated/status", level=2, message="unrelated", values=[])
    probe.diagnostic(SimpleNamespace(status=[status, ignored]))
    assert probe.sync == {"level": 0, "message": "synchronized", "sync_ready": True,
                          "host_minus_px4_offset_us": 12.5, "received_at_ns": 123}


@pytest.mark.parametrize("protocol,accepted", [("uxrce_dds_timesync_status", True), ("other", False)])
def test_fresh_imu_summary_requires_dds_time_provenance(monkeypatch, protocol, accepted):
    probe = object.__new__(SensorProbe)
    probe.rig = load_rig(ROOT / "config/rig/d435i.yaml")
    probe.sync = {"received_at_ns": 123, "level": 0, "sync_ready": True,
                  "timestamp_mode": "agent_synced_no_second_offset", "sync_protocol": protocol,
                  "host_minus_px4_offset_us": 12.5, "sync_uncertainty_us": 10., "sync_budget_us": 1000.}
    probe.node = SimpleNamespace(get_clock=lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=123)))
    probe.spin = lambda _seconds: probe.sync.update(received_at_ns=124)
    probe.validate = lambda: {"imu_sync": probe.sync}
    ticks = iter([0., .01, 2.])
    monkeypatch.setattr("drone_bringup.preflight.time.monotonic", lambda: next(ticks))
    if accepted:
        assert probe.fresh_imu_summary(timeout_s=1.)["imu_sync"]["sync_protocol"] == protocol
    else:
        with pytest.raises(ValueError, match="not from DDS"):
            probe.fresh_imu_summary(timeout_s=1.)
