"""Configuration and command routing only; no ROS nodes or devices are opened."""
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest
import yaml

from drone_bringup import cli
from drone_bringup.config import default_rig, load_rig


ROOT = Path(__file__).resolve().parents[1]
BRIDGE = ROOT.parent / "px4_bridge"


def test_default_rig_selects_only_dds(monkeypatch):
    monkeypatch.setitem(sys.modules, "ament_index_python.packages", SimpleNamespace(
        get_package_share_directory=lambda _package: str(ROOT)))
    assert default_rig() == ROOT / "config/rig/d435i.yaml"
    with pytest.raises(ValueError, match="only the dds_runtime"):
        default_rig("unsupported")


def test_check_rig_defaults_to_dds_without_hardware(monkeypatch, capsys):
    observed = []
    def selected_rig(profile):
        observed.append(profile)
        return ROOT / "config/rig/d435i.yaml"
    monkeypatch.setattr(cli, "default_rig", selected_rig)
    assert cli.main(["check-rig"]) == 0
    assert observed == ["dds_runtime"]
    assert capsys.readouterr().out.strip() == "rig schema OK"


@pytest.mark.parametrize("profile_args", [[], ["--profile", "dds_runtime"]])
def test_imu_command_accepts_dds_and_routes_without_hardware(monkeypatch, profile_args):
    observed = []
    monkeypatch.setattr(cli, "record", lambda args: observed.append(args) or 0)
    assert cli.main(["record", "--mode", "imu", "--duration", "10", *profile_args]) == 0
    assert observed[0].profile == "dds_runtime"
    assert observed[0].duration == 10


@pytest.mark.parametrize("arguments", [
    ["record", "--mode", "imu", "--duration", "9"],
    ["record", "--mode", "imu", "--profile", "mavlink_calibration"],
    ["check-rig", "--profile", "mavlink_calibration"],
])
def test_invalid_capture_options_fail_before_hardware(monkeypatch, arguments):
    monkeypatch.setattr(cli, "record", lambda _args: pytest.fail("must not start capture"))
    with pytest.raises(SystemExit) as failure:
        cli.main(arguments)
    assert failure.value.code == 2


def test_dds_recording_preserves_selected_raw_topics_and_qos():
    rig = load_rig(ROOT / "config/rig/d435i.yaml")
    parameters = yaml.safe_load((BRIDGE / "config/px4.yaml").read_text())["px4_bridge"]["ros__parameters"]
    parameters.update(sensor_topic="/selected/sensor", timesync_topic="/selected/timesync")
    topics, qos = cli.recording_plan(rig, True, True, parameters)
    assert {"/spr/imu", "/spr/diagnostics", "/selected/sensor", "/selected/timesync"} <= set(topics)
    assert "/fmu/out/sensor_combined" not in topics
    for topic in ("/spr/imu", "/selected/sensor", "/selected/timesync"):
        assert qos[topic] == {"reliability": "best_effort", "history": "keep_last",
                              "depth": 100, "durability": "volatile"}
    assert qos["/spr/diagnostics"]["depth"] == 5
    assert qos[rig["camera"]["left_image_topic"]]["reliability"] == "reliable"


def test_camera_recording_does_not_require_bridge_configuration():
    rig = load_rig(ROOT / "config/rig/d435i.yaml")
    topics, _qos = cli.recording_plan(rig, True, False)
    assert len(topics) == 4
    assert "/spr/imu" not in topics
    with pytest.raises(ValueError, match="requires the selected bridge"):
        cli.recording_plan(rig, False, True)


@pytest.mark.parametrize("mode,expected", [("allan", True), ("imu", False), ("joint", False)])
def test_record_starts_only_agent_and_bridge_for_imu(monkeypatch, tmp_path, mode, expected):
    manifest = {}
    run = SimpleNamespace(path=tmp_path, manifest=manifest, event=lambda *a, **k: None,
                          finish=lambda success, reason, **e: manifest.update(
                              status="SUCCEEDED" if success else "FAILED", reason=reason))
    monkeypatch.setattr(cli, "Run", lambda *a: run)
    started = []
    monkeypatch.setattr(cli, "Supervisor", lambda _run: SimpleNamespace(
        start=lambda name, *a, **k: started.append(name), stop=lambda: None))
    monkeypatch.setattr(cli, "git_baseline", lambda _path: {"effective_clean": True})
    monkeypatch.setattr(cli, "require_space", lambda *a: None)
    monkeypatch.setattr(cli, "verify_serial_free", lambda _port: None)
    monkeypatch.setattr(cli, "verify_usb_camera", lambda _serial: {})
    monkeypatch.setattr(cli, "parameter_file", lambda *a: "unused.yaml")
    monkeypatch.setattr(cli.shutil, "which", lambda _executable: "/unused/agent")
    lock = SimpleNamespace(close=lambda: None)
    lock.acquire = lambda: lock
    monkeypatch.setattr(cli, "DeviceLock", lambda _name: lock)
    monkeypatch.setattr(cli.signal, "signal", lambda *a: None)
    monkeypatch.setitem(sys.modules, "rclpy", SimpleNamespace(init=lambda: None, shutdown=lambda: None))
    monkeypatch.setitem(sys.modules, "ament_index_python.packages", SimpleNamespace(
        get_package_share_directory=lambda _package: str(BRIDGE)))
    observed = []
    def inspect_probe(_rig, _camera, _imu, *, allan_sampling=False):
        observed.append(allan_sampling)
        raise ValueError("probe routing inspected")
    monkeypatch.setattr(cli, "SensorProbe", inspect_probe)
    args = SimpleNamespace(rig=ROOT / "config/rig/d435i.yaml", profile="dds_runtime",
                           show_ui=False, repository=ROOT, runs=tmp_path, mode=mode,
                           experimental=False, save_board_images=False)
    assert cli.record(args) == 1
    assert observed == [expected]
    assert started == (["camera", "agent", "bridge"] if mode == "joint" else ["agent", "bridge"])
    assert manifest["reason"] == "probe routing inspected"
    assert manifest["calibration_profile"] == "dds_runtime"
