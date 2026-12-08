import pytest
import yaml

from fleet_config import model
from fleet_config.model import Instance
from fleet_config.render import render_target
from fleet_config.targets import TARGETS
from fleet_unit.manifest import load_manifest


@pytest.mark.parametrize("name", sorted(TARGETS))
def test_every_target_renders_and_its_manifests_load(name, tmp_path, monkeypatch):
    monkeypatch.setattr(
        model, "SITE_FILE", model.SOURCE_ROOT / "fleet_config" / "site.example.yaml"
    )
    out = tmp_path / name
    render_target(name, Instance(1), out)
    summary = yaml.safe_load((out / "fleet.yaml").read_text())
    services = yaml.safe_load((out / "compose.yaml").read_text())["services"]
    assert summary["target"] == name
    for unit in summary["units"]:
        assert unit["service"] in services
        manifest = load_manifest(out / "units" / unit["id"])
        assert manifest.unit == unit["id"]
        assert manifest.router.tcp_port == Instance(1).unit_router_tcp_port(
            summary["units"].index(unit)
        )


def test_physical_compose_uses_long_syntax_for_serial_device_paths_with_colons(
    tmp_path, monkeypatch
):
    serial_path = (
        "/dev/serial/by-id/"
        "usb-Espressif_USB_JTAG_serial_debug_unit_20:6E:F1:11:1A:D8-if00"
    )
    example_site = model.SOURCE_ROOT / "fleet_config" / "site.example.yaml"
    site_file = tmp_path / "site.yaml"
    site_file.write_text(
        example_site.read_text().replace("YOUR-ID", "20:6E:F1:11:1A:D8")
    )
    monkeypatch.setattr(model, "SITE_FILE", site_file)

    out = tmp_path / "terrascout-physical"
    render_target("terrascout-physical", Instance(1), out)
    services = yaml.safe_load((out / "compose.yaml").read_text())["services"]
    hardware_service = next(service for service in services.values() if service.get("devices"))

    assert {
        "source": serial_path,
        "target": serial_path,
        "permissions": "rwm",
    } in hardware_service["devices"]
