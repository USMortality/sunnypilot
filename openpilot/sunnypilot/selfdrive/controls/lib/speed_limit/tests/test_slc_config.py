from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import slc_config


def test_invalid_utf8_config_uses_defaults(tmp_path, monkeypatch):
  config_path = tmp_path / "slc.json"
  config_path.write_bytes(b"\xff\xfe\xfa")
  monkeypatch.setattr(slc_config, "SLC_CONFIG_PATH", config_path)

  assert slc_config.get_slc_lookahead_speed_factor_down() == 0.0
  assert slc_config.get_slc_lookahead_lower_limits()
