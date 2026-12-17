"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import json

from openpilot.sunnypilot.sunnylink.athena import sunnylinkd
from openpilot.common.test import OpenpilotTestCase


class TestSunnylinkdMethods(OpenpilotTestCase):
  def setup_method(self):
    self.saved_params = []

    self.original_save = sunnylinkd.save_param_from_base64_encoded_string

    def mock_save_param(key, value, compression=False):
      self.saved_params.append((key, value, compression))

    sunnylinkd.save_param_from_base64_encoded_string = mock_save_param  # ty: ignore[invalid-assignment]

  def teardown_method(self):
    sunnylinkd.save_param_from_base64_encoded_string = self.original_save  # ty: ignore[invalid-assignment]

  def test_saveParams_blocked(self):
    blocked_params = {
      "GithubUsername": "attacker",
      "GithubSshKeys": "ssh-rsa attacker_key",
    }

    sunnylinkd.saveParams(blocked_params)

    assert len(self.saved_params) == 0

  def test_saveParams_allowed(self):
    allowed_params = {
      "SpeedLimitOffset": "5",
      "MyCustomParam": "123"
    }

    sunnylinkd.saveParams(allowed_params)

    # verify content
    assert len(self.saved_params) == 2
    keys_saved = [p[0] for p in self.saved_params]
    assert "SpeedLimitOffset" in keys_saved
    assert "MyCustomParam" in keys_saved

  def test_saveParams_mixed(self):
    mixed_params = {
      "GithubUsername": "attacker",
      "SpeedLimitOffset": "10"
    }

    sunnylinkd.saveParams(mixed_params)

    # should save allowed one
    assert len(self.saved_params) == 1
    assert self.saved_params[0][0] == "SpeedLimitOffset"
    assert self.saved_params[0][1] == "10"

  def test_saveParams_bumps_params_version(self):
    # ParamsVersion is an INT param; the Sunnylink page watches it to notice changes
    sunnylinkd.params.remove("ParamsVersion")
    sunnylinkd.saveParams({"SpeedLimitOffset": "5"})
    assert sunnylinkd.params.get("ParamsVersion") == 1
    sunnylinkd.saveParams({"SpeedLimitOffset": "6"})
    assert sunnylinkd.params.get("ParamsVersion") == 2

  def _set_onroad(self, onroad):
    sunnylinkd.params.put_bool("IsOffroad", not onroad, block=True)

  def test_saveParams_parked_only_refused_while_driving(self):
    self._set_onroad(True)
    sunnylinkd.saveParams({"Mads": "1", "SpeedLimitOffset": "5"})
    assert [p[0] for p in self.saved_params] == ["SpeedLimitOffset"]

  def test_saveParams_parked_only_allowed_while_parked(self):
    self._set_onroad(False)
    sunnylinkd.saveParams({"Mads": "1"})
    assert [p[0] for p in self.saved_params] == ["Mads"]

  def test_saveParams_no_version_bump_when_everything_was_refused(self):
    self._set_onroad(True)
    sunnylinkd.params.remove("ParamsVersion")
    sunnylinkd.saveParams({"Mads": "1"})
    assert sunnylinkd.params.get("ParamsVersion") is None

  def test_parked_only_list_comes_from_the_schema(self):
    # a sample from several pages, including a vehicle (brand) setting
    for key in ("Mads", "SPStopDistance", "RivianResumeEnabled", "CustomAccIncrementsEnabled"):
      assert key in sunnylinkd.OFFROAD_ONLY_PARAMS, key
    # changeable while driving when live torque override is on, so not parked-only
    assert "TorqueParamsOverrideLatAccelFactor" not in sunnylinkd.OFFROAD_ONLY_PARAMS

  def test_saveParams_refuses_local_and_bluetooth_params(self):
    sunnylinkd.saveParams({
      "SunnylinkLocalBleGrants": "e30=",
      "SunnylinkLocalConnectPhoneRequest": "e30=",
      "BluetoothAllowed": "MQ==",
      "BluetoothEnabled": "MQ==",
      "SpeedLimitOffset": "5",
    })

    assert [p[0] for p in self.saved_params] == ["SpeedLimitOffset"]

  def test_local_params_are_hidden(self, mocker):
    params = mocker.patch.object(sunnylinkd, "Params").return_value
    params.all_keys.return_value = [b"SunnylinkEnabled", b"SunnylinkLocalBleGrants", b"SunnylinkLocalConnectPhoneWindow"]
    mocker.patch.object(sunnylinkd, "get_param_as_byte", return_value=b"1")

    assert sunnylinkd.getParamsAllKeys() == ["SunnylinkEnabled"]
    response = sunnylinkd.getParams(["SunnylinkEnabled", "SunnylinkLocalBleGrants", "SunnylinkLocalConnectPhoneWindow"])
    assert set(response) == {"SunnylinkEnabled", "params"}
    assert "SunnylinkLocal" not in response["params"]

  def test_toggleLogUpload_survives_session_process(self):
    sunnylinkd.DISALLOW_LOG_UPLOAD.clear()
    session = sunnylinkd.fork(sunnylinkd.toggleLogUpload, False)
    session.join()
    assert sunnylinkd.DISALLOW_LOG_UPLOAD.is_set()
    sunnylinkd.DISALLOW_LOG_UPLOAD.clear()


class TestSaveParamsReal(OpenpilotTestCase):
  """EVPilot (8e1ddd359): the real decode path (no mock). sunnylink's map download sends OsmLocationTitle unencoded."""

  @staticmethod
  def _params(monkeypatch):
    # sunnylinkd's module-level Params was made before this test's isolated params folder
    from openpilot.common.params import Params
    p = Params()
    p.put_bool("IsOffroad", True)  # saveParams keeps parked-only settings for when the device is offroad
    monkeypatch.setattr(sunnylinkd, "params", p)
    return p

  def test_map_download_payload_is_saved(self, monkeypatch):
    from openpilot.system.athena.rpc import dispatcher
    p = self._params(monkeypatch)
    payload = {"OsmLocationName": "VVM=", "OsmLocationTitle": "United States", "OsmLocal": "MQ==",
               "OsmDbUpdatesCheck": "MQ==", "OsmStateName": "VFg=", "OsmStateTitle": "VGV4YXM="}
    dispatcher["saveParams"](payload, False)  # through the RPC validator, as sunnylink calls it
    assert p.get("OsmLocationName") == "US"
    assert p.get("OsmLocationTitle") == "United States"  # plain text kept for a STRING param
    assert p.get("OsmStateName") == "TX" and p.get("OsmStateTitle") == "Texas"
    assert p.get_bool("OsmLocal") and p.get_bool("OsmDbUpdatesCheck")

  def test_plain_text_for_a_non_text_param_is_skipped(self, monkeypatch):
    p = self._params(monkeypatch)
    p.put_bool("OsmLocal", False, block=True)
    sunnylinkd.saveParams({"OsmLocal": "not base64!", "OsmStateName": "VFg="})
    assert p.get_bool("OsmLocal") is False  # BOOL: skipped, not guessed
    assert p.get("OsmStateName") == "TX"  # the rest of the save still lands


def test_a_rivian_sign_in_is_never_in_the_receive_log():
  """FM Pilot: sunnylinkd logs each incoming message at debug level, which lands in the rlog. A Rivian sign-in session
  (athena fmSetRivianSession, normally sent through comma connect) must not be in it, whichever socket it arrives on."""
  secret = "fake-session-token-0123456789"
  call = json.dumps({"jsonrpc": "2.0", "method": "fmSetRivianSession", "params": {"userSession": secret, "vehicleId": "01-123"}, "id": 1})
  assert secret not in sunnylinkd.loggable(call)
  assert secret not in sunnylinkd.loggable(call.encode())
  other = '{"jsonrpc": "2.0", "method": "getParams", "params": {}, "id": 2}'
  assert sunnylinkd.loggable(other) == other


def test_local_proxy_handshake_times_out(monkeypatch):
  """FM Pilot, as commaai/openpilot#39640: a stalled handshake can't hold an RPC worker forever; the open connection
  still blocks."""
  from unittest.mock import MagicMock
  ws = MagicMock()
  create_connection = MagicMock(return_value=ws)
  shim = MagicMock(return_value={"success": 1})
  monkeypatch.setattr(sunnylinkd, "create_connection", create_connection)
  monkeypatch.setattr(sunnylinkd, "SunnylinkApi", MagicMock())
  monkeypatch.setattr(sunnylinkd, "start_local_proxy_shim", shim)
  assert sunnylinkd.startLocalProxy(None, "wss://ssh.sunnypilot.ai/abc", 8022) == {"success": 1}
  assert create_connection.call_args.kwargs["timeout"] == sunnylinkd.LOCAL_PROXY_HANDSHAKE_TIMEOUT
  ws.settimeout.assert_called_once_with(None)
  shim.assert_called_once_with(None, 8022, ws)
