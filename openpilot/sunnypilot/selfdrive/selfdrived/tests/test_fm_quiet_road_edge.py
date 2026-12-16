"""FM Pilot (fm-evp-dev f527f60cb1, ported to AdventurePilot from c6f282951): the road-edge lane change block is a small gray message with no sound."""
from openpilot.cereal import custom, log
from openpilot.selfdrive.selfdrived.events import ET
from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENTS_SP

EventNameSP = custom.OnroadEventSP.EventName


def test_road_edge_block_is_quiet_and_gray():
  a = EVENTS_SP[EventNameSP.laneChangeRoadEdge][ET.WARNING]
  assert a.alert_status == log.SelfdriveState.AlertStatus.normal
  assert a.audible_alert == log.SelfdriveState.AudibleAlert.none
  assert a.alert_size == log.SelfdriveState.AlertSize.small
  assert a.alert_text_1 == "Lane Change Unavailable: Road Edge"
