"""The cruise set speed under openpilot longitudinal, from CAN through the real CarInterface."""
import pytest

from opendbc.can import CANPacker
from opendbc.car import gen_empty_fingerprint
from opendbc.car.car_helpers import interfaces
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.rivian.steering_config import apply_steering_settings
from opendbc.car.rivian.values import CAR

MPH, KPH = CV.MS_TO_MPH, CV.MS_TO_KPH
KIT, TAP = ('WheelButtons_Fwd', 1), ('WheelButtons', 5)  # the longitudinal kit's copy, the red panda's


class Truck:
  def __init__(self, sources=(KIT, TAP), alpha=True, mode=1, metric=False):
    fp = gen_empty_fingerprint()
    fp[0][0x321] = 7
    if mode:
      fp[4][0x100] = 8
    cp = apply_steering_settings(interfaces[CAR.RIVIAN_R1].get_params(CAR.RIVIAN_R1, fp, [], alpha, False, False), mode, 3, True)
    self.ci = interfaces[CAR.RIVIAN_R1](cp)
    self.ci.update([])
    self.main, self.park = CANPacker('rivian_primary_actuator'), CANPacker('rivian_park_assist_can')
    self.sources, self.metric, self.n = sources, metric, 0
    self.kw = {'speed': 40, 'cruise': False}
    self.run(20)

  def park_assist(self, name, bus, up, down):  # 1 = not pressed, 2 = pressed, as in the logs
    return [(name, bus, {'RightButton_RightClick': 2 if up else 1, 'RightButton_LeftClick': 2 if down else 1})]

  def run(self, frames=1, *, up=False, down=False, stalk=0, gas=False, **kw):
    """speed: what the dash shows; kept, like cruise, until changed."""
    self.kw |= kw
    speed, cruise = self.kw['speed'], self.kw['cruise']
    kph = speed if self.metric else speed * CV.MPH_TO_KPH
    for _ in range(frames):
      self.n += 1
      c = self.n % 15
      msgs = [self.main.make_can_msg(*m) for m in (
        ('ESP_Status', 0, {'ESP_Status_Counter': c, 'ESP_Vehicle_Speed': kph, 'ESP_Vehicle_Speed_Q': 1}),
        ('VDM_PropStatus', 0, {'VDM_PropStatus_Counter': c, 'VDM_VehicleSpeed': kph, 'VDM_VehicleSpeedQ': 1, 'VDM_Prndl_Status': 4,
                               'VDM_AcceleratorPedalPosition': int(gas)}),
        ('iBESP2', 0, {'iBESP2_AliveCounter': c, 'iBESP2_BrakePedalApplied_Q': 1}),
        ('EPAS_SystemStatus', 0, {'EPAS_SystemStatus_Counter': c}), ('EPAS_AdasStatus', 0, {'EPAS_AdasStatus_Counter': c}),
        ('VDM_AdasSts', 0, {'VDM_AdasStatus_Counter': c, 'VDM_UserAdasRequest': stalk}), ('RCM_Status', 0, {}),
        ('SCCM_WheelTouch', 0, {'SCCM_WheelTouch_Counter': c}),
        ('ACM_Status', 2, {'ACM_Status_Counter': c, 'ACM_FeatureStatus': int(cruise)}),
        ('ACM_lkaHbaCmd', 2, {'ACM_lkaHbaCmd_Counter': c}), ('ACM_AebRequest', 2, {}),
        ('Cluster', 1, {'Cluster_Unit': 0 if self.metric else 1, 'Cluster_VehicleSpeed': speed}),
        ('IndicatorLights', 1, dict.fromkeys(('RearDriverDoor', 'FrontPassengerDoor', 'DriverDoor', 'RearPassengerDoor'), 2)),
      )]
      if self.n % 5 == 0:  # 20 Hz
        msgs += [self.park.make_can_msg(*m) for name, bus in self.sources for m in self.park_assist(name, bus, up, down)]
      self.cs = self.ci.update([(1_000_000_000 + self.n * 10_000_000, msgs)])
      assert self.cs.canValid and not self.cs.canTimeout
    return self.shown

  @property
  def shown(self):
    assert self.cs.cruiseState.speedCluster == self.cs.cruiseState.speed
    return round(self.cs.cruiseState.speed * (KPH if self.metric else MPH), 3)

  def press(self, frames=15, **button):
    self.run(frames, **button)
    return self.run(10)


@pytest.mark.parametrize('sources', ((KIT, TAP), (KIT,), (TAP,), ()))
def test_engages_at_the_shown_speed(sources):
  truck = Truck(sources)
  assert truck.run(20, speed=43) == 43  # follows the dash until cruise engages
  assert truck.run(20, cruise=True) == 43
  assert truck.run(200, speed=50) == 43  # downhill or on the gas: it holds
  assert truck.run(20, cruise=False) == 50
  assert truck.run(20, cruise=True) == 50  # re-engaging takes the present speed


@pytest.mark.parametrize('sources', ((KIT, TAP), (KIT,), (TAP,)))
@pytest.mark.parametrize('metric', (False, True))
def test_buttons(sources, metric):
  truck = Truck(sources, metric=metric)
  truck.run(20, speed=43, cruise=True)
  assert truck.run(15, up=True) == 43 and truck.run(10) == 44  # a short press acts on release
  assert truck.press(down=True) == 43 and truck.press(down=True) == 42
  step = 10 if metric else 5
  assert truck.press(80, up=True) == (50 if metric else 45)
  assert truck.press(80, up=True) == (60 if metric else 50)  # from a multiple to the next one
  assert truck.press(2 * 66 + 10, up=True) == (60 if metric else 50) + 2 * step
  assert truck.press(80, down=True) == (70 if metric else 55)


def test_limits():
  truck = Truck()
  assert truck.run(20, speed=0) == 20 and truck.run(20, cruise=True) == 20
  assert truck.press(down=True) == 20
  assert truck.press(66 * 20, up=True) == 85


def test_stalk_down_raises_to_the_present_speed():
  # works without the wheel buttons too: speed up with the pedal, tap the stalk down
  truck = Truck(sources=())
  truck.run(20, speed=40, cruise=True)
  truck.run(50, speed=52, gas=True)
  assert truck.shown == 40
  assert truck.run(10, stalk=3, gas=True) == 52
  assert truck.run(10) == 52
  assert truck.run(100, speed=45) == 52 and truck.run(10, stalk=3) == 52, "never lowers it"


def test_quiet_source_never_runs_away():
  truck = Truck((TAP,))
  truck.run(20, speed=40, cruise=True)
  truck.run(15, up=True)
  truck.sources = ()  # the red panda dies with the button held
  assert truck.run(1000) == 40
  truck.sources = (TAP,)
  assert truck.run(50) == 40


def test_red_panda_lost_with_the_kit_there():
  truck = Truck()
  truck.run(20, speed=40, cruise=True)
  truck.sources = (KIT,)
  truck.run(100)
  assert truck.press(up=True) == 41


def test_press_held_through_engaging_is_no_step():
  truck = Truck()
  truck.run(20, speed=40, up=True)
  truck.run(10, cruise=True, up=True)
  assert truck.run(20) == 40


def test_started_with_cruise_already_on():
  truck = Truck.__new__(Truck)
  truck.__init__()
  truck.ci.CS.set_speed.__init__()  # card restarted mid-drive
  assert truck.run(1, speed=61, cruise=True) == 61


def test_stock_acc_reports_no_set_speed():
  truck = Truck(alpha=False)
  truck.run(20, cruise=True)
  assert truck.cs.cruiseState.speed == -1
