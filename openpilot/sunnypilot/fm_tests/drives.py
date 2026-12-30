"""Scripted drives for truck.Truck: ordinary steering, the six angle -> torque cases of PLAN section 3 and the way back,
faults and disengagements. Each entry: (Truck options, settings, per-frame inputs). numpy only."""
import numpy as np

MPH = 0.44704


def pts(*points):
  return lambda i: float(np.interp(i, [p[0] for p in points], [p[1] for p in points]))


def during(*spans):
  return lambda i: any(a <= i < b for a, b in spans)


def grab(*spans, torque=3.0):
  """The driver holds the wheel: the capacitive ring and torsion, over steeringPressed's 1 Nm."""
  held = during(*spans)
  return {'driver': lambda i: torque if held(i) else 0.0, 'hands': held}


def curve(lat_accel, period=700):
  return lambda speed: lambda i: float(np.clip(lat_accel * np.sin(2 * np.pi * i / period) / max(speed(i) if callable(speed) else speed, 2.0) ** 2, -0.12, 0.12))


def sweep(lat_accel, period, speed):
  return {'speed': speed, 'curvature': curve(lat_accel, period)(speed)}


def params_at(changes):
  """{frame: {param: value}}, written to the store while driving, as a tap or a settings change would."""
  return changes


DRIVES = {
  # nothing but steering, 1 to 32 m/s
  'steady': ({'speed': 1.0}, {}, 1500, dict(sweep(1.6, 420, pts((0, 1), (300, 4), (700, 12), (1500, 32)))), {}),
  # 1: the driver takes the wheel twice, in a curve and against it, and it goes back to angle
  'override': ({'speed': 14.0}, {}, 1300, dict(speed=14.0, curvature=curve(1.3, 900)(14.0), **grab((200, 330), (760, 800), torque=2.5)), {}),
  'override_highway': ({'speed': 28.0}, {}, 1000, dict(speed=28.0, curvature=0.0012, **grab((150, 300), torque=-2.0)), {}),
  # again 0.2 s after angle got it back
  'regrab': ({'speed': 14.0}, {}, 700, dict(speed=14.0, curvature=0.004, **grab((120, 180), (399, 440), torque=2.5)), {}),
  # 2: the rack drops angle (red panda gone, a refusal) in a curve and comes back
  'epas_dead': ({'speed': 12.0}, {}, 1100, {'speed': 12.0, 'curvature': curve(1.4, 800)(12.0), 'epas_dead': during((180, 400), (700, 712))}, {}),
  # 3: lateral starts while the rack is not ready
  'late_rack': ({'speed': 10.0}, {}, 800, {'speed': 10.0, 'curvature': curve(1.0, 500)(10.0), 'lat': lambda i: i >= 50, 'epas_dead': during((0, 120))}, {}),
  'error_at_start': ({'speed': 10.0}, {}, 800,
                     {'speed': 10.0, 'curvature': curve(1.0, 500)(10.0), 'lat': lambda i: i >= 50, 'eac_error': lambda i: 9 * (i < 200)}, {}),
  # 4: Always-Torque Below Speed, down through the threshold in a turn and back up
  'below_speed': ({'speed': 12.0}, {'RivianAngleSteerMinSpeed': 15}, 1700,
                  {'speed': pts((0, 12), (400, 4), (900, 4), (1300, 14)), 'curvature': pts((0, 0), (200, 0), (350, .05), (900, .05), (1100, 0))}, {}),
  # past the threshold and its 3 mph again before the overlap is through, then a grab
  'cut_short': ({'speed': 9.0}, {'RivianAngleSteerMinSpeed': 15}, 1100,
                dict(speed=pts((0, 9), (150, 6.5), (170, 6.5), (210, 9.5)), curvature=0.008, torque=lambda i: -0.9 if i < 260 else None,
                     **grab((500, 560), torque=-5.0)), {}),
  'below_speed_tight': ({'speed': 9.0}, {'RivianAngleSteerMinSpeed': 10}, 1300,
                        {'speed': pts((0, 9), (400, 3), (900, 3), (1300, 9)), 'curvature': pts((0, 0), (150, .09), (800, .09), (1000, 0))}, {}),
  # 5: a tap on the wheel icon confirmed by holding the wheel, and back the same way
  'icon_tap': ({'speed': 11.0}, {}, 1500, dict(speed=11.0, curvature=0.005, **grab((260, 300), (900, 940), torque=0.4)),
               params_at({200: {'RivianForceTorqueSteerReq': True}, 800: {'RivianForceTorqueSteerReq': False}})),
  # 6: the master switch off (Steering Mode: Torque only), with wheel past 90 deg for the 2-frame releases
  'torque_only': ({'speed': 3.0}, {'RivianEnableAngleSteering': False}, 1500, dict(sweep(1.4, 500, pts((0, 2), (600, 5), (1500, 26)))), {}),
  'torque_only_override': ({'speed': 14.0}, {'RivianEnableAngleSteering': False}, 900,
                           dict(speed=14.0, curvature=curve(1.3, 900)(14.0), **grab((200, 330), torque=2.5)), {}),
  # not fallbacks: everything stops
  'engage_and_stop': ({'speed': 8.0}, {}, 900,
                      {'speed': pts((0, 8), (400, 0), (550, 0), (900, 6)), 'curvature': 0.01, 'lat': during((30, 300), (340, 900))}, {}),
  'reverse_and_brake': ({'speed': 6.0, 'alternative_experience': 1024 | 2048}, {}, 700,
                        {'speed': 6.0, 'curvature': 0.01, 'brake': during((150, 180)), 'lat': lambda i: not 152 <= i < 190,
                         'gear': lambda i: 2 if 400 <= i < 460 else 4}, {}),
  'faults': ({'speed': 10.0}, {'RivianEnableAngleSteering': False}, 900,
             {'speed': 10.0, 'curvature': 0.01, 'toi_fault': during((200, 215), (400, 480))}, {}),
  'eac_error_while_steering': ({'speed': 10.0}, {}, 700, {'speed': 10.0, 'curvature': 0.01, 'eac_error': lambda i: 9 * (200 <= i < 260), 'eac': None}, {}),
  # openpilot longitudinal, for the frames that go with it
  'alpha_long': ({'speed': 8.0, 'alpha_long': True}, {}, 700,
                 {'speed': pts((0, 8), (300, 0), (420, 0), (700, 9)), 'curvature': 0.004,
                  'accel': pts((0, .4), (100, -1.5), (300, -.2), (420, -.2), (440, 1.2), (700, .3)),
                      'gas': during((600, 620)), 'stalk': lambda i: 3 if 500 <= i < 505 else 0}, {}),
}


def drive(truck, name):
  _, _, frames, inputs, changes = DRIVES[name]
  for i in range(frames):
    for key, value in changes.get(i, {}).items():
      truck.params.put(key, value, block=True)
    truck.step(**{k: v(i) if callable(v) else v for k, v in inputs.items()})
    yield i
