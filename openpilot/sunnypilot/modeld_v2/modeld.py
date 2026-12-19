#!/usr/bin/env python3
"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from collections.abc import Callable
from functools import partial
import gc
import math
import os
os.environ['GMMU'] = '0'
from tinygrad.device import Device
import numpy as np
import threading
import time
from setproctitle import setproctitle

import openpilot.cereal.messaging as messaging
from openpilot.common.hardware import COMMA_HARDWARE
from openpilot.selfdrive.modeld.helpers import chestnut_present, wait_for_chestnut
from openpilot.cereal import log
from opendbc.car.structs import car
from openpilot.cereal.services import SERVICE_LIST
from openpilot.cereal.messaging import PubMaster, SubMaster
from openpilot.sunnypilot.modeld_v2.speed_limit_input import SpeedLimitInput
from openpilot.cereal.visionipc import VisionStreamType
from msgq.visionipc import VisionIpcClient, VisionBuf
from opendbc.car.car_helpers import get_demo_car_params
from openpilot.common.swaglog import cloudlog
from openpilot.common.params import Params
from openpilot.common.hardware.usb import cable_connected, panda_on_usb
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import config_realtime_process, DT_MDL
from openpilot.common.transformations.camera import DEVICE_CAMERAS
from openpilot.common.transformations.model import get_warp_matrix
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.drive_helpers import get_accel_from_plan, smooth_value
from openpilot.sunnypilot.selfdrive.controls.lib.fm_low_speed_steering import FmLowSpeedSteering
from openpilot.sunnypilot.selfdrive.controls.lib.fm_lat_delay import FmLatDelayExtra, wrap_curvature_hook
from openpilot.sunnypilot.selfdrive.controls.lib.fm_low_speed_geometry import FmLowSpeedGeometry
from openpilot.selfdrive.modeld.modeld import ChestnutGpuState

from openpilot.sunnypilot.modeld_v2.fill_model_msg import fill_model_msg, fill_pose_msg, PublishState, get_curvature_from_output
from openpilot.sunnypilot.modeld_v2.parse_model_outputs import Parser
from openpilot.sunnypilot.modeld_v2.blendful import Blendful, min_speed_from_param as blendful_min_speed_from_param
from openpilot.sunnypilot.modeld_v2.fm_lane_borrow import BorrowTrial, FmLaneBorrow, blend_pair, borrow_inputs, borrow_suppressed, \
  PARAM as FM_BORROW_PARAM
from openpilot.sunnypilot.modeld_v2.fm_turn_clear import forget_cancelled_turn, PARAM as FM_TURN_CLEAR_PARAM
from openpilot.sunnypilot.modeld_v2.constants import ModelConstants, Plan
from openpilot.sunnypilot.modeld_v2.meta_helper import load_meta_constants
from openpilot.sunnypilot.modeld_v2.camera_offset_helper import CameraOffsetHelper
from openpilot.sunnypilot.modeld_v2.light_frame import get_light_warp_matrix
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn_boost import PARAM as FM_TURN_BOOST_PARAM, TurnBoost, model_turn_boost, scale_from_param
from openpilot.sunnypilot.livedelay.helpers import get_lat_delay
from openpilot.sunnypilot.modeld_v2.modeld_base import ModelStateBase
from openpilot.sunnypilot.modeld_v2.helpers import load_model
from openpilot.sunnypilot.modeld_v2.frame_fusion import fused_with_warp
from openpilot.sunnypilot.modeld_v2.model_adapters import get_model_adapter
from openpilot.sunnypilot.models.helpers import get_active_bundle
from openpilot.sunnypilot.selfdrive.controls.lib.relc import RoadEdgeLaneChangeController
from openpilot.sunnypilot.selfdrive.controls.lib.fm_yellow_line import FmYellowLineBlock
from openpilot.sunnypilot.selfdrive.controls.lib.fm_park_blindspot import road_edges_at_truck
from openpilot.sunnypilot import jetlink_adapter

PROCESS_NAME = "openpilot.selfdrive.modeld.modeld_tinygrad"
BIG_MODEL_TIMEOUT = 60


def _pkl_exists(path):
  return os.path.exists(path)


def _find_driving_pkl(bundle):
  if (override := os.environ.get('COMBINED_MODEL_PKL')) and _pkl_exists(override):
    return override
  if bundle is None or not bundle.models:
    return None
  from openpilot.common.hardware.hw import Paths
  model_root = Paths.model_root()

  pkl_name = bundle.models[0].artifact.fileName
  pkl_path = os.path.join(model_root, pkl_name)
  if _pkl_exists(pkl_path):
    return pkl_path
  return None


class FrameMeta:
  frame_id: int = 0
  timestamp_sof: int = 0
  timestamp_eof: int = 0

  def __init__(self, vipc=None):
    if vipc is not None:
      self.frame_id, self.timestamp_sof, self.timestamp_eof = vipc.frame_id, vipc.timestamp_sof, vipc.timestamp_eof


class ModelState(ModelStateBase):
  inputs: dict[str, np.ndarray]
  prev_desire: np.ndarray

  def __init__(self, cam_w: int, cam_h: int, chestnut: bool = False):
    ModelStateBase.__init__(self)

    env_pkl = os.environ.get('COMBINED_MODEL_PKL')
    if env_pkl and os.path.exists(env_pkl):
      model_bundle = None
    else:
      model_bundle = get_active_bundle(chestnut=chestnut)
    self.generation = model_bundle.generation if model_bundle is not None else None
    overrides = {override.key: override.value for override in model_bundle.overrides} if model_bundle else {}

    self.LAT_SMOOTH_SECONDS = float(overrides.get('lat', ".0"))
    self.LONG_SMOOTH_SECONDS = float(overrides.get('long', ".0"))
    self.MIN_LAT_CONTROL_SPEED = 0.3
    self.PLANPLUS_CONTROL: float = 1.0
    self.chestnut = chestnut

    pkl_path = _find_driving_pkl(model_bundle)
    assert pkl_path is not None, f"No driving pkl found for {'chestnut' if chestnut else 'small model'} — all models must be compiled with compile_modeld.py"
    self._init_combined(pkl_path, cam_w, cam_h, model_bundle)

  def _init_combined(self, pkl_path, cam_w, cam_h, bundle):
    cloudlog.warning(f"loading combined pkl: {pkl_path}")
    jits = load_model(pkl_path, extend=fused_with_warp(cam_w, cam_h, self.chestnut))

    metadata = jits['metadata']
    self.WARP_DEV = metadata.get('warp_dev', 'QCOM') if COMMA_HARDWARE else 'CPU'
    self.DEV = ('AMD' if self.chestnut else 'QCOM') if COMMA_HARDWARE else 'CPU'
    self.QUEUE_DEV = self.DEV
    self.adapter = get_model_adapter(jits, cam_w, cam_h, self.DEV, self.QUEUE_DEV, self.WARP_DEV, self.chestnut)
    self.vision_output_slices = self.adapter.vision_output_slices
    self.policy_output_slices = self.adapter.policy_output_slices
    self._policy_slices_list = self.adapter._policy_slices_list
    self._combined_model_type = self.adapter._combined_model_type
    self._vision_input_names = self.adapter._vision_input_names
    self.numpy_inputs = self.adapter.numpy_inputs
    self._policy_keys = self.adapter._policy_keys
    self._has_on_policy = self.adapter._has_on_policy
    self._desire_key = self.adapter._desire_key
    self._road_key = self.adapter._road_key
    self._wide_key = self.adapter._wide_key
    self.frame_buf_params = self.adapter.frame_buf_params

    is_20hz = bundle.is20hz if bundle else self._combined_model_type in ('split', 'multi_policy')
    if is_20hz:
      from openpilot.sunnypilot.models.split_model_constants import SplitModelConstants
      self.constants = SplitModelConstants()
    else:
      self.constants = ModelConstants()

    self.parser = Parser()
    self.prev_desire = np.zeros(self.constants.DESIRE_LEN, dtype=np.float32)

  def warmup(self) -> None:
    dummy_frames, transforms, dummy_inputs = self.adapter.get_dummy_inputs()
    if 'fidx' in dummy_inputs:
      dummy_inputs['fidx'] = np.array([3.0], dtype=np.float32)
    self.run(dummy_frames, transforms, dummy_inputs)
    self.adapter.reset_warmup_buffers()
    self.prev_desire[:] = 0

  @property
  def mlsim(self) -> bool:
    return bool(self.generation is not None and self.generation >= 11)

  @property
  def vision_input_names(self) -> list[str]:
    return self._vision_input_names

  @property
  def desire_key(self) -> str:
    return self._desire_key

  def run(self, bufs: dict[str, VisionBuf], transforms: dict[str, np.ndarray],
          inputs: dict[str, np.ndarray],
          after_enqueue: Callable[[], None] | None = None) -> dict[str, np.ndarray] | None:
    self.adapter.copy_frames(bufs)

    desire_key = self.desire_key
    inputs[desire_key][0] = 0
    (self.numpy_inputs[desire_key].flat if self.adapter.is_native else self.numpy_inputs[desire_key])[:] = \
      np.where(inputs[desire_key] - self.prev_desire > .99, inputs[desire_key], 0)
    self.prev_desire[:] = inputs[desire_key]

    for key in ('traffic_convention', 'lateral_control_params', 'action_t', 'speed_limit', 'fidx'):
      if key in self.numpy_inputs and key in inputs:
        self.numpy_inputs[key][:] = inputs[key]

    if self.adapter.is_native:
      for i, key in enumerate(self._vision_input_names):
        if key in transforms:
          self.numpy_inputs['tfm'][i] = transforms[key].reshape(3, 3)
      if 'light_tfm' in self.numpy_inputs and 'light' in transforms:
        self.numpy_inputs['light_tfm'][0] = transforms['light'].reshape(3, 3)
    else:
      self.numpy_inputs['tfm'][:, :] = transforms[self._road_key].reshape(3, 3)
      self.numpy_inputs['big_tfm'][:, :] = transforms[self._wide_key].reshape(3, 3)

    raw_outputs = self.adapter.run()
    if self.chestnut and (err := Device[self.DEV].error_state.host.view(fmt='q')[0]):
      raise RuntimeError(f"chestnut failed with {err}")

    if after_enqueue is not None:
      after_enqueue()

    if self._combined_model_type == 'supercombo':
      model_output = raw_outputs.numpy().flatten()
      if self.chestnut and not np.all(np.isfinite(model_output)):
        raise RuntimeError("model output not finite")
      sliced = {k: model_output[np.newaxis, v] for k, v in self.vision_output_slices.items()}
      outputs = self.parser.parse_outputs(sliced)
      if 'prev_feat' in self.numpy_inputs and 'hidden_state' in self.vision_output_slices:
        (self.numpy_inputs['prev_feat'].flat if self.adapter.is_native else self.numpy_inputs['prev_feat'])[:] = \
          model_output[self.vision_output_slices['hidden_state']]
    else:
      vision_output = raw_outputs[0].numpy().flatten()
      vision_sliced = {k: vision_output[np.newaxis, v] for k, v in self.vision_output_slices.items()}
      outputs = self.parser.parse_vision_outputs(vision_sliced)

      if 'prev_feat' in self.numpy_inputs and 'hidden_state' in self.vision_output_slices:
        (self.numpy_inputs['prev_feat'].flat if self.adapter.is_native else self.numpy_inputs['prev_feat'])[:] = \
          vision_output[self.vision_output_slices['hidden_state']]

      for i, policy_slices in enumerate(self._policy_slices_list):
        policy_output = raw_outputs[i + 1].numpy().flatten()
        policy_sliced = {k: policy_output[np.newaxis, v] for k, v in policy_slices.items()}
        parsed = self.parser.parse_policy_outputs(policy_sliced)
        if 'off' in self._policy_keys[i] and self._has_on_policy:
          for key in ('plan', 'planplus', 'action'):
            if any(key in self._policy_slices_list[j] for j, k in enumerate(self._policy_keys) if 'on' in k.lower()):
              parsed.pop(key, None)

        outputs.update(parsed)

      if 'planplus' in outputs and 'plan' in outputs:
        outputs['plan'] = outputs['plan'] + outputs['planplus']

    if 'desired_curvature' in outputs and 'prev_desired_curv' in self.numpy_inputs:
      buf = self.numpy_inputs['prev_desired_curv']
      buf[0, :-1] = buf[0, 1:]
      buf[0, -1, :] = outputs['desired_curvature'][0, :] if not self.mlsim else 0

    return outputs

  def get_action_from_model(self, model_output: dict[str, np.ndarray], prev_action: log.ModelDataV2.Action,
                            lat_action_t: float, long_action_t: float, v_ego: float,
                            blendful: Callable[[float], float] | None = None,
                            lat_smooth_seconds: float | None = None) -> log.ModelDataV2.Action:
    if 'action' not in model_output:
      plan = model_output['plan'][0]
      desired_accel = get_accel_from_plan(plan[:, Plan.VELOCITY][:, 0], plan[:, Plan.ACCELERATION][:, 0], self.constants.T_IDXS,
                                          action_t=long_action_t)

      curvature_plan = (plan + (self.PLANPLUS_CONTROL - 1.0) * model_output['planplus'][0]
                        if 'planplus' in model_output and self.PLANPLUS_CONTROL != 1.0 else plan)
      desired_curvature = get_curvature_from_output(model_output, curvature_plan, v_ego, lat_action_t, self.mlsim)
    else:
      desired_accel = model_output['action'][0, 1]
      desired_curvature = model_output['action'][0, 0] / (max(1.0, v_ego))**2
    if blendful is not None:
      desired_curvature += blendful(desired_curvature)

    stop = v_ego < 0.3 and desired_accel < 0.1
    desired_accel = smooth_value(desired_accel, prev_action.desiredAcceleration, self.LONG_SMOOTH_SECONDS)

    if self.generation is not None and self.generation >= 10: # smooth curvature for post FOF models
      if v_ego > self.MIN_LAT_CONTROL_SPEED:
        lat_smooth = self.LAT_SMOOTH_SECONDS if lat_smooth_seconds is None else lat_smooth_seconds
        desired_curvature = smooth_value(desired_curvature, prev_action.desiredCurvature, lat_smooth)
      else:
        desired_curvature = prev_action.desiredCurvature

    return log.ModelDataV2.Action(desiredCurvature=float(desired_curvature), desiredAcceleration=float(desired_accel), shouldStop=bool(stop))


def main(demo=False):
  cloudlog.warning("modeld init")

  cloudlog.bind(daemon=PROCESS_NAME)
  setproctitle(PROCESS_NAME)

  # The cable reads before a chestnut enumerates, but with Jetlink on the cable
  # is usually the phone: jetlink mirrors the phone's pick into the chestnut
  # bundle, so a bare cable would send modeld after a chestnut that isn't
  # there, and HOOKS.prepare() stands down for it. A chestnut that enumerates
  # still counts. FM Pilot: nor is the cable a chestnut when a panda is on USB (the dual-intercept harness's red panda)
  CHESTNUT = (_find_driving_pkl(get_active_bundle(chestnut=True)) is not None and
              (chestnut_present() or (cable_connected() and not jetlink_adapter.link_on() and not panda_on_usb())))
  if CHESTNUT:
    from tinygrad.runtime.ops_amd import AMDDevice
    AMDDevice.wait_timeout_ms = 3000

  params = Params()
  params.put_bool("ChestnutLoading", CHESTNUT)
  params.remove("ChestnutActive")
  HOOKS = jetlink_adapter.hooks()

  gc.disable()

  # visionipc clients
  while True:
    available_streams = VisionIpcClient.available_streams("camerad", block=False)
    if available_streams:
      use_extra_client = VisionStreamType.VISION_STREAM_WIDE_ROAD in available_streams and VisionStreamType.VISION_STREAM_NARROW_ROAD in available_streams
      main_wide_camera = VisionStreamType.VISION_STREAM_NARROW_ROAD not in available_streams
      break
    time.sleep(.1)

  vipc_client_main_stream = VisionStreamType.VISION_STREAM_WIDE_ROAD if main_wide_camera else VisionStreamType.VISION_STREAM_NARROW_ROAD
  vipc_client_main = VisionIpcClient("camerad", vipc_client_main_stream, True)
  vipc_client_extra = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_WIDE_ROAD, False)
  cloudlog.warning(f"vision stream set up, main_wide_camera: {main_wide_camera}, use_extra_client: {use_extra_client}")

  while not vipc_client_main.connect(False):
    time.sleep(0.1)
  while use_extra_client and not vipc_client_extra.connect(False):
    time.sleep(0.1)

  cam_w, cam_h = vipc_client_main.width, vipc_client_main.height
  assert cam_w is not None and cam_h is not None
  cloudlog.warning(f"connected main cam with buffer size: {vipc_client_main.buffer_len} ({cam_w} x {cam_h})")
  if use_extra_client:
    cloudlog.warning(f"connected extra cam with buffer size: {vipc_client_extra.buffer_len} ({vipc_client_extra.width} x {vipc_client_extra.height})")

  cloudlog.warning("loading model")
  st = time.monotonic()

  model = None
  if CHESTNUT:
    big_model = None
    def load_big():
      nonlocal big_model
      try:
        wait_for_chestnut()
        m = ModelState(cam_w=cam_w, cam_h=cam_h, chestnut=True)
        m.warmup()
        big_model = m
      except Exception:
        cloudlog.exception("chestnut load failed")
    loader = threading.Thread(target=load_big, daemon=True)
    loader.start()
    loader.join(BIG_MODEL_TIMEOUT)
    model = big_model
    if model is None and not params.get_bool("ChestnutRetry"):
      # a crank can cut the chestnut power during the load, retry once with an onroad cycle
      cloudlog.error("big model load failed, cycling onroad to retry")
      params.put_bool("ChestnutRetry", True)
      params.put_bool("OnroadCycleRequested", True)
    else:
      params.put_bool("ChestnutActive", model is not None)

  small_model = ModelState(cam_w=cam_w, cam_h=cam_h, chestnut=False) if model is None or CHESTNUT else None
  if model is None:
    model = small_model

  # before going realtime: the GPU thread it starts would inherit SCHED_FIFO 54 on core 7
  if HOOKS.prepare(CHESTNUT):
    # the joining model drives as small_model until the big model is ready
    assert small_model is not None
    model = HOOKS.attach(model, small_model, vipc_client_main.width, vipc_client_main.height)
  config_realtime_process(7, 54)

  params.put_bool("ChestnutLoading", False)
  assert model is not None
  cloudlog.warning(f"models loaded in {time.monotonic() - st:.1f}s, modeld starting")

  config_realtime_process(7, 54)

  # messaging
  pub_socks = ["modelV2", "drivingModelData", "cameraOdometry", "modelDataV2SP"] + (["chestnutGpuState"] if CHESTNUT else [])
  pm = PubMaster(pub_socks)
  sm = SubMaster(["deviceState", "carState", "narrowRoadCameraState", "extrinsicsCalibration", "driverMonitoringState",
                  "carControl", "controlsState", "lateralDelay", "longitudinalPlanSP", "radarTracks",
                  "radarState", "fmCarState",  # FM Pilot Queue Guard: the lead, Rivian's camera objects
                  "fmTurnPlan"])  # FM Pilot Turn Plan (fm_turnd, only with FM_TurnPlan on)
  speed_limit_input = SpeedLimitInput(1)

  publish_state = PublishState()
  chestnut_state = ChestnutGpuState(pm, model.chestnut) if CHESTNUT else None

  # setup filter to track dropped frames
  frame_dropped_filter = FirstOrderFilter(0., 10., 1. / model.constants.MODEL_FREQ)
  frame_id = 0
  last_vipc_frame_id = 0
  run_count = 0
  model_fidx = params.get("ModelFidx", return_default=True)

  model_transform_main = np.zeros((3, 3), dtype=np.float32)
  model_transform_extra = np.zeros((3, 3), dtype=np.float32)
  model_transform_light = np.zeros((3, 3), dtype=np.float32)
  live_calib_seen = False
  buf_main, buf_extra = None, None
  meta_main = FrameMeta()
  meta_extra = FrameMeta()
  camera_offset_helper = CameraOffsetHelper()


  if demo:
    CP = get_demo_car_params()
  else:
    CP = messaging.log_from_bytes(params.get("CarParams", block=True), car.CarParams)
  cloudlog.info("modeld got CarParams: %s", CP.brand)

  # TODO Move smooth seconds to action function
  long_delay = CP.longitudinalActuatorDelay + model.LONG_SMOOTH_SECONDS
  prev_action = log.ModelDataV2.Action()

  DH = DesireHelper(CP.wheelbase, CP.steerRatio)  # FM Pilot: the car's own wheelbase for the turn heading estimate
  desire_frames = [q.shape[0] for m in (model, small_model) if m is not None for name, q in m.adapter.input_queues.items() if 'desire' in name]
  if desire_frames:
    DH.turn_repulse = min(desire_frames) - 2
  meta_constants = load_meta_constants()
  RELC = RoadEdgeLaneChangeController()
  FM_YELLOW = FmYellowLineBlock(params)  # FM Pilot: Yellow Line Lane Change Block (Rivian camera)
  blendful = Blendful()
  blendful_enabled = False
  # FM Pilot Borrow a Missing Lane Line (fm_lane_borrow.py): runs while Blendful or AdventurePilot's Lane Centering is on;
  # a second Blendful runs on the other input (without the borrow while the toggle is on, with it while off) so every
  # drive logs both. Lane Centering takes the borrowed line in controlsd (fm_lane_borrow.borrowed_model_v2).
  FM_BORROW = FmLaneBorrow()
  borrow_trial = BorrowTrial() if CP.brand == "rivian" else None
  blendful_alt = Blendful()
  fm_borrow_on = False
  lane_centering_enabled = False
  # the car's crawl smoothing (CP.lateralSmoothSeconds) and crawl hold (CP.lateralCrawlHoldSpeed), with FM Pilot's live
  # settings FM_AngleLowSpeedSmoothing / FM_AngleCrawlHold (read once a second; changes ease in, fm_low_speed_steering.py)
  low_speed = FmLowSpeedSteering(CP, params)
  # FM Pilot Extra Lateral Delay (FM_LatDelayExtra, 0 = off by default; read once a second, a change eases in): added to
  # the lateral delay the model is given, and the model's plan read that much further ahead, below (fm_lat_delay.py)
  fm_lat_delay = FmLatDelayExtra(params)
  # FM Pilot Low-Speed Geometry (FM_LowSpeedGeometry, off by default; read once a second, eases in): under 5 m/s the
  # request follows the model's planned path (pure pursuit) instead of its curvature output, and replaces the crawl hold
  # (fm_low_speed_geometry.py). Off, it only logs what it would ask.
  fm_geo = FmLowSpeedGeometry(params)
  turn_boost = TurnBoost()  # FM Pilot Turn Boost (FM_TurnBoostScale; 100 % = unchanged)
  turn_boost_target = scale_from_param(params.get(FM_TURN_BOOST_PARAM, return_default=True))
  fm_turn_clear_on = False  # FM Pilot Forget a Cancelled Turn (fm_turn_clear.py)

  while True:
    # Keep receiving frames until we are at least 1 frame ahead of previous extra frame
    while meta_main.timestamp_sof < meta_extra.timestamp_sof + 25000000:
      buf_main = vipc_client_main.recv()
      meta_main = FrameMeta(vipc_client_main)
      if buf_main is None:
        break

    if buf_main is None:
      cloudlog.debug("vipc_client_main no frame")
      continue

    if use_extra_client:
      # Keep receiving extra frames until frame id matches main camera
      while True:
        buf_extra = vipc_client_extra.recv()
        meta_extra = FrameMeta(vipc_client_extra)
        if buf_extra is None or meta_main.timestamp_sof < meta_extra.timestamp_sof + 25000000:
          break

      if buf_extra is None:
        cloudlog.debug("vipc_client_extra no frame")
        continue

      if abs(meta_main.timestamp_sof - meta_extra.timestamp_sof) > 10000000:
        cloudlog.error(f"frames out of sync! main: {meta_main.frame_id} ({meta_main.timestamp_sof / 1e9:.5f}),\
                       extra: {meta_extra.frame_id} ({meta_extra.timestamp_sof / 1e9:.5f})")

    else:
      # Use single camera
      buf_extra = buf_main
      meta_extra = meta_main

    sm.update(0)
    desire = DH.desire
    is_rhd = sm["driverMonitoringState"].isRHD
    frame_id = sm["narrowRoadCameraState"].frameId
    v_ego = max(sm["carState"].vEgo, 0.)
    if sm.frame % 60 == 0:
      model.lat_delay = get_lat_delay(params, sm["lateralDelay"].lateralDelay)
      model.PLANPLUS_CONTROL = params.get("PlanplusControl", return_default=True)
      camera_offset_helper.load_offset(params)
      blendful_enabled = params.get_bool("Blendful")
      # FM Pilot Blendful Minimum Speed (FM_BlendfulMinSpeed, m/s; default 5.0 = AdventurePilot's)
      blendful.min_speed = blendful_min_speed_from_param(params.get("FM_BlendfulMinSpeed", return_default=True))
      blendful_alt.min_speed = blendful.min_speed
      fm_borrow_on = params.get_bool(FM_BORROW_PARAM)
      lane_centering_enabled = params.get_bool("LaneCenteringEnabled")
      fm_turn_clear_on = params.get_bool(FM_TURN_CLEAR_PARAM)
    # the car's speed-scheduled crawl smoothing (CP.lateralSmoothSeconds), as stock modeld and controlsd use;
    # the model's own `lat` override still applies when it is larger. Only post-FOF models smooth (generation >= 10).
    if sm.frame % 20 == 0:
      turn_boost_target = scale_from_param(params.get(FM_TURN_BOOST_PARAM, return_default=True))
    low_speed.update()
    fm_geo.update()
    low_speed.geometry_on = fm_geo.on
    lat_smooth_seconds = model.LAT_SMOOTH_SECONDS
    generation = getattr(model, 'generation', None)
    if generation is not None and generation >= 10:
      lat_smooth_seconds = max(lat_smooth_seconds, low_speed.lat_smooth_seconds(v_ego))
    lat_delay = model.lat_delay + lat_smooth_seconds
    fm_base_lat_delay = lat_delay
    if fm_lat_delay_extra := fm_lat_delay.update():  # FM Pilot Extra Lateral Delay; 0 (off) leaves lat_delay untouched
      lat_delay += fm_lat_delay_extra
    if sm.updated["extrinsicsCalibration"] and sm.seen['narrowRoadCameraState'] and sm.seen['deviceState']:
      device_from_calib_euler = np.array(sm["extrinsicsCalibration"].rpyCalib, dtype=np.float32)
      dc = DEVICE_CAMERAS[(str(sm['deviceState'].deviceType), str(sm['narrowRoadCameraState'].sensor))]
      main_intrinsics = dc.wide_road.intrinsics if main_wide_camera else dc.narrow_road.intrinsics
      model_transform_main = get_warp_matrix(device_from_calib_euler, main_intrinsics, False).astype(np.float32)
      model_transform_extra = get_warp_matrix(device_from_calib_euler, dc.wide_road.intrinsics, True).astype(np.float32)
      model_transform_main, model_transform_extra = camera_offset_helper.update(model_transform_main, model_transform_extra, sm, main_wide_camera)
      model_transform_light = get_light_warp_matrix(device_from_calib_euler, main_intrinsics)
      live_calib_seen = True

    traffic_convention = np.zeros(2)
    traffic_convention[int(is_rhd)] = 1

    vec_desire = np.zeros(model.constants.DESIRE_LEN, dtype=np.float32)
    if desire >= 0 and desire < model.constants.DESIRE_LEN:
      vec_desire[desire] = 1

    # tracked dropped frames
    vipc_dropped_frames = max(0, meta_main.frame_id - last_vipc_frame_id - 1)
    frames_dropped = frame_dropped_filter.update(min(vipc_dropped_frames, 10))
    if run_count < 10: # let frame drops warm up
      frame_dropped_filter.x = 0.
      frames_dropped = 0.
    run_count = run_count + 1
    if run_count % model.constants.MODEL_FREQ == 0:
      model_fidx = params.get("ModelFidx", return_default=True)

    frame_drop_ratio = frames_dropped / (1 + frames_dropped)
    model.frame_drop_ratio = frame_drop_ratio   # before model.run()

    bufs = {name: buf_extra if 'big' in name else buf_main for name in model.vision_input_names}
    transforms = {name: model_transform_extra if 'big' in name else model_transform_main for name in model.vision_input_names}
    transforms['light'] = model_transform_light

    frame_delay = DT_MDL # compensate for time passed since the frame was captured: current_time - timestamp_eof is 50ms on average
    action_delay = DT_MDL / 2 # middle of the interval between model output (current state) and next frame (expected state)
    lat_action_t = lat_delay + frame_delay + action_delay
    long_action_t = long_delay + frame_delay + action_delay

    inputs:dict[str, np.ndarray] = {
      model.desire_key: vec_desire,
      'traffic_convention': traffic_convention,
    }

    if 'lateral_control_params' in model.numpy_inputs:
      inputs['lateral_control_params'] = np.array([v_ego, lat_delay], dtype=np.float32)

    # a joining large model always needs action_t, even when the small model does not read it
    inputs['action_t'] = np.array([lat_action_t, long_action_t], dtype=np.float32)

    if 'speed_limit' in model.numpy_inputs:
      if speed_limit_input.width != model.numpy_inputs['speed_limit'].size:
        speed_limit_input = SpeedLimitInput(model.numpy_inputs['speed_limit'].size)
      inputs['speed_limit'] = speed_limit_input.update(sm).reshape(model.numpy_inputs['speed_limit'].shape)

    if 'fidx' in model.numpy_inputs:
      inputs['fidx'] = np.array([model_fidx], dtype=np.float32)

    mt1 = time.perf_counter()
    try:
      send_chestnut = (chestnut_state is not None and
                       run_count % round(model.constants.MODEL_FREQ / SERVICE_LIST['chestnutGpuState'].frequency) == 0)
      model_output = model.run(bufs, transforms, inputs, chestnut_state.send if send_chestnut else None)
    except Exception:
      if not model.chestnut:
        raise
      cloudlog.exception("big model failed, fall back to small")
      params.put_bool("ChestnutActive", False)
      assert small_model is not None
      model = small_model
      if chestnut_state is not None:
        chestnut_state.big = False
      run_count = 0
      model_output = None
    mt2 = time.perf_counter()
    model_execution_time = mt2 - mt1
    if HOOKS.handed_over(model):                # after model.run()
      run_count = 0

    if model_output is not None:
      modelv2_send = messaging.new_message('modelV2')
      drivingdata_send = messaging.new_message('drivingModelData')
      posenet_send = messaging.new_message('cameraOdometry')
      mdv2sp_send = messaging.new_message('modelDataV2SP')

      if not sm['carControl'].latActive:
        prev_action.desiredCurvature = sm['controlsState'].curvature
      blendful_active = desire == log.Desire.none and DH.lane_change_state == log.LaneChangeState.off
      # FM Pilot Borrow a Missing Lane Line: Blendful's input with a line built from Rivian's lane width (a copy;
      # model_output itself is never changed). Never during a signaled turn, Queue Guard hold or lane change; DH.update
      # runs further down, so borrow_suppressed reads the DesireHelper's state from the previous frame (the blinkers
      # are this frame's carState). Any error in the borrow or the alternate Blendful (and the driving one on a borrowed
      # line) falls back to Blendful on model_output, as with the toggle off (borrow_inputs, blend_pair).
      fm_fresh = bool(sm.seen['fmCarState'] and sm.alive['fmCarState'])
      blend_input, alt_input = borrow_inputs(FM_BORROW, model_output, sm['fmCarState'], fm_fresh, v_ego,
                                             partial(borrow_suppressed, sm['carState'], DH),
                                             blendful_enabled or lane_centering_enabled, fm_borrow_on)
      # FM Pilot Extra Lateral Delay: the plan shift, kappa_plan(t_a + extra) - kappa_plan(t_a) with t_a the action time
      # without the extra (Crumbly Cheddar ignores action_t), only in turns (x w_turn: the plan bends within 2 s, under
      # 10-14 m/s; on straights the steering is already on time). It rides get_action_from_model's curvature hook ahead of
      # Blendful, so it lands on the curvature the model produced, before the low-speed smoothing. 0 (off): the hook is
      # Blendful's alone, as before.
      fm_plan = model_output['plan'][0] if 'plan' in model_output else None
      fm_lat_delay.plan(model.constants.T_IDXS,
                        fm_plan[:, Plan.ORIENTATION_RATE][:, 2] if fm_plan is not None else None,
                        fm_plan[:, Plan.VELOCITY][:, 0] if fm_plan is not None else None,
                        fm_base_lat_delay + frame_delay + action_delay, v_ego,
                        from_action='action' in model_output)  # a plan-read curvature already carries the extra
      # FM Pilot Low-Speed Geometry: pure pursuit on the plan's positions, blended in under 5 m/s through the same hook
      # (after the plan shift, ahead of Blendful and the low-speed smoothing). Off: adds exactly 0.0.
      fm_geo.plan(fm_plan[:, Plan.POSITION][:, 0] if fm_plan is not None else None,
                  fm_plan[:, Plan.POSITION][:, 1] if fm_plan is not None else None,
                  v_ego, sm['carControl'].latActive, sm['controlsState'].curvature)
      action = model.get_action_from_model(model_output, prev_action, lat_action_t, long_action_t, v_ego,
                                           wrap_curvature_hook(
                                             partial(blend_pair, blendful, blendful_alt, blend_input, alt_input, model_output,
                                                     v_ego, blendful_active, blendful_enabled),
                                             fm_lat_delay.correction, fm_geo.correction),
                                           lat_smooth_seconds=lat_smooth_seconds)
      # Blendful has finished its correction. Log the comparison before DH advances to the next frame.
      if borrow_trial is not None:
        borrow_trial.log(mdv2sp_send.modelDataV2SP, model_output, sm['fmCarState'], fm_fresh, v_ego, sm['carState'], DH,
                         blendful_active, blendful_enabled, lane_centering_enabled, blendful.model_curvature, blendful.min_speed)
      if 'plan' in model_output:
        plan_xy = model_output['plan'][0][:, Plan.POSITION]
        action.desiredCurvature = low_speed.crawl(action.desiredCurvature, prev_action.desiredCurvature, v_ego,
                                                  plan_xy[:, 0], plan_xy[:, 1], sm['carControl'].latActive)
      # FM Pilot Turn Boost: the model's turn head as it is in this request (its smoothing only on post-FOF models)
      turn_boost.update(model_turn_boost(model.adapter), v_ego, lat_smooth_seconds if model.generation is not None and model.generation >= 10 else 0.0,
                        low_speed.held, turn_boost_target)
      prev_action = action
      fill_model_msg(drivingdata_send, modelv2_send, model_output, action,
                     publish_state, meta_main.frame_id, meta_extra.frame_id, frame_id,
                     frame_drop_ratio, meta_main.timestamp_eof, model_execution_time, live_calib_seen, meta_constants)
      modelv2_send.modelV2.big = model.chestnut

      desire_state = modelv2_send.modelV2.meta.desireState
      l_lane_change_prob = desire_state[log.Desire.laneChangeLeft]
      r_lane_change_prob = desire_state[log.Desire.laneChangeRight]
      lane_change_prob = l_lane_change_prob + r_lane_change_prob
      left_edge, right_edge = RELC.update_and_fill(modelv2_send.modelV2, mdv2sp_send.modelDataV2SP, v_ego)
      # FM Pilot: Yellow Line Lane Change Block (FM_YellowLineLaneChangeBlock, off by default; Rivian's camera via
      # fmCarState, red panda): the same quiet block as a road edge
      if FM_YELLOW.update(sm['fmCarState'], fm_fresh, v_ego, a_ego=sm['carState'].aEgo):
        left_edge = True
        mdv2sp_send.modelDataV2SP.leftLaneChangeEdgeBlock = True
      DH.update(sm['carState'], sm['carControl'].latActive, lane_change_prob, left_edge, right_edge,
                lead=sm['radarState'].leadOne if sm.seen['radarState'] else None, curvature=sm['controlsState'].curvature,
                fm_car_state=sm['fmCarState'], fm_fresh=fm_fresh,
                road_edges=road_edges_at_truck(modelv2_send.modelV2),  # FM Pilot Low-Speed Blind Spot
                # FM Pilot Turn Plan (fm_turnd; only acts with FM_TurnPlanDesire on)
                fm_turn_plan=sm['fmTurnPlan'] if sm.seen['fmTurnPlan'] and sm.alive['fmTurnPlan'] else None,
                fm_turn_plan_age=time.monotonic() - sm.recv_time['fmTurnPlan'] if sm.seen['fmTurnPlan'] else math.inf)
      # FM Pilot Forget a Cancelled Turn (FM_TurnDesireClear, off by default): the turn request ended before the turn
      # started, so erase the turn from the model's desire history before its next run (logs fm_turn_desire_clear)
      forget_cancelled_turn(model, DH.turn_cancelled, fm_turn_clear_on)
      modelv2_send.modelV2.meta.laneChangeState = DH.lane_change_state
      modelv2_send.modelV2.meta.laneChangeDirection = DH.lane_change_direction
      mdv2sp_send.valid = modelv2_send.valid
      mdv2sp_send.modelDataV2SP.laneTurnDirection = DH.lane_turn_direction
      # FM Pilot Queue Guard (off by default: all false / 0)
      mdv2sp_send.modelDataV2SP.fmQueueHold = DH.fm_queue_hold
      mdv2sp_send.modelDataV2SP.fmQueueStraight = DH.fm_queue_straight
      mdv2sp_send.modelDataV2SP.fmParkBlindspotLeft = DH.fm_park_bs_left  # FM Pilot Low-Speed Blind Spot (off: false)
      mdv2sp_send.modelDataV2SP.fmParkBlindspotRight = DH.fm_park_bs_right
      fm_qg = DH.fm_queue_guard
      mdv2sp_send.modelDataV2SP.fmQueueRule = fm_qg.rule
      mdv2sp_send.modelDataV2SP.fmQueueRivianMatch = fm_qg.rivian_match
      if fm_qg.rivian_obj is not None:
        mdv2sp_send.modelDataV2SP.fmQueueRivianDist = float(fm_qg.rivian_obj.distance)
        mdv2sp_send.modelDataV2SP.fmQueueRivianLat = float(fm_qg.rivian_obj.lateral)
      mdv2sp_send.modelDataV2SP.blendfulCurvature = blendful.curvature
      mdv2sp_send.modelDataV2SP.blendfulTrust = float(blendful.trust)
      mdv2sp_send.modelDataV2SP.modelCurvature = float(blendful.model_curvature)
      mdv2sp_send.modelDataV2SP.blendfulGoingAround = bool(blendful.going_around)
      mdv2sp_send.modelDataV2SP.blendfulLeftProb = blendful.l_prob
      mdv2sp_send.modelDataV2SP.blendfulRightProb = blendful.r_prob
      mdv2sp_send.modelDataV2SP.blendfulLaneWidth = float(blendful.lane_width.x)
      mdv2sp_send.modelDataV2SP.fmBorrowSide = FM_BORROW.side
      mdv2sp_send.modelDataV2SP.fmBorrowWeight = float(FM_BORROW.weight)
      mdv2sp_send.modelDataV2SP.fmBorrowWidth = float(FM_BORROW.borrow_width)
      mdv2sp_send.modelDataV2SP.fmBorrowShift = float(FM_BORROW.shift_now)
      mdv2sp_send.modelDataV2SP.fmBorrowReason = int(FM_BORROW.reason)
      mdv2sp_send.modelDataV2SP.fmBorrowAltCurvature = float(blendful_alt.curvature)
      mdv2sp_send.modelDataV2SP.fmBorrowOn = fm_borrow_on
      mdv2sp_send.modelDataV2SP.fmBorrowScaleSamples = FM_BORROW.ratio.n
      mdv2sp_send.modelDataV2SP.fmTurnBoost = turn_boost.curvature  # FM Pilot Turn Boost, for controlsd and logs
      if fm_geo.weight > 0.0:  # FM Pilot Low-Speed Geometry: only the model's share of the request carries the boost
        mdv2sp_send.modelDataV2SP.fmTurnBoost = turn_boost.curvature * (1.0 - fm_geo.weight)
      mdv2sp_send.modelDataV2SP.fmTurnBoostScale = turn_boost.scale
      mdv2sp_send.modelDataV2SP.fmTurnBoostAvailable = turn_boost.available
      low_speed.fill(mdv2sp_send.modelDataV2SP)  # FM Pilot: crawl smoothing share + crawl hold state, for controlsd and logs
      fm_lat_delay.fill(mdv2sp_send.modelDataV2SP, lat_delay)  # the lateral delay the model was given, for controlsd and logs
      fm_geo.fill(mdv2sp_send.modelDataV2SP)  # FM Pilot Low-Speed Geometry: the pursuit curvature and its share
      drivingdata_send.drivingModelData.meta.laneChangeState = DH.lane_change_state
      drivingdata_send.drivingModelData.meta.laneChangeDirection = DH.lane_change_direction

      fill_pose_msg(posenet_send, model_output, meta_main.frame_id, vipc_dropped_frames, meta_main.timestamp_eof, live_calib_seen)
      pm.send('modelV2', modelv2_send)
      pm.send('drivingModelData', drivingdata_send)
      pm.send('cameraOdometry', posenet_send)
      pm.send('modelDataV2SP', mdv2sp_send)
    last_vipc_frame_id = meta_main.frame_id

if __name__ == "__main__":
  try:
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--demo', action='store_true', help='A boolean for demo mode.')
    args = parser.parse_args()
    main(demo=args.demo)
  except KeyboardInterrupt:
    cloudlog.warning(f"child {PROCESS_NAME} got SIGINT")
  except Exception:
    cloudlog.exception("modeld exception")
    raise
