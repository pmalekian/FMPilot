using Cxx = import "/include/c++.capnp";
$Cxx.namespace("cereal");

@0xb526ba661d550a59;

# custom.capnp: a home for empty structs reserved for custom forks
# These structs are guaranteed to remain reserved and empty in mainline
# cereal, so use these if you want custom events in your fork.

# DO rename the structs
# DON'T change the identifier (e.g. @0x81c2f05a394cf4af)

struct ModularAssistiveDrivingSystem {
  state @0 :ModularAssistiveDrivingSystemState;
  enabled @1 :Bool;
  active @2 :Bool;
  available @3 :Bool;

  enum ModularAssistiveDrivingSystemState {
    disabled @0;
    paused @1;
    enabled @2;
    softDisabling @3;
    overriding @4;
  }
}

struct IntelligentCruiseButtonManagement {
  state @0 :IntelligentCruiseButtonManagementState;
  sendButton @1 :SendButtonState;
  vTarget @2 :Float32;

  enum IntelligentCruiseButtonManagementState {
    inactive @0;      # No button press or default state
    preActive @1;     # Pre-active state before transitioning to increasing or decreasing
    increasing @2;    # Increasing speed
    decreasing @3;    # Decreasing speed
    holding @4;       # Holding steady speed
  }

  enum SendButtonState {
    none @0;
    increase @1;
    decrease @2;
  }
}

# Same struct as Log.RadarState.LeadData
struct LeadData {
  dRel @0 :Float32;
  yRel @1 :Float32;
  vRel @2 :Float32;
  aRel @3 :Float32;
  vLead @4 :Float32;
  dPath @6 :Float32;
  vLat @7 :Float32;
  vLeadK @8 :Float32;
  aLeadK @9 :Float32;
  fcw @10 :Bool;
  status @11 :Bool;
  aLeadTau @12 :Float32;
  modelProb @13 :Float32;
  radar @14 :Bool;
  radarTrackId @15 :Int32 = -1;

  aLeadDEPRECATED @5 :Float32;
}

struct SelfdriveStateSP @0x81c2f05a394cf4af {
  mads @0 :ModularAssistiveDrivingSystem;
  intelligentCruiseButtonManagement @1 :IntelligentCruiseButtonManagement;
  buttonsPressed @2 :UInt16;
  buttonsReleaseToggle @3 :UInt16;

  enum AudibleAlert {
    none @0;

    engage @1;
    disengage @2;
    refuse @3;

    warningSoft @4;
    warningImmediate @5;

    prompt @6;
    promptRepeat @7;
    promptDistracted @8;

    # unused, these are reserved for upstream events so we don't collide
    reserved9 @9;
    reserved10 @10;
    reserved11 @11;
    reserved12 @12;
    reserved13 @13;
    reserved14 @14;
    reserved15 @15;
    reserved16 @16;
    reserved17 @17;
    reserved18 @18;
    reserved19 @19;
    reserved20 @20;
    reserved21 @21;
    reserved22 @22;
    reserved23 @23;
    reserved24 @24;
    reserved25 @25;
    reserved26 @26;
    reserved27 @27;
    reserved28 @28;
    reserved29 @29;
    reserved30 @30;

    promptSingleLow @31;
    promptSingleHigh @32;
  }
}

struct ModelManagerSP @0xaedffd8f31e7b55d {
  activeBundle @0 :ModelBundle;
  selectedBundle @1 :ModelBundle;
  availableBundles @2 :List(ModelBundle);

  struct DownloadUri {
    uri @0 :Text;
    sha256 @1 :Text;
  }

  enum DownloadStatus {
    notDownloading @0;
    downloading @1;
    downloaded @2;
    cached @3;
    failed @4;
    verifying @5;
  }

  struct DownloadProgress {
    status @0 :DownloadStatus;
    progress @1 :Float32;
    eta @2 :UInt32;
    speed @3 :Float32;
    canceling @4 :Bool;
    resuming @5 :Bool;
  }

  struct Chunk {
    fileName @0 :Text;
    sha256 @1 :Text;
  }

  struct Artifact {
    fileName @0 :Text;
    downloadUri @1 :DownloadUri;
    downloadProgress @2 :DownloadProgress;
    chunks @3 :List(Chunk);
  }

  struct Model {
    type @0 :Type;
    artifact @1 :Artifact;  # Main artifact
    metadata @2 :Artifact;  # Metadata artifact

    enum Type {
      supercombo @0;
      navigation @1;
      vision @2;
      policy @3;
      offPolicy @4;
      onPolicy @5;
      chunked @6;
    }
  }

  enum Runner {
    snpe @0;
    tinygrad @1;
    stock @2;
  }

  struct Override {
    key @0 :Text;
    value @1 :Text;
  }

  struct ModelBundle {
    index @0 :UInt32;
    internalName @1 :Text;
    displayName @2 :Text;
    models @3 :List(Model);
    status @4 :DownloadStatus;
    generation @5 :UInt32;
    environment @6 :Text;
    runner @7 :Runner;
    is20hz @8 :Bool;
    ref @9 :Text;
    minimumSelectorVersion @10 :UInt32;
    overrides @11 :List(Override);
  }
}

struct LongitudinalPlanSP @0xf35cc4560bbf6ec2 {
  longitudinalPlanSource @1 :LongitudinalPlanSource;
  smartCruiseControl @2 :SmartCruiseControl;
  speedLimit @3 :SpeedLimit;
  vTarget @4 :Float32;
  aTarget @5 :Float32;
  events @6 :List(OnroadEventSP.Event);
  e2eAlerts @7 :E2eAlerts;
  accelerationControlBoostRequestedDEPRECATED @8 :Float32;
  # "Use Legacy (Chill) Speed Control" on: the planner is leaving the model's request out (what it is doing, which can lag
  # the setting by up to half a second). Only set where openpilot controls the speed. Named for off so logs and
  # branches without the field read as the model on.
  modelSpeedOff @9 :Bool;

  # FM Pilot: Set Speed Assist (FM_SetSpeedAssist), for logs only
  fmSetSpeedAssist @10 :Float32;      # m/s^2 added to the driving model's request this frame, personality accel boost not included
  fmSetSpeedAssistState @11 :UInt8;   # 0 off, 1 on and adding nothing, 2 boosting, 3 engage grace

  deprecated :group {
    dec @0 :DynamicExperimentalControlDEPRECATED;
  }

  struct DynamicExperimentalControlDEPRECATED {
    state @0 :DynamicExperimentalControlState;
    enabled @1 :Bool;
    active @2 :Bool;

    enum DynamicExperimentalControlState {
      acc @0;
      blended @1;
    }
  }

  struct SmartCruiseControl {
    vision @0 :Vision;
    map @1 :Map;
    curve @2 :Curve;

    struct Vision {
      state @0 :VisionState;
      vTarget @1 :Float32;
      aTarget @2 :Float32;
      currentLateralAccel @3 :Float32;
      maxPredictedLateralAccel @4 :Float32;
      enabled @5 :Bool;
      active @6 :Bool;
    }

    struct Map {
      state @0 :MapState;
      vTarget @1 :Float32;
      aTarget @2 :Float32;
      enabled @3 :Bool;
      active @4 :Bool;
    }

    # Curve-aware longitudinal: profile + backward-pass feedforward + reactive lateral-load governor.
    struct Curve {
      state @0 :CurveState;
      vTarget @1 :Float32;
      aTarget @2 :Float32;
      latAccelTarget @3 :Float32;    # a_lat_max the feedforward planned to (the "feel"/EPS budget)
      latAccelMeasured @4 :Float32;  # measured lateral load the governor is regulating
      governorActive @5 :Bool;       # reactive governor is trimming speed / fading throttle
      enabled @6 :Bool;
      active @7 :Bool;
    }

    enum CurveState {
      disabled @0; # System disabled or inactive.
      cruise @1;   # No constraining curve ahead.
      slowing @2;  # Decelerating ahead of a curve (feedforward backward pass).
      curve @3;    # Holding the curve speed through the turn.
      governing @4; # Reactive governor trimming to keep lateral load within the steering limit.
    }

    enum VisionState {
      disabled @0; # System disabled or inactive.
      enabled @1; # No predicted substantial turn on vision range.
      entering @2; # A substantial turn is predicted ahead, adapting speed to turn comfort levels.
      turning @3; # Actively turning. Managing acceleration to provide a roll on turn feeling.
      leaving @4; # Road ahead straightens. Start to allow positive acceleration.
      overriding @5; # System overriding with manual control.
    }

    enum MapState {
      disabled @0; # System disabled or inactive.
      enabled @1; # No predicted substantial turn on map range.
      turning @2; # Actively turning. Managing acceleration to provide a roll on turn feeling.
      overriding @3; # System overriding with manual control.
    }
  }

  struct SpeedLimit {
    resolver @0 :Resolver;
    assist @1 :Assist;

    struct Resolver {
      speedLimit @0 :Float32;
      distToSpeedLimit @1 :Float32;
      source @2 :Source;
      speedLimitOffset @3 :Float32;
      speedLimitLast @4 :Float32;
      speedLimitFinal @5 :Float32;
      speedLimitFinalLast @6 :Float32;
      speedLimitValid @7 :Bool;
      speedLimitLastValid @8 :Bool;
    }

    struct Assist {
      state @0 :AssistState;
      enabled @1 :Bool;
      active @2 :Bool;
      vTarget @3 :Float32;
      aTarget @4 :Float32;
    }

    enum Source {
      none @0;
      car @1;
      map @2;
    }

    enum AssistState {
      disabled @0;
      inactive @1; # No speed limit set or not enabled by parameter.
      preActive @2;
      pending @3; # Awaiting new speed limit.
      adapting @4; # Reducing speed to match new speed limit.
      active @5; # Cruising at speed limit.
    }
  }

  enum LongitudinalPlanSource {
    cruise @0;
    sccVision @1;
    sccMap @2;
    speedLimitAssist @3;
    curveSpeed @4;
  }

  struct E2eAlerts {
    greenLightAlert @0 :Bool;
    leadDepartAlert @1 :Bool;
  }
}

struct OnroadEventSP @0xda96579883444c35 {
  events @0 :List(Event);

  struct Event {
    name @0 :EventName;

    # event types
    enable @1 :Bool;
    noEntry @2 :Bool;
    warning @3 :Bool;   # alerts presented only when  enabled or soft disabling
    userDisable @4 :Bool;
    softDisable @5 :Bool;
    immediateDisable @6 :Bool;
    preEnable @7 :Bool;
    permanent @8 :Bool; # alerts presented regardless of openpilot state
    overrideLateral @10 :Bool;
    overrideLongitudinal @9 :Bool;
  }

  enum EventName {
    lkasEnable @0;
    lkasDisable @1;
    manualSteeringRequired @2;
    manualLongitudinalRequired @3;
    silentLkasEnable @4;
    silentLkasDisable @5;
    silentBrakeHold @6;
    silentWrongGear @7;
    silentReverseGear @8;
    silentDoorOpen @9;
    silentSeatbeltNotLatched @10;
    silentParkBrake @11;
    controlsMismatchLateral @12;
    hyundaiRadarTracksConfirmed @13;
    experimentalModeSwitchedDEPRECATED @14;
    wrongCarModeAlertOnly @15;
    pedalPressedAlertOnly @16;
    laneTurnLeft @17;
    laneTurnRight @18;
    speedLimitPreActive @19;
    speedLimitActive @20;
    speedLimitChanged @21;
    speedLimitPending @22;
    e2eChime @23;
    laneChangeRoadEdge @24;
    bigModelReady @25;
    belowMadsMinEngageSpeed @26;
    rivianAngleDeactivated @27;
    rivianAngleReactivated @28;
    rivianHoldToDeactivate @29;
    rivianHoldToReactivate @30;
    rivianDeactivateTimeout @31;
    rivianActivateTimeout @32;
    rivianDeactivateCanceled @33;
    rivianActivateCanceled @34;
    jetlinkReady @35;
    jetlinkLinkLost @36;
    jetlinkChime @37;
  }
}

struct CarParamsSP @0x80ae746ee2596b11 {
  flags @0 :UInt32;        # flags for car specific quirks in sunnypilot
  safetyParam @1 : Int16;  # flags for sunnypilot's custom safety flags
  pcmCruiseSpeed @3 :Bool;
  intelligentCruiseButtonManagementAvailable @4 :Bool;
  enableGasInterceptor @5 :Bool;

  neuralNetworkLateralControl @2 :NeuralNetworkLateralControl;

  struct NeuralNetworkLateralControl {
    model @0 :Model;
    fuzzyFingerprint @1 :Bool;

    struct Model {
      path @0 :Text;
      name @1 :Text;
    }
  }
}

struct CarControlSP @0xa5cd762cd951a455 {
  mads @0 :ModularAssistiveDrivingSystem;
  params @1 :List(Param);
  leadOne @2 :LeadData;
  leadTwo @3 :LeadData;
  intelligentCruiseButtonManagement @4 :IntelligentCruiseButtonManagement;
  laneCentering @5 :LaneCentering;

  # FM Pilot: steering state of this frame, for logs only
  fmSteerController @6 :FmSteerController;  # the torque controller built for this drive
  fmValuesStatus @7 :FmValuesStatus;        # what became of the saved steering values at the start of this drive
  fmValuesActive @8 :Bool;                  # the saved values acted this frame (no driver, safety or curvature limit in the way)
  fmTorqueHeadroom @9 :Float32;             # the controller's steer_max, 1.0 unless the FM Max tune is on. 0 = not published
  fmTurnTorque @10 :Float32;                # Turn Assist torque added, in the units and sign of actuators.torque (positive left)
  fmTurnCurvature @11 :Float32;             # 1/m, Turn Assist curvature added to the request. positive is to the right
  fmTurnUnlock @12 :UInt8;                  # Turn Assist curvature ramp: 0 idle, 1 unlocked at a crawl, 2 rolling turn, 3 turn ended
  fmTurnAssistOn @13 :Bool;                 # fmTurnMode is 1, StarPilot Turn Assist
  fmTurnHintOn @14 :Bool;                   # FM_TurnDesire as adopted by controlsd isn't off: Turn Assist's curvature ramps need one
  fmCrawlGuard @15 :Bool;                   # FM_CrawlGuard changed the accel request at this crawl: from there until 1 m/s or the end of the braking plan
  fmTurnMode @16 :UInt8;                    # FM_TurnMode as adopted by controlsd (a change waits for no signal and no maneuver): 0 off, 1 StarPilot Turn Assist,
                                            # 2 EVP Follow Path
  fmFollowPathCurvature @17 :Float32;       # 1/m, what EVP Follow Path added to the request. positive is to the right
  fmWobbleDamping @18 :Float32;             # FM_WobbleDamping: 0 off or bypassed (a turn, the wheel behind, too slow or fast), 1 fully damped
  fmFinishTurn @19 :UInt8;                  # FM_FinishTurn: 0 idle, 1 the planned turn is known, 2 steering, 3 would steer (a left turn, or switched off)
  fmFinishTurnCurvature @20 :Float32;       # 1/m, what it adds to the request, with fmFinishTurn 3 what it would add. positive is to the right
  fmTurnTurned @21 :Float32;                # deg turned to the signaled side
  fmTurnPlanned @22 :Float32;               # deg the model still plans to turn that way
  fmTurnTotal @23 :Float32;                 # deg, the whole turn as the model planned it at the start. 0 = not known

  enum FmSteerController {
    stock @0;
    stockV0 @1;
    starPilot @2;
  }

  enum FmValuesStatus {
    off @0;           # the setting is off
    applied @1;
    refused @2;       # a bad value or a combined limit broken, so none of them are used
    notSupported @3;  # this controller can't take them (V0, NNLC, jerk-aware)
  }

  struct LaneCentering {
    active @0 :Bool;         # the lane lines passed every gate this frame
    holding @1 :Bool;        # inside the deadband, so deliberately doing nothing
    correction @2 :Float32;  # 1/m, signed, the curvature actually added. positive is to the right
    offset @3 :Float32;      # m, signed, distance off the aim point before the deadband is taken out
    clipped @4 :Bool;        # the raw demand hit MAX_RAW_CORRECTION and was cut back
    singleLine @5 :Bool;     # One-Line Mode is in charge: only one line is trusted and the car is kept clear of it
    lineSide @6 :Int8;       # which side of the car that line is on, signed like correction: +1 right, -1 left, 0 when not in One-Line Mode
  }

  struct Param {
    key @0 :Text;
    type @2 :ParamType;
    value @3 :Data;

    valueDEPRECATED @1 :Text; # The data type change may cause issues with backwards compatibility.
  }

  enum ParamType {
    string @0;
    bool @1;
    int @2;
    float @3;
    time @4;
    json @5;
    bytes @6;
  }
}

struct BackupManagerSP @0xf98d843bfd7004a3 {
  backupStatus @0 :Status;
  restoreStatus @1 :Status;
  backupProgress @2 :Float32;
  restoreProgress @3 :Float32;
  lastError @4 :Text;
  currentBackup @5 :BackupInfo;
  backupHistory @6 :List(BackupInfo);

  enum Status {
    idle @0;
    inProgress @1;
    completed @2;
    failed @3;
  }

  struct Version {
    major @0 :UInt16;
    minor @1 :UInt16;
    patch @2 :UInt16;
    build @3 :UInt16;
    branch @4 :Text;
  }

  struct MetadataEntry {
    key @0 :Text;
    value @1 :Text;
    tags @2 :List(Text);
  }

  struct BackupInfo {
    deviceId @0 :Text;
    version @1 :UInt32;
    config @2 :Text;
    isEncrypted @3 :Bool;
    createdAt @4 :Text;  # ISO timestamp
    updatedAt @5 :Text;  # ISO timestamp
    sunnypilotVersion @6 :Version;
    backupMetadata @7 :List(MetadataEntry);
  }
}

struct CarStateSP @0xb86e6369214c01c8 {
  speedLimit @0 :Float32;

  # FM Pilot, for logs only: the Rivian hand-over between angle and torque. One frame (10 ms) old: card publishes this
  # before it applies the next carControl.
  fmHandoverMode @1 :UInt8;       # the mode in use: opendbc car/rivian/values.py RivianHandoverMode
  fmReleaseReason @2 :UInt8;      # what gave torque the wheel, 0 while angle steers: RivianReleaseReason, same file
  fmAssistYield @3 :Float32;      # Assist Yield: 1 = the torque request goes through, 0 = held back; only on a Rivian
  fmDriverTorque @4 :Float32;     # Nm, positive left: the driver's hand without the steering wheel's own inertia; 0 = no estimate in this mode
  fmPushImpulse @5 :Float32;      # Angle-Torque Overlap, Nm*s: how much the driver has pushed towards a release
  fmOverlapState @6 :UInt8;       # Angle-Torque Overlap: 0 off, 1 torque prepared under the angle, 2 waiting for the rack, 3 blending
  fmPreloadTorque @7 :Float32;    # Angle-Torque Overlap: torque prepared under the angle, counts
  fmHandbackOffset @8 :Float32;   # Angle-Torque Overlap: what the hand-back still holds the angle command away from the target, deg
  fmRequestReported @9 :Bool;     # carOutput's torque was openpilot's request, not the smoothed torque sent (FM_TorqueSmoothingNotLimit)
  fmSoftnessLevel @10 :UInt8;     # DD Softness on the angle command (FM_SmoothingMode 2): 1 light, 2 medium, 3 heavy. 0 = not in use
  fmSoftness @11 :Float32;        # deg, how far it holds the angle command back from openpilot's angle. AP's smoothing: carParams.lateralSmoothSeconds
  fmGiveWay @13 :Float32;         # Give Way to Your Hand (FM_GiveWay): 1 = the torque request goes through, 0 = held back
  fmExitDamping @12 :Float32;     # Smooth Exit After a Correction (FM_SmoothExit): counts taken off the torque request, positive left. 0 = not acting
}

struct LiveMapDataSP @0xf416ec09499d9d19 {
  speedLimitValid @0 :Bool;
  speedLimit @1 :Float32;
  speedLimitAheadValid @2 :Bool;
  speedLimitAhead @3 :Float32;
  speedLimitAheadDistance @4 :Float32;
  roadName @5 :Text;
}

struct ModelDataV2SP @0xa1680744031fdb2d {
  laneTurnDirection @0 :TurnDirection;
  leftLaneChangeEdgeBlock @1 :Bool;
  rightLaneChangeEdgeBlock @2 :Bool;
  blendfulCurvature @3 :Float32;
  blendfulTrust @4 :Float32;
  modelCurvature @5 :Float32;
  blendfulGoingAround @6 :Bool;
  blendfulLeftProb @7 :Float32;
  blendfulRightProb @8 :Float32;
  blendfulLaneWidth @9 :Float32;

  # FM Pilot, for logs only
  fmTurnHint @10 :UInt8;            # turn hint sent to the model this frame, as log.Desire: 0 none, 1 turnLeft, 2 turnRight
  fmTurnHintReason @11 :UInt8;      # why it was or wasn't sent, codes in controls/lib/fm_turn/helpers.py. 0 = hint off
  fmTurnHintRepeats @12 :UInt8;     # repeats sent for this signal, the first hint not counted
  fmBlendfulMinSpeed @13 :Float32;  # m/s, Blendful minimum speed in use. 0 = not published
  fmBlendfulTurnRelease @14 :Bool;  # FM_BlendfulTurnRelease is in use: it is on, and so is Blendful
  fmBlendfulLetGo @15 :Bool;        # Blendful let go this frame because of it: without it, it would have been centering
  fmLowSpeedCurvature @16 :Bool;    # FM_StarPilotLowSpeedCurvature is in use with this model
  fmCreepCorrection @17 :Float32;   # 1/m, its creep turn correction in modelV2.action.desiredCurvature. positive is to the right
  fmTurnDesire @18 :UInt8;          # FM_TurnDesire as adopted: 0 off (or not a Rivian), 1 Lane Turn Desire, 2 Automatic Turn Initiation
  fmRepeatDesires @19 :UInt8;       # FM_RepeatDesires as adopted: 0 off, 1 stock, 2 EVPilot
  fmTurnDirection @20 :TurnDirection;  # the signaled turn the model has been told about, by either: what EVP Follow Path acts on
  fmTurnStopHeld @21 :Bool;         # FM_TurnStopCheck holds off a Lane Turn Desire (and with it EVP Follow Path) this frame
  fmWheelHeld @22 :Bool;            # FM_HoldWheelAtStop: stopped, and the request is the wheel where the driver left it
  fmBlendfulAim @23 :UInt8;         # what Blendful goes by: 0 its own rules, 1 the distance from a center line (FM_BlendfulCenterLine),
                                    # 2 the right curb (FM_BlendfulRightCurb)
  fmCurbDistance @24 :Float32;      # m, the middle of the truck to the right curb in use. 0 = none
  fmCurbTrust @25 :Float32;         # 0 to 1, how much the right curb steers
  fmCurbParked @26 :Bool;           # something stands at the right curb, or was just passed: the curb doesn't steer

  enum TurnDirection {
    none @0;
    turnLeft @1;
    turnRight @2;
  }
}

struct GpsLocationSP @0xcb9fd56c7057593a {
  latitude @0 :Float64;
  longitude @1 :Float64;
  speed @2 :Float32;
  bearingDeg @3 :Float32;
  horizontalAccuracy @4 :Float32;  # m
  bearingAccuracyDeg @5 :Float32;
  hasFix @6 :Bool;
  gpsOK @7 :Bool;  # a raw fix arrived in the last 2 s
  fused @8 :Bool;  # false while passing the raw fix through
}

struct CustomReserved11 @0xc2243c65e0340384 {
}

struct CustomReserved12 @0x9ccdc8676701b412 {
}

struct CustomReserved13 @0xcd96dafb67a082d0 {
}

struct CustomReserved14 @0xb057204d7deadf3f {
}

struct CustomReserved15 @0xbd443b539493bc68 {
}

struct CustomReserved16 @0xfc6241ed8877b611 {
}

struct CustomReserved17 @0xa30662f84033036c {
}

struct CustomReserved18 @0xc86a3d38d13eb3ef {
}

struct CustomReserved19 @0xa4f1eb3323f5f582 {
}
