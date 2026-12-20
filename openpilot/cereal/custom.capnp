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
    promptSpeedLimitRaise @33;  # EVPilot: Speed Limit Follow raising the set speed; plays in Quiet Mode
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
  fmCameraCurve @10 :FmCameraCurve;  # FM Pilot (its @9 on the fm-sync/evp line; 9 is modelSpeedOff here)

  # Log-only caps evaluated as if the feature were enabled, regardless of its setting.
  # The existing fmCameraCurve alone reports the live state and is the only one used by the UI.
  fmCameraCurveShadow @11 :FmCameraCurve;     # current near curvature
  fmCameraCurveTrial @12 :FmCameraCurve;      # full-width quadratic field
  fmCameraShadowValid @13 :Bool;              # both comparison runs completed this step

  # FM Pilot Camera Curve Speed (sunnypilot/selfdrive/controls/lib/fm_camera_curve.py)
  struct FmCameraCurve {
    state @0 :UInt8;          # 0 off, 1 watching, 2 capping, 3 leaving
    enabled @1 :Bool;         # FM_CameraCurveSpeed
    active @2 :Bool;          # a cap is applied
    aCap @3 :Float32;         # m/s^2 (0 when not active)
    curvature @4 :Float32;    # 1/m, the filtered lane-centre curvature, positive right (0 = none)
    lateralAccel @5 :Float32; # m/s^2, v^2 |curvature|
    vTarget @6 :Float32;      # m/s, the speed that gives 2.0 m/s^2 (100 = none)
    holding @7 :Bool;         # holding the pre-lane-change value
    curvatureValid @8 :Bool;  # filtered reading available, including a straight road
  }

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
    follow @2 :Follow;  # EVPilot (Rivian): move the set speed to the limit unless the driver denies it

    struct Follow {
      state @0 :FollowState;
      target @1 :Float32;   # m/s, the set speed a pending or applied change goes to
      keep @2 :Float32;     # m/s, the set speed a deny keeps
      counter @3 :UInt32;   # +1 for every applied change; the car sets its set speed to target when it changes
      confirm @4 :Bool;     # a raise that needs a + click to accept (below 50 mph / 80 km/h); ignored otherwise
      ahead @5 :Bool;       # FM Pilot: the pending change is a lower map limit ahead, handed on early
    }

    enum FollowState {
      off @0;
      idle @1;
      pending @2;   # chimed, applies after the deny window unless the set speed is changed
    }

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
    accTurnedOffByCar @38;  # EVPilot (Rivian): the stock ACM left ACC on its own while openpilot was engaged
    speedLimitFollowPending @39;  # EVPilot (Rivian): set speed moves to the new speed limit unless the driver changes it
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
  fmTurnStartCut @6 :Float32;  # FM Pilot No Swing-Out at the Start of a Turn: 1/m taken off the request, positive right
  fmSoftStopFb @7 :FmSoftStopFb;  # FM Pilot Soft Final Stop feedback candidate (fm_soft_stop_fb.py), logged every frame
  laneGuard @8 :LaneGuardState;  # FM Pilot: EVPilot's Lane Guard (its @5 is AdventurePilot's laneCentering here)
  fmJunctionTurn @9 :FmJunctionTurn;  # FM Pilot Junction Turn (FM_JunctionTurn, fm_junction_turn.py)
  fmKeepRight @10 :FmKeepRight;  # FM Pilot Keep Right / Parked Car Room (fm_keep_right.py)
  fmLatPredictive @11 :FmLatPredictive;  # FM Pilot Predictive Steering Request (FM_LatPredictive, fm_lat_predictive.py)
  fmMaxLateralAccel @12 :Float32;  # m/s^2, clip_curvature's lateral cap in force (FM_MaxLateralAccel; 3.0 = openpilot's)

  # computed and logged with the setting off too (what it would send); curvatures 1/m, positive right
  struct FmLatPredictive {
    on @0 :Bool;           # FM_LatPredictive
    action @1 :Float32;    # modelV2.action.desiredCurvature as controlsd read it this frame
    filtered @2 :Float32;  # kappa_f: the action filtered against the plan's forecast at the last model frame
    slope @3 :Float32;     # 1/m per s, the plan's curvature rate at the action's horizon (limited)
    tau @4 :Float32;       # s since that model frame arrived, 0-0.06
    request @5 :Float32;   # kappa_f + slope x tau: sent on in place of the action when on
  }

  struct FmKeepRight {
    active @0 :Bool;
    reason @1 :UInt8;          # not active because: 0 (active), 1 off, 2 map (not two-way unlaned), 3 real lane lines, 4 edges / width, 5 speed, 6 blinker / turn, 7 driver
    width @2 :Float32;         # m, road width from the comma model's edges at the truck
    dNow @3 :Float32;          # m, the right edge from the truck (model frame)
    dTarget @4 :Float32;       # m, the target distance from the right edge (his rule)
    added @5 :Float32;         # 1/m added, positive right
    blendfulRemoved @6 :Float32;  # 1/m of Blendful's push taken out
    room @7 :Bool;             # Parked Car Room is moving the target left now
    objDist @8 :Float32;       # m to the nearest stopped object on the right (-1 none)
    objLat @9 :Float32;        # m, its lateral (+ right)
  }

  struct FmJunctionTurn {
    state @0 :UInt8;       # 0 off, 1 armed (junction ahead), 2 active (turning), 3 done for this junction, 4 exit settle
    added @1 :Float32;     # 1/m added to the request, positive right
    target @2 :Float32;    # 1/m the geometric profile asks for now, positive right
    psi @3 :Float32;       # deg turned toward the turn (since arming)
    psiTotal @4 :Float32;  # deg the profile turns through
    radius @5 :Float32;    # m, the junction's path radius x radiusScale: the R the profile uses
    aLatCap @6 :Float32;   # m/s^2, the lateral acceleration the profile is capped at (FM_JunctionTurnAlat; 2.5 default)
    radiusScale @7 :Float32;  # the profile's R over the map's (FM_JunctionTurnRadiusScale / 100; 1.0 default), as set now
    endShare @8 :Float32;     # psiTotal over the map's turn angle (FM_JunctionTurnEnd / 100; 0.9 default), as set now
    handBack @9 :Float32;     # share of the addition kept this frame (FM_JunctionTurnHandBack fade; 1 = all, off = 1)
    turnInDistance @10 :Float32;  # m to Junction Turn's own turn-in point (negative past it; 0 when no turn / no path)
    entryByDistance @11 :Bool;    # Start the Turn at the Corner (FM_JunctionTurnBlinkerStart) is setting the request now
  }

  # FM Pilot Soft Final Stop feedback candidate: shadow by default (it only logs what it would send); it is what is sent
  # only with the hidden FM_SoftFinalStopFeedback param (no Sunnylink entry until longitudinal-active logs check it)
  struct FmSoftStopFb {
    state @0 :UInt8;         # 0 off (not stopping), 1 easing, 2 normal path, 3 stopped (ramping, hold not confirmed), 4 hold confirmed
    reason @1 :UInt8;        # why the normal path: 0 none, 1 stale 0x152/0x208 feedback, 2 stronger braking (the plan, or a
                             # request at stopAccel when the stop begins), 3 closing gap, 4 stalled / too slow, 5 retired
                             # (was the VDM's strong request: now vdmStrong, log only), 6 time limit, 7 above the soft speed
                             # (not latched), 8 the ramp reached stopAccel above the soft speed, 9 radarState stale
    accel @2 :Float32;       # m/s^2, what the candidate sends / would send
    stockAccel @3 :Float32;  # m/s^2, the stock stopping ramp from the same start
    softAccel @4 :Float32;   # m/s^2, today's Soft Final Stop (FM_SoftFinalStop) from the same start
    active @5 :Bool;         # the candidate's value was sent (FM_SoftFinalStopFeedback on)
    timeToStop @6 :Float32;  # s, speed / -aEgo; -1 = not slowing, 0 = stopped
    stopGap @7 :Float32;     # m, the lead's distance less how far it rolls back meanwhile, less the truck's stop at -aEgo
                             # (100 = no lead)
    holdTime @8 :Float32;    # s from standstill to the VDM's confirmed hold (0 until confirmed)
    vdmStrong @9 :Bool;      # the VDM asked for more than 700 Nm of friction while rolling in this stop (logged only)
    frictionTime @10 :Float32;  # s from standstill until the applied friction (0x208) reaches 80 % of the VDM's request
                                # (>= 100 Nm, any type; 0 until then), next to holdTime (type 2 confirmed)
    rollSpeed @11 :Float32;  # m/s, vEgo of largest size after standstill, once vEgo has settled (negative = rolling back)
  }

  struct LaneGuardState {
    enabled @0 :Bool;           # the LaneGuardEnabled setting
    active @1 :Bool;            # guarding: openpilot steering, the driver not, above 8 m/s
    pausedReason @2 :PausedReason;  # openpilot steers but lane guard does not (laneChange: only the road edges are guarded)
    curvature @3 :Float32;      # 1/m added to the model's desired curvature, positive pushes right (away from the left)
    source @4 :Source;          # what the push is away from
    leftLineGuarded @5 :Bool;
    rightLineGuarded @6 :Bool;
    leftEdgeGuarded @7 :Bool;
    rightEdgeGuarded @8 :Bool;
    leftGap @9 :Float32;        # m, body to the nearest guarded line or edge, negative is over it, 0 when nothing is guarded
    rightGap @10 :Float32;
    # FM Pilot Lane Guard: Watch the Side Sensors: m, body to what the side ultrasonics see, 0 when nothing is guarded
    leftObjectGap @11 :Float32;
    rightObjectGap @12 :Float32;
    # FM Pilot (AdventurePilot port): 1/m of the lane-line push left out because the centering (AP Lane Centering or
    # Blendful) already pushes that way (signed like curvature, before Lane Guard's own smoothing); 0 when none
    centeringCut @13 :Float32;

    enum PausedReason {
      none @0;
      driverSteering @1;
      laneChange @2;   # the blinker, a lane change, or the second after one
      slow @3;
    }

    enum Source {
      none @0;
      laneLine @1;
      roadEdge @2;
      ultrasonic @3;   # FM Pilot: something the side ultrasonics see beside the body
    }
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
  # FM Pilot: fields 10-24 keep FM Pilot's numbers (fm-sync/evp line), so its logs and tools read both
  fmQueueHold @10 :Bool;        # FM Pilot Queue Guard: the turn desire is withheld
  fmQueueStraight @11 :Int8;    # FM Pilot Keep Steering Straight During a Hold: side to cap (+1 right, -1 left, 0 none)
  fmParkBlindspotLeft @12 :Bool;   # FM Pilot Low-Speed Blind Spot (side ultrasonics), with the toggle on
  fmParkBlindspotRight @13 :Bool;
  # FM Pilot Queue Guard, Catch a Crawling Queue (FM_TurnQueueGuardRivian): what holds and what Rivian's camera says
  fmQueueRule @14 :UInt8;          # 0 none, 1 stopped behind a car, 2 creep, 3 rolling up (approach), 4 crawl (camera-confirmed)
  fmQueueRivianMatch @15 :UInt8;   # the camera vs the radar lead: 0 not checked, 1 no fresh list, 2 no match, 3 two candidates,
                                   # 4 matched but out of the path, 5 confirmed in the path, 6 matching failed (today's
                                   # rules only); checked on left turns only (fm_queue_rivian.py)
  fmQueueRivianDist @16 :Float32;  # m, the matched camera object (0 none)
  fmQueueRivianLat @17 :Float32;   # m positive right, the matched camera object
  # FM Pilot Borrow a Missing Lane Line (sunnypilot/modeld_v2/fm_lane_borrow.py; FM_BlendfulBorrowLine). Computed
  # whenever Blendful is on; it only drives Blendful with the toggle on.
  fmBorrowSide @18 :Int8;              # the comma line being borrowed: -1 left, +1 right, 0 none (kept while that
                                       # side stays missing, so one dropout gets one 3 s cap)
  fmBorrowWeight @19 :Float32;         # 0-1, the fade
  fmBorrowWidth @20 :Float32;          # m, the lane width from Rivian (scaled to the comma's) the borrowed line sits at
  fmBorrowShift @21 :Float32;          # m, comma minus Rivian on the shared stripe this frame (NaN: not measured)
  fmBorrowReason @22 :UInt8;           # 0 borrowing, 1 off, 2 both seen, 3 no confident line, 4 suppressed (turn,
                                       # hold, lane change), 5 slow, 6 Rivian stale, 7 Rivian lines, 8 no recent width,
                                       # 9 width, 10 shared stripe, 11 width moving, 12 capped, 13 Rivian's lines
                                       # diverge (split, taper), 14 settling (the entry debounce)
  fmBorrowAltCurvature @23 :Float32;   # 1/m, Blendful's correction from the variant not driving (with the borrow while
                                       # the toggle is off, without it while on); blendfulCurvature is the one driving
  fmBorrowOn @24 :Bool;                # FM_BlendfulBorrowLine
  # FM Pilot: the slow-speed steering aids as modeld applied them this frame (fm_low_speed_steering.py; both settings
  # can change mid-drive, so initData alone can't tell)
  fmLatSmoothScale @25 :Float32;       # 0-1, share of CarParams.lateralSmoothSeconds in use (FM_AngleLowSpeedSmoothing:
                                       # 1 on, 0 off, between = easing over 1 s after a change); valid when fmCrawlHold > 0
  fmCrawlHold @26 :UInt8;              # FM_AngleCrawlHold: 0 not reported (older logs), 1 off, 2 on, 3 on and holding
                                       # (request replaced this frame), 4 leaving a hold: crossfading back to the request
                                       # (setting turned off 1 s; since AP d2bfa70f2 also speed above the hold speed 2 s,
                                       # path bending 0.5 s)
  # FM Pilot Turn Boost (FM_TurnBoostScale): the model's turn head output (fm_turn_boost, only models compiled on the comma
  # with it) as curvature in the request, and the share of it controlsd keeps (fm_turn_boost.py)
  fmTurnBoost @27 :Float32;            # 1/m, same sign as desiredCurvature, smoothed like the request; 0 without the output
  fmTurnBoostScale @28 :Float32;       # 0-1 kept share (eased 1/s); 1 = unchanged
  fmTurnBoostAvailable @29 :Bool;      # the running model exposes the boost

  # Log-only full-width lane comparison. Existing fmBorrow* fields keep their original meaning.
  fmBorrowTrial @30 :BorrowTrial;
  fmBorrowScaleSamples @31 :UInt32;    # original Borrow width learner
  # FM Pilot Extra Lateral Delay (FM_LatDelayExtra, fm_lat_delay.py)
  fmLatDelay @32 :Float32;             # s, the lateral delay modeld gave the model this frame (lagd or its cached value +
                                       # crawl smoothing + the extra); action_t = this + 0.075. 0 = not reported
  fmLatDelayExtra @33 :Float32;        # s, the extra in it (the slider, eased in); 0 = off
  fmLatDelayShift @34 :Float32;        # 1/m positive right, the plan shift added to the model's curvature this frame:
                                       # kappa_plan(t_a + extra) - kappa_plan(t_a), within +-0.05; 0 = off
  # FM Pilot Low-Speed Geometry (FM_LowSpeedGeometry, fm_low_speed_geometry.py); computed and logged with it off too
  fmGeoOn @35 :Bool;                   # the setting
  fmGeoWeight @36 :Float32;            # 0-1, share of the pursuit curvature in this frame's request (0 when off, and
                                       # from 5 m/s)
  fmGeoCurvature @37 :Float32;         # 1/m positive right, pure pursuit on the plan's positions (the camera ahead of
                                       # the rear axle taken into account), fresh or held
  fmGeoHeld @38 :Bool;                 # not computed this frame (under 0.3 m/s, or the plan stops short of the
                                       # look-ahead): the last value is held
  fmGeoAction @39 :Float32;            # 1/m, the model's curvature before the blend (after the plan shift)
  fmLatDelayTurnWeight @40 :Float32;   # 0-1, FM_LatDelayExtra: w_turn, the share of the plan shift in use (already in
                                       # fmLatDelayShift): 1 in a slow turn, 0 on straights and from 14 m/s; filtered
  struct BorrowTrial {
    valid @0 :Bool;          # trial ran this frame
    side @1 :Int8;           # -1 left, 1 right
    weight @2 :Float32;
    width @3 :Float32;       # m, after the trial's own width learning
    reason @4 :UInt8;        # same codes as fmBorrowReason
    curvature @5 :Float32;   # trial Blendful correction (1/m), only with Blendful enabled
    blendful @6 :Bool;
    headingDelta @7 :Int16;  # right minus left, raw counts
    scaleSamples @8 :UInt32;
    geometryAvailable @9 :Bool;  # fresh complete input this frame
  }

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

# FM Pilot (fm-sync/evp-turn-plan): fmTurnPlan (fm_turnd, 5 Hz), FM Turn Plan: what the blinker means and where the turn
# is, from mapd's offline OSM tiles and the navigation route. Logged whenever FM_TurnPlan is on; the *Shadow fields say
# what the turn desire / slowdown would do even when their toggles are off. Takes the CustomReserved11 slot (same id; Event @137).
# Every slot 136-145 is used on some FM branch: @137 only by the parked Nov fm-dev-nav* (fmJetlinkStatus); @138 is
# map-lanes' fmMap, @143 the FM line's fmPlan.
struct FmTurnPlan @0xc2243c65e0340384 {
  mapValid @0 :Bool;            # the truck is matched to a road in the offline map
  loading @1 :Bool;             # map areas are being loaded
  kind @2 :Kind;
  side @3 :Int8;                # blinker side the plan is for: -1 left, 1 right, 0 none
  distance @4 :Float32;         # m to the planned turn (-1: none)
  angle @5 :Float32;            # deg of the road turned onto, + right
  source @6 :Text;              # "nav", "navOsm", "osm" or ""
  lanes @7 :UInt8;              # lanes our way on the road under the truck (0: not tagged)
  oneWay @8 :Bool;
  roadName @9 :Text;
  leftRoads @10 :List(Float32); # m to each road leaving left within 150 m
  rightRoads @11 :List(Float32);
  navValid @12 :Bool;           # a route is active
  navSide @13 :Int8;            # side of the route's next turn (-1, 1, 0 none)
  navDistance @14 :Float32;     # m to it
  matchError @15 :Float32;      # m from the matched road
  heading @16 :Float32;         # deg, the heading the plan used
  desireShadow @17 :Bool;       # the turn desire would be on now (FM_TurnPlanDesire on or not)
  laneChangeBlockShadow @18 :Bool;
  slowTarget @19 :Float32;      # m/s turn speed for the planned turn (0: none)
  slowCapShadow @20 :Float32;   # m/s^2 the slowdown cap would be now (0: none)
  latitude @21 :Float64;
  longitude @22 :Float64;
  navAngle @23 :Float32;        # deg of the OSM road at the route's next turn, + right (0: not matched)
  navSlight @24 :Bool;          # the route calls its next turn slight
  junction @25 :FmJunction;     # FM Junction Geometry (FM_TurnJunction): the next junction + its geometric path
  slowTargetGeometry @26 :Float32;  # m/s, Turn Slow by Corner Shape (FM_TurnPlanSlowGeometry): the speed Junction Turn can
                                    # steer the slow turn's corner at, max(4, sqrt(A x R x scale)); 0: no junction for
                                    # this turn. Logged with the setting off too; slowTarget @19 is the target in use

  enum Kind {
    none @0;
    turn @1;
    laneChange @2;
    unknown @3;
  }
}

# FM Pilot Junction Geometry (fm-ap/w-junction, FM_TurnJunction, logging only): filled by fm_turnd inside fmTurnPlan.
# Mapbox route data (navd -> FM_NavManeuvers) first, OSM (mapd tiles) for the receiving road and for driving without a
# route. Angles in deg + right, curvature 1/m + right, x in the junction frame (metres along the approach, 0 = node).
struct FmJunction @0x8bb10b3d5dd0f3fd {
  valid @0 :Bool;
  source @1 :Text;              # "nav" (Mapbox only), "navOsm", "osm" (no route: blinker side)
  distance @2 :Float32;         # m to the junction node
  latitude @3 :Float64;
  longitude @4 :Float64;
  bearingIn @5 :Float32;        # deg
  bearingOut @6 :Float32;
  turnAngle @7 :Float32;        # deg + right
  maneuverType @8 :Text;        # Mapbox (turn, fork, off ramp...)
  maneuverModifier @9 :Text;
  ramp @10 :Bool;
  fork @11 :Bool;
  legs @12 :UInt8;              # roads meeting at the junction
  signal @13 :Bool;             # Mapbox: traffic signal / stop sign / yield
  stopSign @14 :Bool;
  yieldSign @15 :Bool;
  roadClassIn @16 :Text;        # Mapbox road class (street, primary, motorway_link...)
  roadClassOut @17 :Text;
  lanesApproach @18 :UInt8;     # lanes at the stop bar (Mapbox, else OSM)
  laneTarget @19 :Int8;         # approach lane to be in before the turn, from the left (-1 unknown)
  lanesValid @20 :UInt32;       # bit i: Mapbox lane i (from the left) may be used for the maneuver
  lanesActive @21 :UInt32;      # bit i: Mapbox recommends lane i (accounts for the next maneuver)
  outLanes @22 :UInt8;          # receiving road, lanes our way
  outOneWay @23 :Bool;
  outDivided @24 :Bool;
  outMedian @25 :Float32;       # m
  laneWidth @26 :Float32;       # m (estimate)
  landingLane @27 :Int8;        # from the left of the new direction
  crossWidth @28 :Float32;      # m, receiving road width
  curbRadius @29 :Float32;      # m (estimate)
  pathValid @30 :Bool;
  pathRadius @31 :Float32;      # m
  pathLimit @32 :Text;          # gate / corner / min / max
  turnInX @33 :Float32;         # m, where steering should start (junction frame; negative = before the node)
  arcStartX @34 :Float32;
  turnInDistance @35 :Float32;  # m from the truck to that point
  vTurn @36 :Float32;           # m/s at the path radius
  swAnglePeak @37 :Float32;     # deg steering wheel (+ left)
  laneOffsetIn @38 :Float32;    # m, approach lane centre from the approach road's centre line (+ right)
  laneOffsetOut @39 :Float32;   # m, landing lane centre from the node along the new direction's right normal
  nextDistance @40 :Float32;    # m from this maneuver to the next (-1 none)
  nextAngle @41 :Float32;
  nextType @42 :Text;
  nextModifier @43 :Text;
  outHeadingChange @44 :Float32; # deg over the first 100 m after the maneuver
  outCurvature @45 :Float32;    # 1/m, largest along it
  outVCurve @46 :Float32;       # m/s for it at 2 m/s^2
  osmMatched @47 :Bool;
  tracking @48 :Bool;           # in-turn heading-to-go active
  psiToGo @49 :Float32;         # deg + right, heading still to turn
  yToGo @50 :Float32;           # m across the landing lane's centre line still to cover
  kappaGeo @51 :Float32;        # 1/m + right, (1 - cos psi) / y
  kappaMeasured @52 :Float32;   # 1/m + right, yaw rate / speed
  outLanesMapbox @53 :UInt8;    # Mapbox: through lanes on the receiving road at its next junction (0 unknown)
  prevIntersection @54 :Float32; # m from the junction before this one (Mapbox; -1 none)
  laneWidthMeasured @55 :Float32; # m, current lane from Rivian's camera (0: not measured)
  egoFromLeft @56 :Int8;        # Rivian lines: 0 leftmost lane of our direction, 1 a lane to the left, -1 unknown
  egoFromRight @57 :Int8;       # 0 curb lane, 1 a lane to the right, -1 unknown
  inTargetLane @58 :Int8;       # 1 in the approach lane to be in, 0 not (lane change toward the turn due), -1 unknown
  laneSource @59 :Text;         # approach lanes from "mapbox" or "osm" (turn:lanes), "" none
  laneArrows @60 :Text;         # their arrows, leftmost first ("left|through|through;right")
  osmFull @61 :Bool;            # the FM OSM file (all tags) is loaded, not only mapd's tiles
  stopAllWay @62 :Bool;         # OSM all-way stop
  crosswalkIn @63 :Float32;     # m before the node, approach crosswalk (OSM; -1 none)
  crosswalkOut @64 :Float32;    # m after the node on the receiving road
  turnRestricted @65 :Bool;     # an OSM turn restriction forbids this turn
  outUnmarked @66 :Bool;        # receiving road: lane_markings=no
  outParking @67 :Bool;         # receiving road: street parking
  osmClassIn @68 :Text;         # OSM highway class (residential, primary...)
  osmClassOut @69 :Text;
}

struct CustomReserved12 @0x9ccdc8676701b412 {
}

struct CustomReserved13 @0xcd96dafb67a082d0 {
}

struct CustomReserved14 @0xb057204d7deadf3f {
}

struct CustomReserved15 @0xbd443b539493bc68 {
}

# FM Pilot (fm-evp-dev, ported to fm-ap-dev-src from c6f282951 unchanged): fmCarState (card, 100 Hz), Rivian data the
# red panda brings in. Same struct id and fields 0-27 as FM Pilot's fm-dev-sync-a line so the FM log tools read both;
# fields 0-3 and 25-27 are not filled here.
struct FmCarState @0xfc6241ed8877b611 {
  epasToiActive @0 :Bool;
  steerCap @1 :Int16;
  maxTorque @2 :Int16;
  angleActive @3 :Bool;
  # Rivian's windshield camera (front-object 0x2a3/0x2a4 via the red panda, rivian_front_object.dbc, frames passing
  # the E2E CRC). All zero/false when not fresh (no red panda). Types: 0 dashed, 1 solid, 4 double; colors: 1 white,
  # 2 yellow, 0 none (on the outer boundary, 0 = a road edge).
  rivianLanesFresh @4 :Bool;
  rivianLeftSeen @5 :Bool;
  rivianLeftType @6 :UInt8;
  rivianLeftColor @7 :UInt8;
  rivianRightSeen @8 :Bool;
  rivianRightType @9 :UInt8;
  rivianRightColor @10 :UInt8;
  rivianOuterFresh @11 :Bool;
  rivianOuterLeftSeen @12 :Bool;
  rivianOuterLeftColor @13 :UInt8;
  rivianOuterLeftOffset @14 :Float32;  # m, positive right
  rivianOuterLeftRange @15 :Float32;   # m ahead it is seen (inferred)
  rivianOuterRightSeen @16 :Bool;
  rivianOuterRightColor @17 :UInt8;
  rivianOuterRightOffset @18 :Float32;
  rivianOuterRightRange @19 :Float32;
  # the park-assist ultrasonics (bus 5 via the red panda), the closer of side and corner per bumper corner, m; 5.1 = nothing
  parkFresh @20 :Bool;
  parkFrontLeft @21 :Float32;
  parkFrontRight @22 :Float32;
  parkRearLeft @23 :Float32;
  parkRearRight @24 :Float32;
  rivianMergeCaution @25 :Bool;
  rivianMergeDist @26 :Float32;
  rivianMergeSide @27 :Int8;
  # fm-evp-dev additions (Dec 2026)
  rivianLeftOffset @28 :Float32;      # m, positive right (Rivian's frame sits ~0.25 m left of openpilot's)
  rivianRightOffset @29 :Float32;
  rivianLeftCurvature @30 :Float32;   # 1/m, positive right (~10% scale; to about an 80 m radius, ~0 below 50 m)
  rivianRightCurvature @31 :Float32;
  rivianLeftRange @32 :Float32;       # m ahead the line is seen (inferred)
  rivianRightRange @33 :Float32;
  # the side ultrasonics alone, the closest reading in the last 60 ms (so a 20 Hz reader misses no 50 Hz echo), m;
  # 5.1 = nothing. For the Low-Speed Blind Spot (sunnypilot/selfdrive/controls/lib/fm_park_blindspot.py).
  parkFrontLeftSide @34 :Float32;
  parkRearLeftSide @35 :Float32;
  parkFrontRightSide @36 :Float32;
  parkRearRightSide @37 :Float32;
  # all 12 ultrasonics, m, 5.1 = nothing, in Frankie's order: FDS FDC FDM FPM FPC FPS RDS RDC RDM RPM RPC RPS
  # (Front/Rear, Driver/Passenger, Side/Corner/Middle). Empty without the red panda. For the Park Sensors icon.
  parkSensors @38 :List(Float32);
  # Rivian's windshield camera object list (front-object 0x225-0x22b via the red panda, the last whole 33 Hz cycle,
  # opendbc/car/rivian/fm_front_objects.py), non-empty records only; empty and not fresh without the red panda. Objects
  # move between slots from cycle to cycle: match them by position, not slot. For Queue Guard (FM_TurnQueueGuardRivian).
  rivianObjectsFresh @39 :Bool;
  rivianObjects @40 :List(RivianObject);
  # more of Rivian's near lines (0x2a3, as rivianLeftOffset above), for Borrow a Missing Lane Line (fm_lane_borrow.py).
  # Heading: the line's angle to the truck, rad, positive right (0.001 rad steps, +-0.064; both lines read ~0.02 rad left
  # of the comma's on average, so compare left with right). Detected, raw FO_Lane*Detected: 0 none, 3 seen now, 2
  # coasting (a predicted line: its range is frozen in 97 % of frames); rivianLeftSeen/rivianRightSeen are >= 1.
  rivianLeftHeading @41 :Float32;
  rivianRightHeading @42 :Float32;
  rivianLeftDetected @43 :UInt8;
  rivianRightDetected @44 :UInt8;
  # FM Pilot Soft Final Stop feedback (Dec 2026): what the truck's own brakes do at the end of a stop, primary bus (comma
  # bus 0), checksums checked (no counters in this DBC). All zero/false when not fresh. Seen in the Dec 7-9 logs: during a stop the VDM
  # asks the ESP for friction torque (type 1, -200..-450 Nm while regen still slows the truck, applied torque 0); under
  # ~0.25 m/s, or once stopped, friction takes over (applied torque follows the request with ~0.1-0.2 s lag); ~0.5-0.6 s
  # after the wheels stop the VDM switches to the standstill hold (type 2), the request frozen at the hold torque.
  brakeFeedbackFresh @45 :Bool;       # 0x152 and 0x208 both seen within 100 ms
  vdmLfcRequestType @46 :UInt8;       # 0x152 VDM_LfcRequestType: 0 none, 1 brake torque, 2 standstill hold, 3 release (not seen)
  vdmLfcActive @47 :Bool;             # 0x152 VDM_LfcActiveRequest
  vdmBrakeTorqueRequest @48 :Float32; # 0x152 VDM_Lfc_BrakeTorqueRequest, Nm, negative = braking
  vdmBrakeLightRequest @49 :Bool;     # 0x152 VDM_BrakeLightRequest
  vdmEpbRequest @50 :UInt8;           # 0x152 VDM_EpbRequest: 0 none, 1 release, 2 apply (park brake; 2 in a few brake-pedal stops)
  espBrakeTorque @51 :Float32;        # 0x208 ESP_BrkTrq, the friction torque applied, Nm, negative = braking
  espLfcActive @52 :Bool;             # 0x208 ESP_Lfc_Active: the ESP is following the VDM's request
  espHhcActive @53 :Bool;             # 0x208 ESP_Hhc_Active (hill hold; never set in the Dec 7-9 logs)
  espBrakeLightActive @54 :Bool;      # 0x208 ESP_BrakeLightActive
  # FM Pilot Park Sensors Test Mode (Dec 2026): all 12 ultrasonics as Rivian sends them, m, in parkSensors' order; a raw
  # 0 (blocked or faulted) stays 0 here (parkSensors reads it as 5.1, nothing). Empty without the red panda.
  parkSensorsRaw @55 :List(Float32);

  # Full unsigned fields from the same validated 0x2a3 as the original signals above.
  # These estimates are used by the overlay and log-only comparisons.
  rivianGeometryValid @56 :Bool;
  rivianLeftGeometry @57 :LaneGeometry;
  rivianRightGeometry @58 :LaneGeometry;
  struct LaneGeometry {
    offset @0 :UInt16;       # 11 bits
    heading @1 :UInt16;      # 10 bits
    quadratic @2 :UInt16;
    cubic @3 :UInt16;
  }

  struct RivianObject {
    slot @0 :UInt8;            # 0-13, the record's place in this cycle's list
    distance @1 :Float32;      # m ahead
    lateral @2 :Float32;       # m, positive right (a 9-bit field: wraps past +-12.8 m)
    speed @3 :Float32;         # m/s over ground, negative = oncoming
    lateralSpeed @4 :Float32;  # m/s, positive right
  }
}

struct CustomReserved17 @0xa30662f84033036c {
}

struct CustomReserved18 @0xc86a3d38d13eb3ef {
}

struct CustomReserved19 @0xa4f1eb3323f5f582 {
}
