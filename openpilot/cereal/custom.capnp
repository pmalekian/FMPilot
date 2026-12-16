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
