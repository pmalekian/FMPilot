#pragma once

#include <string>
#include <unordered_map>

#include "openpilot/cereal/gen/cpp/log.capnp.h"

inline static std::unordered_map<std::string, ParamKeyAttributes> keys = {
    {"AccessToken", {CLEAR_ON_MANAGER_START | DONT_LOG, STRING}},
    {"AdbEnabled", {PERSISTENT | BACKUP, BOOL}},
    {"AlwaysOnDM", {PERSISTENT | BACKUP, BOOL}},
    {"AlwaysOnDMLock", {PERSISTENT, BOOL}},
    {"ApiCache_FirehoseStats", {PERSISTENT, JSON}},
    {"AssistNowToken", {PERSISTENT, STRING}},
    {"AthenadPid", {PERSISTENT, INT}},
    {"AthenadUploadQueue", {PERSISTENT, JSON}},
    {"AthenadRecentlyViewedRoutes", {PERSISTENT, STRING}},
    {"BootCount", {PERSISTENT, INT}},
    {"CalibrationParams", {PERSISTENT, BYTES}},
    {"CameraDebugExpGain", {CLEAR_ON_MANAGER_START, STRING}},
    {"CameraDebugExpTime", {CLEAR_ON_MANAGER_START, STRING}},
    {"CarBatteryCapacity", {PERSISTENT, INT}},
    {"CarParams", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BYTES}},
    {"CarParamsCache", {CLEAR_ON_MANAGER_START, BYTES}},
    {"CarParamsPersistent", {PERSISTENT, BYTES}},
    {"CarParamsPrevRoute", {PERSISTENT, BYTES}},
    {"CompletedTrainingVersion", {PERSISTENT, STRING, "0"}},
    {"ControlsReady", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"CurrentBootlog", {PERSISTENT, STRING}},
    {"CurrentRoute", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, STRING}},
    {"DisableDriverCameraIR", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BOOL}},
    {"DisableLogging", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BOOL}},
    {"DisablePowerDown", {PERSISTENT | BACKUP, BOOL}},
    {"DisableUpdates", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"DisengageOnAccelerator", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"DongleId", {PERSISTENT, STRING}},
    {"DoReboot", {CLEAR_ON_MANAGER_START, BOOL}},
    {"DoShutdown", {CLEAR_ON_MANAGER_START, BOOL}},
    {"DoUninstall", {CLEAR_ON_MANAGER_START, BOOL}},
    {"DriverTooDistracted", {CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON, BOOL}},
    {"DriverLockoutCount", {CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON, INT, "0"}},
    {"AlphaLongitudinalEnabled", {PERSISTENT | DEVELOPMENT_ONLY | BACKUP, BOOL}},
    {"FirmwareQueryDone", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"ForcePowerDown", {PERSISTENT, BOOL}},
    {"GitBranch", {PERSISTENT, STRING}},
    {"GitCommit", {PERSISTENT, STRING}},
    {"GitCommitDate", {PERSISTENT, STRING}},
    {"GitDiff", {PERSISTENT, STRING}},
    {"GithubSshKeys", {PERSISTENT | BACKUP, STRING}},
    {"GithubUsername", {PERSISTENT | BACKUP, STRING}},
    {"GitRemote", {PERSISTENT, STRING}},
    {"GsmApn", {PERSISTENT | BACKUP, STRING}},
    {"GsmMetered", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"GsmRoaming", {PERSISTENT | BACKUP, BOOL}},
    {"HardwareSerial", {PERSISTENT, STRING}},
    {"HasAcceptedTerms", {PERSISTENT, STRING, "0"}},
    {"InstallDate", {PERSISTENT, TIME}},
    {"IsDriverViewEnabled", {CLEAR_ON_MANAGER_START, BOOL}},
    {"IsEngaged", {PERSISTENT, BOOL}},
    {"IsLdwEnabled", {PERSISTENT | BACKUP, BOOL}},
    {"IsLiveStreaming", {CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON, BOOL}},
    {"IsMetric", {PERSISTENT | BACKUP, BOOL}},
    {"IsOffroad", {CLEAR_ON_MANAGER_START, BOOL}},
    {"IsRhdDetected", {PERSISTENT, BOOL}},
    {"IsReleaseBranch", {CLEAR_ON_MANAGER_START, BOOL}},
    {"IsTestedBranch", {CLEAR_ON_MANAGER_START, BOOL}},
    {"JoystickDebugMode", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"LanguageSetting", {PERSISTENT | BACKUP, STRING, "en"}},
    {"LastAthenaPingTime", {CLEAR_ON_MANAGER_START, INT}},
    {"LastGPSPosition", {PERSISTENT, BYTES}},
    {"LastManagerExitReason", {CLEAR_ON_MANAGER_START, STRING}},
    {"LastOffroadStatusPacket", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, JSON}},
    {"LastAgnosPowerMonitorShutdown", {CLEAR_ON_MANAGER_START, STRING}},
    {"LastPowerDropDetected", {CLEAR_ON_MANAGER_START, STRING}},
    {"LastUpdateException", {CLEAR_ON_MANAGER_START, STRING}},
    {"LastUpdateRouteCount", {PERSISTENT, INT, "0"}},
    {"LastUpdateTime", {PERSISTENT, TIME}},
    {"LastUpdateUptimeOnroad", {PERSISTENT, FLOAT, "0.0"}},
    {"LiveDelay", {PERSISTENT | BACKUP, BYTES}},
    {"LiveParameters", {PERSISTENT, JSON}},
    {"LiveParametersV2", {PERSISTENT, BYTES}},
    {"LivestreamEncoderBitrate", {CLEAR_ON_MANAGER_START | DONT_LOG, INT}},
    {"LivestreamRequestKeyframe", {CLEAR_ON_MANAGER_START | DONT_LOG, BOOL}},
    {"LiveTorqueParameters", {PERSISTENT | DONT_LOG, BYTES}},
    {"LocationFilterInitialState", {PERSISTENT, BYTES}},
    {"LateralManeuverMode", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"LongitudinalManeuverMode", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"LongitudinalPersonality", {PERSISTENT | BACKUP, INT, std::to_string(static_cast<int>(cereal::LongitudinalPersonality::STANDARD))}},
    {"ModelFidx", {PERSISTENT, INT, "3"}},
    {"NetworkMetered", {PERSISTENT | BACKUP, BOOL}},
    {"ObdMultiplexingChanged", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"ObdMultiplexingEnabled", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"Offroad_CarUnrecognized", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"Offroad_ChestnutBranch", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_ChestnutNotDetected", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"Offroad_ChestnutOverheated", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_ChestnutPcieUnavailable", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_ChestnutUncompiled", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"Offroad_ChestnutUpdateFailed", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"Offroad_ChestnutUsbSlow", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"Offroad_ConnectivityNeeded", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_ConnectivityNeededPrompt", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_ExcessiveActuation", {PERSISTENT, JSON}},
    {"Offroad_Recalibration", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"Offroad_TemperatureTooHigh", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_UnregisteredHardware", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_UpdateFailed", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_DriverMonitoringUncertain", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"OnroadCycleRequested", {CLEAR_ON_MANAGER_START, BOOL}},
    {"OpenpilotEnabledToggle", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"PandaHeartbeatLost", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"PrimeType", {PERSISTENT, INT}},
    {"RecordAudio", {PERSISTENT | BACKUP, BOOL}},
    {"RecordFront", {PERSISTENT | BACKUP, BOOL}},
    {"RecordFrontLock", {PERSISTENT, BOOL}},  // for the internal fleet
    {"SecOCKey", {PERSISTENT | DONT_LOG | BACKUP, STRING}},
    {"Notifications", {PERSISTENT, JSON}},
    {"ShowDebugInfo", {PERSISTENT, BOOL}},
    {"RouteCount", {PERSISTENT, INT, "0"}},
    {"SnoozeUpdate", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"SshEnabled", {PERSISTENT | BACKUP, BOOL}},
    {"TermsVersion", {PERSISTENT, STRING}},
    {"TorqueBar", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"TrainingVersion", {PERSISTENT, STRING}},
    {"UbloxAvailable", {PERSISTENT, BOOL}},
    {"UpdateAvailable", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BOOL}},
    {"UpdateFailedCount", {CLEAR_ON_MANAGER_START, INT}},
    {"UpdaterAvailableBranches", {PERSISTENT, STRING}},
    {"UpdaterCurrentDescription", {CLEAR_ON_MANAGER_START, STRING}},
    {"UpdaterCurrentReleaseNotes", {CLEAR_ON_MANAGER_START, BYTES}},
    {"UpdaterFetchAvailable", {CLEAR_ON_MANAGER_START, BOOL}},
    {"UpdaterNewDescription", {CLEAR_ON_MANAGER_START, STRING}},
    {"UpdaterNewReleaseNotes", {CLEAR_ON_MANAGER_START, BYTES}},
    {"UpdaterState", {CLEAR_ON_MANAGER_START, STRING}},
    {"UpdaterTargetBranch", {CLEAR_ON_MANAGER_START, STRING}},
    {"UpdaterLastFetchTime", {PERSISTENT, TIME}},
    {"UptimeOffroad", {PERSISTENT, FLOAT, "0.0"}},
    {"UptimeOnroad", {PERSISTENT, FLOAT, "0.0"}},
    {"ChestnutActive", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION | CLEAR_ON_IGNITION_ON, BOOL}},
    {"ChestnutLoading", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION | CLEAR_ON_IGNITION_ON, BOOL}},
    {"ChestnutRetry", {CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON, BOOL}},
    {"InitialCruiseSpeedKph", {PERSISTENT, INT, "40"}},
    {"NavDestination", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, JSON}},
    {"NavigationEnabled", {PERSISTENT, BOOL, "0"}},
    {"Offroad_ChestnutModelError", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_Pairing", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_UploadsIgnored", {CLEAR_ON_MANAGER_START, JSON}},
    {"PairingEmail", {PERSISTENT, STRING}},
    {"PairingProvider", {PERSISTENT, STRING}},

    // Jetlink: run the large driving model on a computer connected over USB
    {"JetlinkLink", {PERSISTENT | BACKUP, INT, "0"}},
    {"JetlinkProgress", {CLEAR_ON_MANAGER_START, JSON}},
    {"JetlinkSpec", {PERSISTENT, JSON}},
    {"JetlinkChargePhone", {PERSISTENT, BOOL, "0"}},
    {"Offroad_JetlinkUnavailable", {CLEAR_ON_MANAGER_START, JSON}},

    {"Version", {PERSISTENT, STRING}},

    // --- sunnypilot params --- //
    {"ApiCache_DriveStats", {PERSISTENT, JSON}},
    {"AutoLaneChangeBsmDelay", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"AutoLaneChangeTimer", {PERSISTENT | BACKUP, INT, "0"}},
    {"BlinkerLateralReengageDelay", {PERSISTENT | BACKUP, INT, "0"}},  // seconds
    {"BlinkerMinLateralControlSpeed", {PERSISTENT | BACKUP, INT, "20"}},  // MPH or km/h
    {"BlinkerPauseLateralControl", {PERSISTENT | BACKUP, INT, "0"}},
    {"BluetoothAllowed", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"BluetoothEnabled", {PERSISTENT, BOOL, "0"}},
    {"Brightness", {PERSISTENT | BACKUP, INT, "0"}},
    {"CarList", {PERSISTENT, JSON}},
    {"CarParamsSP", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BYTES}},
    {"CarParamsSPCache", {CLEAR_ON_MANAGER_START, BYTES}},
    {"CarParamsSPPersistent", {PERSISTENT, BYTES}},
    {"CarPlatformBundle", {PERSISTENT | BACKUP, JSON}},
    {"ChevronInfo", {PERSISTENT | BACKUP, INT, "4"}},
    {"CompletedSunnylinkConsentVersion", {PERSISTENT, STRING, "0"}},
    {"CustomAccIncrementsEnabled", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"CustomAccLongPressIncrement", {PERSISTENT | BACKUP, INT, "5"}},
    {"CustomAccShortPressIncrement", {PERSISTENT | BACKUP, INT, "1"}},
    {"DeviceBootMode", {PERSISTENT | BACKUP, INT, "0"}},
    {"DevUIInfo", {PERSISTENT | BACKUP, INT, "0"}},
    {"EnableCopyparty", {PERSISTENT | BACKUP, BOOL}},
    {"OpviewEnabled", {PERSISTENT | BACKUP, BOOL}},
    {"EnableGithubRunner", {PERSISTENT | BACKUP, BOOL}},
    {"GreenLightAlert", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"HasAcceptedTermsSP", {PERSISTENT, STRING, "0"}},
    {"HideVEgoUI", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"AlwaysShowSetSpeed", {PERSISTENT | BACKUP, BOOL, "0"}},  // EVPilot: comma four keeps a compact set speed on screen
    {"IntelligentCruiseButtonManagement", {PERSISTENT | BACKUP , BOOL}},
    {"InteractivityTimeout", {PERSISTENT | BACKUP, INT, "0"}},
    {"IsDevelopmentBranch", {CLEAR_ON_MANAGER_START, BOOL}},
    {"IsReleaseSpBranch", {CLEAR_ON_MANAGER_START, BOOL}},
    {"LaneCenteringDeadband", {PERSISTENT | BACKUP, FLOAT, "0.02"}},  // m, how far off center is close enough, 0.02 settled by road testing
    {"LaneCenteringDisplay", {PERSISTENT | BACKUP, BOOL, "0"}},  // draw the correction indicator on the onroad screen
    {"LaneCenteringE2EAuthority", {PERSISTENT | BACKUP, FLOAT, "1.0"}},  // 0 = always center, 1 = defer to a confident model
    {"LaneCenteringEnabled", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"LaneCenteringGain", {PERSISTENT | BACKUP, FLOAT, "0.60"}},  // fraction of the geometric demand applied, 0.60 settled by road testing
    {"LaneCenteringOffset", {PERSISTENT | BACKUP, FLOAT, "0.0"}},  // meters, positive is to the right
    {"LaneCenteringSingleLine", {PERSISTENT | BACKUP, BOOL, "0"}},  // keep clear of the one trusted line when the other is not trusted
    {"LaneCenteringSingleLineEdgeDist", {PERSISTENT | BACKUP, FLOAT, "1.5"}},  // m in model units, from a line at the road edge, 1.5 = normal position
    {"LaneCenteringSingleLineLaneDist", {PERSISTENT | BACKUP, FLOAT, "1.5"}},  // m in model units, from a center or lane line, 1.5 = normal position
    {"LaneGuardEnabled", {PERSISTENT | BACKUP, BOOL, "0"}},  // EVPilot's Lane Guard (FM Pilot port)
    {"LastGPSPositionFused", {PERSISTENT, STRING}},
    {"LeadDepartAlert", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"MaxTimeOffroad", {PERSISTENT | BACKUP, INT, "1800"}},
    {"ModelRunnerTypeCache", {CLEAR_ON_ONROAD_TRANSITION, INT}},
    {"OffroadMode", {CLEAR_ON_MANAGER_START, BOOL}},
    {"Offroad_TiciSupport", {CLEAR_ON_MANAGER_START, JSON}},
    {"OnroadScreenOffBrightness", {PERSISTENT | BACKUP, INT, "0"}},
    {"OnroadScreenOffBrightnessMigrated", {PERSISTENT | BACKUP, STRING, "0.0"}},
    {"OnroadScreenOffTimer", {PERSISTENT | BACKUP, INT, "15"}},
    {"OnroadScreenOffTimerMigrated", {PERSISTENT | BACKUP, STRING, "0.0"}},
    {"OnroadUploads", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"QuickBootToggle", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"QuietMode", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"RainbowMode", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"RoadEdgeLaneChangeEnabled", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"RocketFuel", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"ScreenSaverCustomText", {PERSISTENT | BACKUP, STRING, ""}},
    {"ScreenSaverEnabled", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"ScreenSaverLogo", {PERSISTENT | BACKUP, STRING, ""}},
    {"ScreenSaverText", {PERSISTENT | BACKUP, INT, "0"}},
    {"ScreenSaverTimeout", {PERSISTENT | BACKUP, INT, "300"}},
    {"ShowAdvancedControls", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"ShowTurnSignals", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"StandstillTimer", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"TrueVEgoUI", {PERSISTENT | BACKUP, BOOL, "0"}},
    // GPS/WHEEL speed-source badge. The four tuning values are stored in tenths so they can live in
    // INT params: 15 = 1.5 m/s, 10 = 1.0 kph, 15 = 1.5 s, 50 = 5.0 s.
    {"GpsBadgeEnabled", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"GpsBadgeSpeedAccMax", {PERSISTENT | BACKUP, INT, "15"}},
    {"GpsBadgeMatchTol", {PERSISTENT | BACKUP, INT, "10"}},
    {"GpsBadgeDebounce", {PERSISTENT | BACKUP, INT, "15"}},
    {"GpsBadgeGpsHold", {PERSISTENT | BACKUP, INT, "50"}},

    // MADS params
    {"Mads", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"MadsMainCruiseAllowed", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"MadsSteeringMode", {PERSISTENT | BACKUP, INT, "0"}},
    {"MadsUnifiedEngagementMode", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"MadsMinEngageSpeed", {PERSISTENT | BACKUP, INT, "5"}},  // always stored in mph; 0 = disabled

    // Model Manager params
    {"ModelManager_ActiveBundle", {PERSISTENT, JSON}},
    {"ModelManager_ActiveBundleUSBGPU", {PERSISTENT, JSON}}, //TODO-SP: kept for migration, remove on next sync?
    {"ModelManager_ActiveBundleChestnut", {PERSISTENT, JSON}},
    {"ModelManager_ActiveJson", {CLEAR_ON_MANAGER_START, JSON}},
    {"ModelManager_ClearCache", {CLEAR_ON_MANAGER_START, BOOL}},
    {"ModelManager_DownloadRef", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, STRING}},
    {"ModelManager_Favs", {PERSISTENT | BACKUP, STRING}},
    {"ModelManager_LastSyncTime", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, INT, "0"}},
    {"ModelManager_LastSyncTime_Chestnut", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, INT, "0"}},
    {"ModelManager_ModelsCache", {PERSISTENT | BACKUP, JSON}},
    {"ModelManager_ModelsCache_Chestnut", {PERSISTENT | BACKUP, JSON}},

    // Neural Network Lateral Control
    {"NeuralNetworkLateralControl", {PERSISTENT | BACKUP, BOOL, "0"}},

    // sunnylink params
    {"EnableSunnylinkUploader", {PERSISTENT | BACKUP, BOOL}},
    {"LastSunnylinkPingTime", {CLEAR_ON_MANAGER_START, INT}},
    {"ParamsVersion", {PERSISTENT, INT}},
    {"SunnylinkCache_Roles", {PERSISTENT, STRING}},
    {"SunnylinkCache_Users", {PERSISTENT, STRING}},
    {"SunnylinkDongleId", {PERSISTENT, STRING}},
    {"SunnylinkdPid", {PERSISTENT, INT}},
    {"SunnylinkEnabled", {PERSISTENT, BOOL, "1"}},
    {"SunnylinkLocalConnectPhoneRequest", {CLEAR_ON_MANAGER_START | DONT_LOG, JSON}},
    {"SunnylinkLocalConnectPhoneWindow", {CLEAR_ON_MANAGER_START | DONT_LOG, JSON}},
    {"SunnylinkLocalBleGrants", {PERSISTENT | DONT_LOG, JSON}},
    {"SunnylinkLocalBleKey", {PERSISTENT | DONT_LOG, BYTES}},
    {"SunnylinkLocalBluetoothStatus", {CLEAR_ON_MANAGER_START | DONT_LOG, JSON}},
    {"SunnylinkTempFault", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL, "0"}},

    // Backup Manager params
    {"BackupManager_CreateBackup", {PERSISTENT, BOOL}},
    {"BackupManager_RestoreVersion", {PERSISTENT, STRING}},

    // sunnypilot car specific params
    {"HyundaiLongitudinalTuning", {PERSISTENT | BACKUP, INT, "0"}},
    {"RivianAggressiveTune", {PERSISTENT | BACKUP, INT, "0"}},  // 0=auto (Gen1 R1T->aggressive, else tame), 1=force tame
    {"SubaruStopAndGo", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"SubaruStopAndGoManualParkingBrake", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"TeslaCoopSteering", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"TeslaMadsScreenButton", {PERSISTENT | BACKUP, INT, "0"}},
    {"ToyotaEnforceStockLongitudinal", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"ToyotaStopAndGoHack", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"ToyotaTSS2Smooth", {PERSISTENT | BACKUP, BOOL, "0"}},

    {"BlindSpot", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"FM_ParkSensorsUI", {PERSISTENT | BACKUP, INT, "0"}},  // FM Pilot Park Sensors: 0 Off, 1 On (icon), 2 Test Mode (raw numbers)
    {"FM_UiFps", {PERSISTENT | BACKUP, INT, "0"}},  // FM Pilot Screen Frame Rate: 0 device default (comma 4: 60), 20, 30, 60; read at UI start
    {"FM_LaneLinesUI", {PERSISTENT | BACKUP, INT, "0"}},  // FM Pilot lane lines on screen: 0 Stock, 1 Rivian when used, 2 both always

    // sunnypilot model params
    {"CameraOffset", {PERSISTENT | BACKUP, FLOAT, "0.0"}},
    {"LagdToggle", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"LagdToggleDelay", {PERSISTENT | BACKUP, FLOAT, "0.2"}},
    {"LagdValueCache", {PERSISTENT, FLOAT, "0.2"}},
    {"LaneTurnDesire", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"LaneTurnValue", {PERSISTENT | BACKUP, FLOAT, "19.0"}},
    // FM Pilot turn features (FM c6f282951)
    {"FM_TurnDesireRepeat", {PERSISTENT | BACKUP, INT, "0"}},  // Turn request repeat: 0 Off, 1 sunnypilot #2097, 2 EVPilot, 3 FM Pilot
    {"FM_TurnFollowPlan", {PERSISTENT | BACKUP, INT, "0"}},  // Turn Follow: 0 Off, 1 FM Pilot, 2 EVPilot, 3 Tracker
    {"FM_TurnQueueGuard", {PERSISTENT | BACKUP, BOOL, "0"}},  // FM Pilot Queue Guard
    {"FM_TurnQueueGuardPullAway", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"FM_TurnQueueGuardCreep", {PERSISTENT | BACKUP, BOOL, "1"}},  // on by default, as FM (acts only with Queue Guard on)
    {"FM_TurnQueueGuardApproach", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"FM_TurnQueueGuardRivian", {PERSISTENT | BACKUP, BOOL, "0"}},  // Catch a Crawling Queue (Rivian's camera)
    {"FM_TurnQueueStraight", {PERSISTENT | BACKUP, BOOL, "0"}},  // Keep Steering Straight During a Hold
    {"FM_TurnNoSwingOut", {PERSISTENT | BACKUP, BOOL, "0"}},  // No Swing-Out at the Start of a Turn
    {"FM_TurnDesireClear", {PERSISTENT | BACKUP, BOOL, "0"}},  // Forget a Cancelled Turn: erase the turn from the model's desire history
    {"FM_TurnPlan", {PERSISTENT | BACKUP, BOOL, "0"}},  // FM Pilot Turn Plan: fm_turnd logs fmTurnPlan (mapd OSM + nav)
    {"FM_TurnPlanDesire", {PERSISTENT | BACKUP, BOOL, "0"}},  // Turn Plan: turn desire above 20 mph, timed to the turn
    {"FM_TurnPlanSlow", {PERSISTENT | BACKUP, BOOL, "0"}},  // Turn Slow: slow to turn speed before the route's next turn
    {"FM_TurnPlanSlowBlinker", {PERSISTENT | BACKUP, BOOL, "1"}},  // Turn Slow: on = needs the blinker too (gas pauses); off = route only (gas cancels)
    {"FM_TurnPlanSlowGeometry", {PERSISTENT | BACKUP, BOOL, "0"}},  // Turn Slow by Corner Shape: slow to the speed Junction Turn can steer the corner at
    {"FM_JunctionTurn", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"FM_JunctionTurnExit", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"FM_JunctionTurnBlinkerStart", {PERSISTENT | BACKUP, BOOL, "0"}},  // FM Pilot Junction Turn: start the turn at the corner with the blinker
    {"FM_JunctionTurnStrength", {PERSISTENT | BACKUP, INT, "100"}},  // FM Pilot Junction Turn: % of the gap to the corner's curve it closes  // FM Pilot Junction Turn: hold back the steer-back after a turn
    {"FM_MaxLateralAccel", {PERSISTENT | BACKUP, INT, "30"}},  // FM Pilot Max Sideways Acceleration: clip_curvature cap, x 0.1 m/s^2 (30-36; 30 = openpilot's 3.0)
    {"FM_JunctionTurnRadiusScaleLeft", {PERSISTENT | BACKUP, INT, "0"}},  // FM Pilot Junction Turn: lefts' radius %, 0 = same as Corner Radius, else 100-200
    {"FM_JunctionTurnHandBack", {PERSISTENT | BACKUP, INT, "0"}},  // FM Pilot Junction Turn: deg turned where it hands back to the model (0 off, 20-90)
    {"FM_JunctionTurnHandBackWidth", {PERSISTENT | BACKUP, INT, "25"}},  // FM Pilot Junction Turn: deg over which the hand-back fades (10-60)
    {"FM_JunctionTurnAlat", {PERSISTENT | BACKUP, INT, "25"}},  // FM Pilot Junction Turn: lateral accel cap, x 0.1 m/s^2 (20-36; 25 = 2.5 = unchanged)
    {"FM_JunctionTurnRadiusScale", {PERSISTENT | BACKUP, INT, "100"}},  // FM Pilot Junction Turn: the map's corner radius x this % (100-160; 100 = unchanged)
    {"FM_JunctionTurnEnd", {PERSISTENT | BACKUP, INT, "90"}},  // FM Pilot Junction Turn: added steering ends at this % of the corner's angle (70-100; 90 = unchanged)
    {"FM_KeepRight", {PERSISTENT | BACKUP, BOOL, "0"}},  // FM Pilot Keep Right on unmarked two-way streets
    {"FM_ParkedCarRoom", {PERSISTENT | BACKUP, BOOL, "0"}},  // FM Pilot Parked Car Room (needs Keep Right)  // FM Pilot Junction Turn: junction turns at least as tight as their geometry
    {"FM_TurnJunction", {PERSISTENT | BACKUP, BOOL, "0"}},  // FM Junction Geometry: fm_turnd logs fmTurnPlan.junction (needs FM_TurnPlan)
    {"FM_NavManeuvers", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, JSON}},  // navd: the route's Mapbox maneuvers for FM Junction Geometry
    {"Blendful", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"FM_BlendfulMinSpeed", {PERSISTENT | BACKUP, FLOAT, "5.0"}},  // m/s, Blendful lets go below this: 5.0 AdventurePilot, 0.3 FM Pilot
    {"FM_BlendfulBorrowLine", {PERSISTENT | BACKUP, BOOL, "0"}},  // FM Pilot Borrow a Missing Lane Line (Rivian camera), Blendful or Lane Centering
    {"FM_LaneGuardUltrasonics", {PERSISTENT | BACKUP, BOOL, "0"}},  // FM Pilot Lane Guard: the side ultrasonics guarded like an edge
    {"FM_YellowLineLaneChangeBlock", {PERSISTENT | BACKUP, BOOL, "0"}},  // FM Pilot: Rivian camera's yellow line blocks a left lane change
    {"FM_ParkBlindspot", {PERSISTENT | BACKUP, BOOL, "0"}},  // FM Pilot Low-Speed Blind Spot (side ultrasonics hold a turn's start)
    {"PlanplusControl", {PERSISTENT | BACKUP, FLOAT, "1.0"}},

    // mapd
    {"MapAdvisorySpeedLimit", {CLEAR_ON_ONROAD_TRANSITION, FLOAT}},
    {"Mapd_ClearCache", {CLEAR_ON_MANAGER_START, BOOL}},
    {"MapdLastPosition", {PERSISTENT, STRING}},  // last position with any GPS fix (fused or plain), JSON lat/lon; centers "Around Me" downloads
    {"MapdVersion", {PERSISTENT, STRING}},
    {"MapSpeedLimit", {CLEAR_ON_ONROAD_TRANSITION, FLOAT, "0.0"}},
    {"NextMapSpeedLimit", {CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"Offroad_OSMUpdateRequired", {CLEAR_ON_MANAGER_START, JSON}},
    {"OsmAreaDownloading", {CLEAR_ON_MANAGER_START, BOOL}},  // an "Around My Location" map download is running
    {"OsmAreaMode", {PERSISTENT | BACKUP, INT, "0"}},  // 0 = download by country/state, 1 = around my location
    {"OsmDbUpdatesCheck", {CLEAR_ON_MANAGER_START, BOOL}},  // mapd database update happens with device ON, reset on boot
    {"OSMDownloadBounds", {PERSISTENT, STRING}},
    {"OsmDownloadedDate", {PERSISTENT, STRING, "0.0"}},
    {"OSMDownloadLocations", {PERSISTENT, JSON}},
    {"OSMDownloadProgress", {CLEAR_ON_MANAGER_START, JSON}},
    {"OsmLocal", {PERSISTENT, BOOL}},
    {"OsmLocationName", {PERSISTENT, STRING}},
    {"OsmLocationTitle", {PERSISTENT, STRING}},
    {"OsmLocationUrl", {PERSISTENT, STRING}},
    {"OsmRadiusKm", {PERSISTENT | BACKUP, INT, "250"}},  // radius for "Around My Location", always stored in km
    {"OsmStateName", {PERSISTENT, STRING, "All"}},
    {"OsmStateTitle", {PERSISTENT, STRING}},
    {"OsmWayTest", {PERSISTENT, STRING}},
    {"RoadName", {CLEAR_ON_ONROAD_TRANSITION, STRING}},
    {"RoadNameToggle", {PERSISTENT | BACKUP, BOOL, "0"}},

    // Speed Limit
    {"SpeedLimitMode", {PERSISTENT | BACKUP, INT, "1"}},
    {"SpeedLimitOffsetType", {PERSISTENT | BACKUP, INT, "0"}},
    {"SpeedLimitPolicy", {PERSISTENT | BACKUP, INT, "3"}},
    {"SpeedLimitValueOffset", {PERSISTENT | BACKUP, INT, "0"}},
    {"SpeedLimitCustomKph20", {PERSISTENT | BACKUP, INT, "20"}},
    {"SpeedLimitCustomKph30", {PERSISTENT | BACKUP, INT, "30"}},
    {"SpeedLimitCustomKph40", {PERSISTENT | BACKUP, INT, "40"}},
    {"SpeedLimitCustomKph50", {PERSISTENT | BACKUP, INT, "50"}},
    {"SpeedLimitCustomKph60", {PERSISTENT | BACKUP, INT, "60"}},
    {"SpeedLimitCustomKph70", {PERSISTENT | BACKUP, INT, "70"}},
    {"SpeedLimitCustomKph80", {PERSISTENT | BACKUP, INT, "80"}},
    {"SpeedLimitCustomKph90", {PERSISTENT | BACKUP, INT, "90"}},
    {"SpeedLimitCustomKph100", {PERSISTENT | BACKUP, INT, "100"}},
    {"SpeedLimitCustomKph110", {PERSISTENT | BACKUP, INT, "110"}},
    {"SpeedLimitCustomKph120", {PERSISTENT | BACKUP, INT, "120"}},
    {"SpeedLimitCustomKph130", {PERSISTENT | BACKUP, INT, "130"}},
    {"SpeedLimitCustomKph140", {PERSISTENT | BACKUP, INT, "140"}},
    {"SpeedLimitCustomKph150", {PERSISTENT | BACKUP, INT, "150"}},
    {"SpeedLimitCustomMph10", {PERSISTENT | BACKUP, INT, "10"}},
    {"SpeedLimitCustomMph15", {PERSISTENT | BACKUP, INT, "15"}},
    {"SpeedLimitCustomMph20", {PERSISTENT | BACKUP, INT, "20"}},
    {"SpeedLimitCustomMph25", {PERSISTENT | BACKUP, INT, "25"}},
    {"SpeedLimitCustomMph30", {PERSISTENT | BACKUP, INT, "30"}},
    {"SpeedLimitCustomMph35", {PERSISTENT | BACKUP, INT, "35"}},
    {"SpeedLimitCustomMph40", {PERSISTENT | BACKUP, INT, "40"}},
    {"SpeedLimitCustomMph45", {PERSISTENT | BACKUP, INT, "45"}},
    {"SpeedLimitCustomMph50", {PERSISTENT | BACKUP, INT, "50"}},
    {"SpeedLimitCustomMph55", {PERSISTENT | BACKUP, INT, "55"}},
    {"SpeedLimitCustomMph60", {PERSISTENT | BACKUP, INT, "60"}},
    {"SpeedLimitCustomMph65", {PERSISTENT | BACKUP, INT, "65"}},
    {"SpeedLimitCustomMph70", {PERSISTENT | BACKUP, INT, "70"}},
    {"SpeedLimitCustomMph75", {PERSISTENT | BACKUP, INT, "75"}},
    {"SpeedLimitCustomMph80", {PERSISTENT | BACKUP, INT, "80"}},
    {"SpeedLimitCustomMph85", {PERSISTENT | BACKUP, INT, "85"}},
    {"SpeedLimitCustomMph90", {PERSISTENT | BACKUP, INT, "90"}},
    {"SpeedLimitCustomMph95", {PERSISTENT | BACKUP, INT, "95"}},

    // Rivian
    {"RivianResumeEnabled", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"RivianCruiseButtonOffset", {PERSISTENT | BACKUP, INT, "0"}},
    {"RivianEnhancedMads", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"RivianEnableAngleSteering",       {PERSISTENT | BACKUP, BOOL, "1"}},
    {"RivianAngleSteerMinSpeed",        {PERSISTENT | BACKUP, INT,  "0"}},
    {"RivianForceTorqueSteer",          {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BOOL, "0"}},
    {"RivianForceTorqueSteerReq",       {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BOOL, "0"}},
    {"RivianAngleSteerPhase",           {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, INT,  "0"}},
    {"RivianAngleSaturated",            {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BOOL, "0"}},
    {"RivianOfftrackCompensationEnabled", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"RivianOfftrackCompensationGain", {PERSISTENT | BACKUP, FLOAT, "0.5"}},
    {"FM_AngleHandBack", {PERSISTENT | BACKUP, INT, "0"}},  // FM Pilot hand-back torque -> angle: 0 AdventurePilot, 1 EVPilot; polled once a second
    {"FM_AngleLowSpeedSmoothing", {PERSISTENT | BACKUP, BOOL, "1"}},  // FM Pilot: AP's 0.4 s crawl smoothing (CP.lateralSmoothSeconds); modeld, live
    {"FM_AngleCrawlHold", {PERSISTENT | BACKUP, BOOL, "1"}},  // FM Pilot: AP's crawl hold while the plan is straight (CP.lateralCrawlHoldSpeed); modeld, live
    {"FM_LatDelayExtra", {PERSISTENT | BACKUP, INT, "0"}},  // FM Pilot Extra Lateral Delay: x 10 ms added to the delay the model is given (0-30; 0 = off); modeld, live
    {"FM_LowSpeedGeometry", {PERSISTENT | BACKUP, BOOL, "0"}},  // FM Pilot Low-Speed Geometry: under 5 m/s follow the plan (pure pursuit), replaces the crawl hold; modeld, live
    {"FM_LatPredictive", {PERSISTENT | BACKUP, BOOL, "0"}},  // FM Pilot Predictive Steering Request: 100 Hz request along the plan's curvature forecast; controlsd, live
    {"FM_TorqueAssistYield", {PERSISTENT | BACKUP, BOOL, "0"}},  // FM Pilot "Let Me Tighten Slow Turns" (EVPilot's torque yield)
    {"FM_AngleCurbGuard", {PERSISTENT | BACKUP, BOOL, "0"}},  // FM Pilot Curb Guard (front ultrasonics, angle, red panda)
    {"FM_AngleCurbGuardRear", {PERSISTENT | BACKUP, BOOL, "0"}},  // FM Pilot Curb Guard: also the inside rear ultrasonics
    {"FM_CurbGuardSlowDist", {PERSISTENT | BACKUP, FLOAT, "1.6"}},  // FM Pilot Curb Guard: Slow From, m (0.8-3.0)
    {"FM_CurbGuardHoldDist", {PERSISTENT | BACKUP, FLOAT, "0.9"}},  // FM Pilot Curb Guard: Hold At, m (0.3-1.5)
    {"FM_TorqueLimitMode", {PERSISTENT | BACKUP, INT, "0"}},  // FM Pilot Torque Limit: 0 AdventurePilot, 1 EVPilot, 2 FM Max Torque; per drive
    {"FM_CustomMaxTorque", {PERSISTENT | BACKUP, INT, "385"}},  // FM Pilot Max Torque, 385-580 step 15; 385 = stock AP; per drive
    {"FM_NavView", {PERSISTENT | BACKUP, INT, "0"}},  // FM Pilot navigation on comma 4: 0 Map, 1 Minimal, 2 Camera, 3 Minimal Cam
    {"FM_TurnBoostScale", {PERSISTENT | BACKUP, INT, "100"}},  // FM Pilot Turn Boost: % of the model's turn head kept (100 = unchanged); live
    {"FM_NavChevrons", {PERSISTENT | BACKUP, BOOL, "0"}},  // FM Pilot: navigation markers on the displayed path (Camera view only)
    {"FM_RivianNav", {PERSISTENT | BACKUP, BOOL, "0"}},  // FM Pilot: fm_rivian_navd follows the truck's Rivian navigation
    {"FM_RivianNavStatus", {CLEAR_ON_MANAGER_START, STRING}},  // fm_rivian_navd status for Sunnylink (no secrets)

    // Stop Distance
    {"SPStopDistance",            {PERSISTENT | BACKUP, INT, "60"}},
    {"SPStopDistancePersonality", {PERSISTENT | BACKUP, BOOL, "0"}},

    // Following Distance
    {"SPFollowingTimeOffset", {PERSISTENT | BACKUP, INT, "0"}},

    // Legacy (Chill) Speed Control
    {"LegacySpeedControl", {PERSISTENT | BACKUP, BOOL, "0"}},

    // Live-learning cruise speed correction
    {"SPLiveSpeedCorrectionEnabled", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"SPCruiseSpeedOffset",          {PERSISTENT | BACKUP, INT,  "0"}},

    // Custom Lead Sensitivity
    {"CustomLeadSensitivity", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"CameraLeadConfidence", {PERSISTENT | BACKUP, INT, "50"}},
    {"RadarLeadConfidence", {PERSISTENT | BACKUP, INT, "50"}},
    {"SmoothLeadHandoffs", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"IgnoreStationaryRadarGhosts", {PERSISTENT | BACKUP, BOOL, "1"}},

    // Smart Cruise Control
    {"MapTargetVelocities", {CLEAR_ON_ONROAD_TRANSITION, STRING}},
    {"SmartCruiseControlMap", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"SmartCruiseControlVision", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"CurveSpeedControl", {PERSISTENT | BACKUP, BOOL, "0"}},  // FM Pilot: no longer read; FM_CurveBoost 3 turns Curve Speed Control on

    // FM Pilot longitudinal options (speed tranche)
    {"FM_AccelBoostMode", {PERSISTENT | BACKUP, INT, "5"}},  // FM Pilot Accel: 0 Off, 3 EP: Set Speed (AccelBoost + EVPilot Set Speed Assist), 5 OP: Boost (default, AP as is), 6 Model: Speed Boost (OP: Boost + AP's Model Speed Boost)
    // AdventurePilot's Model Speed Boost (762cb1ae3, c68b53455), on FM Pilot only with FM_AccelBoostMode 6: percent the model
    // cruises above the speed it picks (5, 10, 15, 20; AP's default is 0 = off, FM's on/off is the Accel picker) and its speed window
    {"ModelSpeedBoost", {PERSISTENT | BACKUP, INT, "10"}},
    {"ModelSpeedBoostMinSpeed", {PERSISTENT | BACKUP, INT, "20"}},  // mph; no boost below
    {"ModelSpeedBoostMaxSpeed", {PERSISTENT | BACKUP, INT, "80"}},  // mph; no boost above
    {"FM_AggressiveSmooth", {PERSISTENT | BACKUP, BOOL, "0"}},  // FM Pilot: Aggressive personality jerk factor 0.75 (EVPilot) instead of 0.5
    {"FM_CurveBoost", {PERSISTENT | BACKUP, INT, "0"}},  // FM Pilot Curve Speed: 0 Off (openpilot), 1 Hold, 2 Light Boost, 3 AP Curve Speed Control (replaces CurveSpeedControl)
    {"FM_CameraCurveSpeed", {PERSISTENT | BACKUP, BOOL, "0"}},  // FM Pilot: Rivian camera lane curvature caps accel in highway curves
    {"FM_SoftFinalStop", {PERSISTENT | BACKUP, BOOL, "0"}},  // FM Pilot: hold the request through the last ~0.7 s of a stop (Rivian)
    {"FM_SoftFinalStopFeedback", {PERSISTENT | BACKUP, BOOL, "0"}},  // FM Pilot: send the Soft Final Stop feedback candidate (Rivian; hidden, off until long-active logs check it)

    // Torque lateral control custom params
    {"CustomTorqueParams", {PERSISTENT | BACKUP , BOOL}},
    {"EnforceTorqueControl", {PERSISTENT | BACKUP, BOOL}},
    {"LateralJerkTorqueController", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"LiveTorqueParamsToggle", {PERSISTENT | BACKUP , BOOL}},
    {"LiveTorqueParamsRelaxedToggle", {PERSISTENT | BACKUP , BOOL}},
    {"TorqueControlTune", {PERSISTENT | BACKUP, FLOAT}},
    {"TorqueControlTuneMigrated", {PERSISTENT | BACKUP, STRING, "0.0"}},
    {"TorqueParamsOverrideEnabled", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"TorqueParamsOverrideFriction", {PERSISTENT | BACKUP, FLOAT, "0.1"}},
    {"TorqueParamsOverrideLatAccelFactor", {PERSISTENT | BACKUP, FLOAT, "2.5"}},
};
