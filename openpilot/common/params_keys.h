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

    // sunnypilot model params
    {"CameraOffset", {PERSISTENT | BACKUP, FLOAT, "0.0"}},
    {"LagdToggle", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"LagdToggleDelay", {PERSISTENT | BACKUP, FLOAT, "0.2"}},
    {"LagdValueCache", {PERSISTENT, FLOAT, "0.2"}},
    {"LaneTurnDesire", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"LaneTurnValue", {PERSISTENT | BACKUP, FLOAT, "19.0"}},
    {"Blendful", {PERSISTENT | BACKUP, BOOL, "0"}},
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
    {"SpeedLimitAssistPaused", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BOOL}},  // Rivian: Assist paused by a tap on the sign, this drive only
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
    {"RivianMaxCruiseSpeed", {PERSISTENT | BACKUP, INT, "0"}},  // km/h or mph as the device shows, 0=off; Rivians without the longitudinal kit
    {"RivianEnhancedMads", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"RivianEnableAngleSteering",       {PERSISTENT | BACKUP, BOOL, "1"}},
    {"RivianAngleSteerMinSpeed",        {PERSISTENT | BACKUP, INT,  "0"}},
    {"RivianAngleSteerMinSpeedUnit",    {PERSISTENT | BACKUP, INT,  "0"}},  // unit of the value above: 0 old mph, 1 mph, 2 km/h
    {"RivianForceTorqueSteer",          {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BOOL, "0"}},
    {"RivianForceTorqueSteerReq",       {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BOOL, "0"}},
    {"RivianAngleSteerPhase",           {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, INT,  "0"}},
    {"RivianAngleSaturated",            {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BOOL, "0"}},
    {"RivianOfftrackCompensationEnabled", {PERSISTENT | BACKUP, BOOL, "0"}},
    // torque limits whenever torque steers, on any harness (opendbc car/rivian/steer_tune.py): 0 Stock, 1 Highway, 2 Aggressive,
    // 3 Custom (the five values below), 4 FM Max, 5 FM Max v2
    {"RivianSteerTune",                 {PERSISTENT | BACKUP, INT,  "0"}},
    {"RivianSteerLowBoost",             {PERSISTENT | BACKUP, INT,  "0"}},
    {"RivianSteerHighBoost",            {PERSISTENT | BACKUP, INT,  "0"}},
    {"RivianSteerDeltaUp",              {PERSISTENT | BACKUP, INT,  "3"}},
    {"RivianSteerDeltaDown",            {PERSISTENT | BACKUP, INT,  "5"}},
    {"RivianSteerSmoothing",            {PERSISTENT | BACKUP, BOOL, "0"}},
    {"RivianOfftrackCompensationGain", {PERSISTENT | BACKUP, FLOAT, "0.5"}},

    // FM Pilot (Dec 29 port)
    {"FM_SmoothingMode", {PERSISTENT | BACKUP, INT, "1"}},  // angle harness, low-speed smoothing: 0 off, 1 AdventurePilot, 2 DD Softness (angle only)
    {"FM_SoftnessLevel", {PERSISTENT | BACKUP, INT, "2"}},  // with FM_SmoothingMode 2: 1 light, 2 medium, 3 heavy
    {"FM_AngleCrawlHold", {PERSISTENT | BACKUP, BOOL, "1"}},  // angle harness: AP's crawl hold below 3 m/s
    {"FM_HandoverMode", {PERSISTENT | BACKUP, INT, "0"}},  // angle harness, angle <-> torque handover: 0 Stock AdventurePilot, 1 DD-Angle, 2 EVPilot
    {"FM_AngleTorqueOverlap", {PERSISTENT | BACKUP, BOOL, "0"}},  // angle harness: angle and torque overlap during a handover, with any handover mode
    {"FM_AssistYield", {PERSISTENT | BACKUP, BOOL, "0"}},  // any Rivian: low-speed torque stops pulling back when the driver steers tighter into a turn
    {"FM_TorqueSmoothingNotLimit", {PERSISTENT | BACKUP, BOOL, "0"}},  // any Rivian: a tune's torque low-pass isn't reported to openpilot as a limit
    {"FM_SetSpeedAssist", {PERSISTENT | BACKUP, BOOL, "0"}},  // openpilot longitudinal: raises the model's accel toward the set speed (EVPilot)
    {"FM_SetSpeedAssistEngageGrace", {PERSISTENT | BACKUP, BOOL, "1"}},  // with FM_SetSpeedAssist: 3 s of extra accel after engaging
    {"FM_CrawlGuard", {PERSISTENT | BACKUP, BOOL, "0"}},  // openpilot longitudinal: below 1 m/s a braking plan never comes out as throttle (EVPilot)
    {"FM_BlendfulMinSpeed", {PERSISTENT | BACKUP, FLOAT, "5.0"}},  // m/s, 0.3 to 5.0, 5.0 = stock
    {"FM_BlendfulTurnRelease", {PERSISTENT | BACKUP, BOOL, "0"}},  // Blendful lets go for a turn signal below 20 mph or a turn the model predicts
    {"FM_BlendfulCenterLine", {PERSISTENT | BACKUP, BOOL, "0"}},  // Blendful with only a left line: stay a distance from it, the right curb is the limit
    {"FM_BlendfulCenterLineDistance", {PERSISTENT | BACKUP, FLOAT, "1.8"}},  // m, line to the middle of the car, 1.4 to 2.4
    {"FM_BlendfulRightCurb", {PERSISTENT | BACKUP, BOOL, "0"}},  // Blendful with no lines: keep right, a distance from the right curb
    {"FM_BlendfulRightCurbDistance", {PERSISTENT | BACKUP, FLOAT, "2.0"}},  // m, curb to the middle of the car, 1.6 to 2.8
    {"FM_GiveWay", {PERSISTENT | BACKUP, BOOL, "0"}},  // Rivian: torque against the driver's hand goes down with how hard they push
    {"FM_HoldWheelAtStop", {PERSISTENT | BACKUP, BOOL, "0"}},  // Rivian: stopped, a wheel the driver moved stays where they left it
    {"FM_SmoothExit", {PERSISTENT | BACKUP, BOOL, "0"}},  // Rivian: torque comes off before the wheel gets back to openpilot's angle after a correction
    {"FM_TurnDesire", {PERSISTENT | BACKUP, INT, "0"}},  // Rivian, turn signal hint to the model: 0 off, 1 Lane Turn Desire, 2 Automatic Turn Initiation
    {"FM_TurnHintOnSignal", {PERSISTENT | BACKUP, BOOL, "1"}},  // with FM_TurnDesire 2: below 20 mph the signal alone picks the side
    {"FM_RepeatDesires", {PERSISTENT | BACKUP, INT, "1"}},  // with FM_TurnDesire: send the hint again. 0 off, 1 stock (the hint's own rule), 2 EVPilot
    {"FM_TurnStopCheck", {PERSISTENT | BACKUP, BOOL, "0"}},  // with FM_TurnDesire 1: no hint and no EVP Follow Path while stopped or stopping
    {"FM_TurnMode", {PERSISTENT | BACKUP, INT, "0"}},  // Rivian, steering help in signaled turns: 0 off, 1 StarPilot Turn Assist, 2 EVP Follow Path
    {"FM_FollowPathSmoothEnd", {PERSISTENT | BACKUP, BOOL, "0"}},  // with FM_TurnMode 2: EVP Follow Path lets go over the rest of the turn
    {"FM_FinishTurn", {PERSISTENT | BACKUP, BOOL, "0"}},  // with FM_TurnMode 2: carries on with a signaled right turn the model forgets half way
    {"FM_StarPilotLowSpeedCurvature", {PERSISTENT | BACKUP, BOOL, "0"}},  // Rivian, modeld_v2: StarPilot's 2.5 m/s curvature floor and creep turn correction
    {"FM_SteerController", {PERSISTENT | BACKUP, INT, "0"}},  // 0 Stock AdventurePilot, 1 StarPilot Tuned
    {"FM_WobbleDamping", {PERSISTENT | BACKUP, BOOL, "0"}},  // Rivian, stock torque controllers: damps a 2-5 Hz weave from 10 to 45 mph (DD-Angle)
    {"FM_SteerValuesApply", {PERSISTENT | BACKUP, BOOL, "0"}},  // apply the saved steering values below to the selected controller
    // saved steering values, percent; names, bounds and labels: sunnypilot/selfdrive/controls/lib/fm_starpilot/value_table.py
    {"FM_SteerVal_ff_gain_left", {PERSISTENT | BACKUP, FLOAT, "0"}},
    {"FM_SteerVal_ff_gain_right", {PERSISTENT | BACKUP, FLOAT, "0"}},
    {"FM_SteerVal_turn_in_boost_left", {PERSISTENT | BACKUP, FLOAT, "0.5"}},
    {"FM_SteerVal_turn_in_boost_right", {PERSISTENT | BACKUP, FLOAT, "0.5"}},
    {"FM_SteerVal_unwind_taper_left", {PERSISTENT | BACKUP, FLOAT, "0.5"}},
    {"FM_SteerVal_unwind_taper_right", {PERSISTENT | BACKUP, FLOAT, "0.5"}},
    {"FM_SteerVal_center_taper_max", {PERSISTENT | BACKUP, FLOAT, "0.5"}},
    {"FM_SteerVal_highway_center_taper_max", {PERSISTENT | BACKUP, FLOAT, "0.5"}},
    {"FM_SteerVal_center_deadband_crawl_deg", {PERSISTENT | BACKUP, FLOAT, "0"}},
    {"FM_SteerVal_center_deadband_low_deg", {PERSISTENT | BACKUP, FLOAT, "0"}},
    {"FM_SteerVal_center_deadband_mid_deg", {PERSISTENT | BACKUP, FLOAT, "0.5"}},
    {"FM_SteerVal_center_deadband_fast_deg", {PERSISTENT | BACKUP, FLOAT, "0.5"}},
    {"FM_SteerVal_center_deadband_highway_deg", {PERSISTENT | BACKUP, FLOAT, "0.5"}},
    {"FM_SteerVal_turn_in_threshold_reduction_left", {PERSISTENT | BACKUP, FLOAT, "0"}},
    {"FM_SteerVal_turn_in_threshold_reduction_right", {PERSISTENT | BACKUP, FLOAT, "0"}},
    {"FM_SteerVal_unwind_threshold_increase_left", {PERSISTENT | BACKUP, FLOAT, "0"}},
    {"FM_SteerVal_unwind_threshold_increase_right", {PERSISTENT | BACKUP, FLOAT, "0"}},
    {"FM_SteerVal_crawl_turn_in_ff_boost_left", {PERSISTENT | BACKUP, FLOAT, "0"}},
    {"FM_SteerVal_crawl_turn_in_ff_boost_right", {PERSISTENT | BACKUP, FLOAT, "0"}},
    {"FM_SteerVal_low_speed_angle_assist_max_torque", {PERSISTENT | BACKUP, FLOAT, "0"}},
    {"FM_SteerVal_curvy_speed_min", {PERSISTENT | BACKUP, FLOAT, "0"}},
    {"FM_SteerVal_curvy_speed_max", {PERSISTENT | BACKUP, FLOAT, "0"}},
    {"FM_SteerVal_curvy_turn_in_trim_speed_min", {PERSISTENT | BACKUP, FLOAT, "0"}},
    {"FM_SteerVal_curvy_turn_in_trim_speed_max", {PERSISTENT | BACKUP, FLOAT, "0"}},
    {"FM_SteerVal_curvy_turn_in_trim_left", {PERSISTENT | BACKUP, FLOAT, "0"}},
    {"FM_SteerVal_curvy_turn_in_trim_right", {PERSISTENT | BACKUP, FLOAT, "0"}},
    {"FM_SteerVal_curvy_unwind_floor_relief_left", {PERSISTENT | BACKUP, FLOAT, "0"}},
    {"FM_SteerVal_curvy_unwind_floor_relief_right", {PERSISTENT | BACKUP, FLOAT, "0"}},
    {"FM_SteerVal_curvy_unwind_extra_reduction_left", {PERSISTENT | BACKUP, FLOAT, "0"}},
    {"FM_SteerVal_curvy_unwind_extra_reduction_right", {PERSISTENT | BACKUP, FLOAT, "0"}},
    // learned torque values of the steering tunes with another torque scale than stock (torqued); the stock scale's stay in LiveTorqueParameters
    {"FM_LiveTorqueParametersByScale", {PERSISTENT | DONT_LOG, JSON}},

    // Stop Distance
    {"SPStopDistance",            {PERSISTENT | BACKUP, INT, "60"}},
    {"SPStopDistancePersonality", {PERSISTENT | BACKUP, BOOL, "0"}},

    // Following Distance
    {"SPFollowingTimeOffset", {PERSISTENT | BACKUP, INT, "0"}},

    // Legacy (Chill) Speed Control
    {"LegacySpeedControl", {PERSISTENT | BACKUP, BOOL, "0"}},
    // Model Speed Boost: percent the model cruises above the speed it picks (0, 5, 10, 15, 20)
    {"ModelSpeedBoost", {PERSISTENT | BACKUP, INT, "0"}},
    {"ModelSpeedBoostMinSpeed", {PERSISTENT | BACKUP, INT, "20"}},  // mph; no boost below
    {"ModelSpeedBoostMaxSpeed", {PERSISTENT | BACKUP, INT, "80"}},  // mph; no boost above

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
    {"CurveSpeedControl", {PERSISTENT | BACKUP, BOOL, "0"}},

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
