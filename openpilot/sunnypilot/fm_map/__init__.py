"""FM Pilot map (OpenStreetMap road file on the comma): fm_mapd publishes fmMap for Turn Landing and Keep Right."""
PARAMS = ("FM_TurnLanding", "FM_KeepRight")
OWNER = "fm_mapd"


def should_run(started: bool, params, CP) -> bool:
  """Only while driving with Turn Landing or Keep Right on."""
  return started and any(params.get_bool(k) for k in PARAMS)
