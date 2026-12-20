import math
import statistics
from collections import deque

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.hyundai.values import DBC, HyundaiFlags

from opendbc.sunnypilot.car.hyundai.radar_interface_ext import RadarInterfaceExt

RADAR_START_ADDR = 0x500
RADAR_MSG_COUNT = 32

# The Custin carries its track list at 0x238 on bus 1 rather than in the Mando 0x500 block.
# Fields were reverse engineered from the car's own logs, see opendbc/dbc/custin_radar.dbc.
# Ported from henryopen hcop (c4-only); only the radar parsing, nothing else.
# The thirty addresses are ten targets of three messages each, not thirty tracks.
CUSTIN_RADAR_START_ADDR = 0x238
CUSTIN_RADAR_STRIDE = 3
CUSTIN_RADAR_TRACKS = 10
CUSTIN_RADAR_ADDRS = tuple(range(CUSTIN_RADAR_START_ADDR,
                                CUSTIN_RADAR_START_ADDR + CUSTIN_RADAR_STRIDE * CUSTIN_RADAR_TRACKS,
                                CUSTIN_RADAR_STRIDE))
CUSTIN_PRIMARY_ONLY = True  # see the comment in _update_custin
CUSTIN_MIN_RANGE = 2.0      # below this is bumper clutter, and an empty slot reads zero
CUSTIN_PRIMARY_MIN_RANGE = 0.5  # except on the stock ACC's own pick (stopped-behind car)
CUSTIN_MAX_ABS_Y = 5.5      # this lane and the two beside it; roadside structure sits outside
CUSTIN_WINDOW = 12          # ~0.36 s of history at 33 Hz
CUSTIN_MIN_SAMPLES = 6
CUSTIN_MAX_GAP = 0.2        # seconds without an update before a slot is considered reused
CUSTIN_MIN_SCORE = 30       # the radar's own tracking score, 31 is saturated
CUSTIN_LANE_SCORE = 20      # a low score in our own lane is still a car, see _update_custin
CUSTIN_LANE_HALF_WIDTH = 1.5  # metres, where a car we are following actually sits
CUSTIN_MIN_HITS = 8         # consecutive good frames before a track is handed over
CUSTIN_MAX_JUMP = 3.0       # metres of range jump that means a different object took the slot


class CustinSlot:
  """Speed comes from the track's own V_ABS; range is averaged over a short window."""

  def __init__(self):
    self.hist: deque = deque(maxlen=CUSTIN_WINDOW)

  def reset(self):
    self.hist.clear()

  def update(self, t, d_rel, v_abs) -> bool:
    """-> True when a different object has taken the slot."""
    swapped = bool(self.hist) and (t - self.hist[-1][0] > CUSTIN_MAX_GAP
                                   or abs(d_rel - self.hist[-1][1]) > CUSTIN_MAX_JUMP)
    if swapped:
      self.hist.clear()
    self.hist.append((t, d_rel, v_abs))
    return swapped

  def solve(self, v_ego):
    """-> (dRel, vRel) or None, with vRel from the radar's V_ABS rather than
    differentiating range (which reads ~1.5 m of noise on a 30 m target and can
    call a stationary car 'opening'). The median rejects the odd bad frame."""
    if not self.hist:
      return None
    v_rel = statistics.median([p[2] for p in self.hist]) - v_ego
    if len(self.hist) < CUSTIN_MIN_SAMPLES:
      return self.hist[-1][1], v_rel
    ts = [p[0] for p in self.hist]
    ds = [p[1] for p in self.hist]
    n = len(ts)
    mean_t = sum(ts) / n
    mean_d = sum(ds) / n
    return mean_d + v_rel * (ts[-1] - mean_t), v_rel


# POC for parsing corner radars: https://github.com/commaai/openpilot/pull/24221/


def get_radar_can_parser(CP):
  if Bus.radar not in DBC[CP.carFingerprint]:
    return None

  if CP.flags & HyundaiFlags.CUSTIN_RADAR:
    addrs, freq = CUSTIN_RADAR_ADDRS, 33
  else:
    addrs, freq = tuple(range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT)), 50

  messages = [(f"RADAR_TRACK_{addr:x}", freq) for addr in addrs]
  return CANParser(DBC[CP.carFingerprint][Bus.radar], messages, 1)


def get_speed_can_parser(CP):
  # The Custin track list only carries each target's absolute speed, so the car's own
  # speed has to come off the powertrain bus to turn that into a relative speed.
  return CANParser(DBC[CP.carFingerprint][Bus.pt], [("WHL_SPD11", 50)], 0)


class RadarInterface(RadarInterfaceBase, RadarInterfaceExt):
  def __init__(self, CP, CP_SP):
    RadarInterfaceBase.__init__(self, CP, CP_SP)
    RadarInterfaceExt.__init__(self, CP, CP_SP)
    self.custin = bool(CP.flags & HyundaiFlags.CUSTIN_RADAR)
    self.addrs = CUSTIN_RADAR_ADDRS if self.custin else tuple(range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT))
    self.trigger_msg = self.addrs[-1]
    self.rcp = None if CP.radarUnavailable else get_radar_can_parser(CP)
    self.scp = None
    self.v_ego = 0.
    self.slots = {addr: CustinSlot() for addr in CUSTIN_RADAR_ADDRS} if self.custin else {}
    self.frame_time = 0.
    self.hits: dict[int, int] = dict.fromkeys(self.slots, 0)
    self.all_points: list = []  # every track, where ret.points is only what radard may follow

    # ESCC (0x2AB) takes priority over the stock radar track list when present;
    # otherwise the ext parser is only needed when there is no radar parser.
    if self.ESCC.enabled or self.rcp is None:
      self.initialize_radar_ext(self.trigger_msg)
    elif self.custin:
      self.scp = get_speed_can_parser(CP)

  def update(self, can_strings):
    if self.custin and not self.use_radar_interface_ext and self.rcp is not None and can_strings:
      self.frame_time = can_strings[-1][0] * 1e-9
      if self.scp is not None:
        self.scp.update(can_strings)
        whl = self.scp.vl["WHL_SPD11"]
        speeds = (whl["WHL_SPD_FL"], whl["WHL_SPD_FR"], whl["WHL_SPD_RL"], whl["WHL_SPD_RR"])
        self.v_ego = sum(speeds) / 4. * CV.KPH_TO_MS * self.CP.wheelSpeedFactor
    return RadarInterfaceBase.update(self, can_strings)

  def _update(self, rcp, updated_messages):
    ret = structs.RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True

    if self.use_radar_interface_ext:
      return self.update_ext(rcp, ret)

    if self.custin:
      return self._update_custin(rcp, ret)

    for addr in range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT):
      msg = rcp.vl[f"RADAR_TRACK_{addr:x}"]

      if addr not in self.pts:
        self.pts[addr] = structs.RadarData.RadarPoint()
        self.pts[addr].trackId = self.track_id
        self.track_id += 1

      valid = msg['STATE'] in (3, 4)
      if valid:
        azimuth = math.radians(msg['AZIMUTH'])
        self.pts[addr].dRel = math.cos(azimuth) * msg['LONG_DIST']
        self.pts[addr].yRel = 0.5 * -math.sin(azimuth) * msg['LONG_DIST']
        self.pts[addr].vRel = msg['REL_SPEED']

      else:
        del self.pts[addr]

    ret.points = list(self.pts.values())
    return ret

  def _update_custin(self, rcp, ret):
    # 0x238 is the target the car's own ACC has locked onto. The rest of the list is
    # raw (a guardrail can read as a car keeping station), so the whole list is
    # decoded into all_points while radard is handed the primary target alone.
    for addr in self.addrs:
      msg = rcp.vl[f"RADAR_TRACK_{addr:x}"]

      if addr not in self.pts:
        self.pts[addr] = structs.RadarData.RadarPoint()
        self.pts[addr].trackId = self.track_id
        self.track_id += 1

      rng = msg['LONG_DIST']
      y_rel = -msg['LAT_DIST']
      slot = self.slots[addr]

      primary = addr == self.addrs[0]
      floor = CUSTIN_PRIMARY_MIN_RANGE if primary else CUSTIN_MIN_RANGE
      # SCORE tracks lateral offset/track age more than reading quality, so let
      # lateral offset decide what counts as ours (see hcop for measurements).
      in_lane = abs(y_rel) < CUSTIN_LANE_HALF_WIDTH
      score_ok = (msg['SCORE'] >= CUSTIN_MIN_SCORE
                  or (in_lane and msg['SCORE'] >= CUSTIN_LANE_SCORE))
      keep = (rng > floor and score_ok
              and (primary or abs(y_rel) < CUSTIN_MAX_ABS_Y))
      if keep:
        # 0x238 is whichever target the stock ACC has chosen, not a fixed slot, so
        # it changes car without saying so; a jump/gap means a new trackId.
        if slot.update(self.frame_time, rng, msg['V_ABS']):
          self.pts[addr].trackId = self.track_id
          self.track_id += 1
        self.hits[addr] = min(self.hits[addr] + 1, CUSTIN_MIN_HITS)
      else:
        slot.reset()
        self.hits[addr] = 0

      fit = slot.solve(self.v_ego)
      valid = fit is not None and self.hits[addr] >= CUSTIN_MIN_HITS
      if valid:
        self.pts[addr].dRel, self.pts[addr].vRel = fit
        self.pts[addr].yRel = y_rel
      else:
        del self.pts[addr]

    self.all_points = list(self.pts.values())
    if CUSTIN_PRIMARY_ONLY:
      primary = self.pts.get(self.addrs[0])
      ret.points = [primary] if primary is not None else []
    else:
      ret.points = self.all_points
    return ret
