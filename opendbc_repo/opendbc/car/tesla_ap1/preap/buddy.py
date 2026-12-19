"""Pre-AP MCU1 display frames. No steering, pedal, body or cruise commands."""
import math

from opendbc.car.tesla_ap1 import cluster as ic
from opendbc.car.tesla_ap1.ic_lanes import lane_poly_from_model_v2, path_poly_unscaled


def display_state(active, available):
  # BogGyver tesla_unity_dev HUD_module uses one status for DAS and the legacy summary.
  # Unity uses 5 for openpilot on the legacy display. Tesla labels this state ACTIVE_NAVIGATE_ON_AUTOPILOT.
  if active:
    return ic.AP_STATE_OPENPILOT
  return ic.AP_STATE_AVAILABLE if available else ic.AP_STATE_UNAVAILABLE


def buddy_status(limit: int, counter: int, active=False, available=False) -> bytes:
  raw = limit // 5 if 0 < limit < 150 and limit % 5 == 0 else 0
  state = display_state(active, available)
  data = bytes((state, raw, raw, 0, 0, int(raw > 0), (counter & 15) << 4))
  return data + bytes((ic.tesla_checksum(0x399, data),))


def buddy_summary(active, limit, speed, cruise, metric, available=False):
  """Legacy MCU1 summary, 0x659. The steering and pedal enable bits stay clear."""
  factor = 3.6 if metric else 3.6 / 1.609344

  def digit(ms):
    return int(ms * factor + 0.5) if math.isfinite(ms) and 0 <= ms * factor <= 250 else 0

  # Unity packs the low five bits of the physical sign in this legacy field.
  # The full sign is transmitted separately in 0x399.
  return bytes((display_state(active, available) | (0x80 if active else 0), digit(speed), 0x22 if active else 0x20, 0x80,
                digit(cruise), limit & 31 if 0 < limit < 150 else 0, 0, 0x40))


def buddy_status2(active, cruise, counter):
  # Pre-AP Unity DAS_status2 uses 0.2 mph per step, unlike the AP1 DBC (0.4).
  raw = round(cruise * 3.6 / 1.609344 / 0.2) if 0 < cruise <= 70 else 0
  # ACC target report, curve state, zero offset, no collision alert.
  data = bytes((raw & 255, raw >> 8, 0, 4, 0x26 if active else 0x25, 128, ((counter & 15) << 4) | 15))
  return data + bytes((ic.tesla_checksum(0x389, data),))


def lane_frames(model, counter):
  """DAS_lanes and road-marking telemetry. Clear each side independently."""
  left = right = False
  width = 3.7
  path = None
  if model is not None:
    try:
      probs = model.laneLineProbs
      left, right = (0.45 < float(probs[i]) <= 1.0 for i in (1, 2))
      if left and right:
        path = lane_poly_from_model_v2(model)
        if path is not None:
          a, b = model.laneLines[1], model.laneLines[2]
          i = min(range(len(a.x)), key=lambda j: abs(a.x[j] - 20))
          measured = abs(a.y[i] - b.y[i])
          if 2.4 <= measured <= 5.5:
            width = measured
      if path is None:
        path = path_poly_unscaled(model)
    except (AttributeError, IndexError, TypeError, ValueError, ArithmeticError):
      path = None
  if path is None:
    left = right = False
    path = ic.ModelPath(0, 0, 0, 0, 0)
  values = {"DAS_virtualLaneWidth": width, "DAS_virtualLaneViewRange": path.view_range_m,
            "DAS_virtualLaneC0": path.c0, "DAS_virtualLaneC1": path.c1,
            "DAS_virtualLaneC2": path.c2, "DAS_virtualLaneC3": path.c3}
  for side, visible in (("left", left), ("right", right)):
    values[f"DAS_{side}LaneExists"] = int(visible)
    values[f"DAS_{side}LineUsage"] = 2 * int(visible)
  word = ic.pack(ic.DAS_LANES, ic.SIGNALS[ic.DAS_LANES], values)
  # Unity DAS_telemetry mux 0: lane type 3/7, quality 3/0, color 1/0.
  types = (3 if left else 7) | ((3 if right else 7) << 3)
  road = bytes((0, types | (192 if left else 0), (4 if left else 0) | (19 if right else 0), 0, 0, 0, 0, 0))
  return ic.finish(ic.DAS_LANES, word, counter), road, path.c0


def lead_frame(radar, model, speed, offset):
  """Unity DAS_object mux 0, one display-only object. A negative detection clears it."""
  try:
    if radar is not None:
      lead = radar.leadOne
      if not lead.status:
        return bytes(8)
      dx, dy, dv = lead.dRel, offset - lead.yRel, lead.vRel
    elif ic.lead_distance_from_model_v2(model) is not None:
      lead = model.leadsV3[0]
      # Same camera-to-bumper offset and coordinate convention as radard.
      dx, dy, dv = lead.x[0] - 1.52, offset + lead.y[0], lead.v[0] - speed
    else:
      return bytes(8)
    if not (0.5 <= dx <= 126 and -22.05 <= dy <= 22.4 and math.isfinite(dv)):
      return bytes(8)
    vx = round((max(-30, min(26, dv)) + 30) / 4)
    y = round((dy + 22.05) / 0.35)
    word = (2 << 3) | (round(dx * 2) << 8) | (vx << 16) | (y << 20) | (1 << 27)
    return word.to_bytes(8, "little")
  except (AttributeError, IndexError, TypeError, ValueError, ArithmeticError):
    return bytes(8)


class BuddyDisplay:
  def __init__(self):
    self.enabled = False
    self.active = False
    self.counter = 0
    self.available = False

  def update(self, frame, enabled, active, limit, speed, provider, cruise=0.0, metric=True, available=False):
    frames = []
    active = bool(enabled and active)
    available = bool(enabled and available and not active)
    clearing = self.enabled and not enabled
    changed = enabled != self.enabled or active != self.active or available != self.available
    if not enabled:
      limit = speed = cruise = 0
    if changed or (enabled and frame % 50 == 0):
      frames.append((0x399, buddy_status(limit if enabled else 0, self.counter, active, available)))
      frames.append((0x389, buddy_status2(active, cruise, self.counter)))
      self.counter = (self.counter + 1) % 16
    if changed or (enabled and frame % 10 == 0):
      frames.append((0x659, buddy_summary(active, limit, speed, cruise, metric, available)))
    self.enabled = enabled
    self.active = active
    self.available = available
    if clearing or (enabled and frame % 10 == 0):
      try:
        model, radar = provider() if enabled and provider else (None, None)
        lanes, road, offset = lane_frames(model, frame // 10)
        lead = lead_frame(radar, model, speed, offset)
      except Exception:
        # A bad display sample must never suppress control frames or an AP-off update.
        lanes, road, _ = lane_frames(None, frame // 10)
        lead = bytes(8)
      frames.extend(((0x239, lanes), (0x3A9, road), (0x309, lead)))
    return frames
