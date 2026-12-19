from types import SimpleNamespace as NS

from opendbc.car.tesla_ap1 import cluster as ic
from opendbc.car.tesla_ap1.preap.buddy import BuddyDisplay, lane_frames, lead_frame


def scene():
  x = list(range(0, 61, 5))
  lines = [NS(x=x, y=[offset + 0.0004 * t**2 for t in x]) for offset in (-5, -1.8, 1.8, 5)]
  return NS(laneLines=lines, laneLineProbs=[0, .9, .9, 0], position=NS(x=x, y=[0.0004 * t**2 for t in x]),
            leadsV3=[NS(prob=.99, x=[31.52], y=[0], v=[20])])


def test_lane_sides_and_road_markers():
  model = scene()
  for sides, markers in enumerate(((63, 0), (251, 4), (31, 19), (219, 23))):
    model.laneLineProbs = [0, int(bool(sides & 1)), int(bool(sides & 2)), 0]
    lanes, road, _ = lane_frames(model, 17)
    assert lanes[0] & 3 == sides
    assert lanes[6] == (0, 2, 8, 10)[sides]
    assert lanes[7] == 16
    assert tuple(road[1:3]) == markers
    assert ic.unpack(0x239, lanes)["DAS_virtualLaneC2"] > 0
  lanes, road, _ = lane_frames(None, 0)
  assert lanes[0] & 3 == lanes[6] == lanes[1] == 0
  assert road[1:3] == bytes((63, 0))


def test_lead_priority_and_clearing():
  model = scene()
  radar = NS(leadOne=NS(status=True, dRel=23.5, vRel=-6, yRel=.7))
  data = lead_frame(radar, model, 20, 0)
  assert data[:2] == bytes((16, 47))
  assert data[2] & 15 == 6
  assert (int.from_bytes(data, "little") >> 20) & 127 == 61
  assert data[3] >> 3 == 1 and data[4:] == bytes(4)
  radar.leadOne.dRel = float("nan")
  assert lead_frame(radar, model, 20, 0) == bytes(8)
  radar.leadOne.status = False
  assert lead_frame(radar, model, 20, 0) == bytes(8)
  assert lead_frame(None, model, 20, 0)[1] == 60
  assert lead_frame(None, None, 20, 0) == bytes(8)


def test_display_cadence_and_immediate_disengagement():
  display = BuddyDisplay()
  model = scene()
  frames = [dict(display.update(i, True, True, 80, 20, lambda: (model, None))) for i in range(100)]
  for address in (0x239, 0x309, 0x3A9):
    assert sum(address in f for f in frames) == 10
  assert sum(0x399 in f for f in frames) == 2
  assert frames[0][0x399][:3] == bytes((5, 16, 16))
  off = dict(display.update(101, True, False, 80, 20, None))
  assert off[0x399][:3] == bytes((1, 16, 16))
  clear = dict(display.update(110, False, False, 80, 20, lambda: (model, None)))
  assert clear[0x239][6] == 0 and clear[0x309] == bytes(8)
  assert clear[0x399][:3] == bytes((1, 0, 0))
  display.update(111, True, True, 80, 20, None)
  assert dict(display.update(112, False, True, 80, 20, None))[0x399][:3] == bytes((1, 0, 0))
  assert not display.update(120, False, True, 80, 20, None)


def test_bad_provider_clears_scene_and_keeps_status():
  def broken():
    raise RuntimeError

  frames = dict(BuddyDisplay().update(0, True, False, 50, 20, broken))
  assert frames[0x399][1] == 10
  assert frames[0x239][6] == 0 and frames[0x309] == bytes(8)


def test_unity_summary_status_and_clearing():
  display = BuddyDisplay()
  first = dict(display.update(0, True, True, 80, 20, None, 25, True))
  assert set(first) == {0x239, 0x309, 0x389, 0x399, 0x3A9, 0x659}
  assert first[0x659] == bytes((0x85, 72, 0x22, 128, 90, 16, 0, 64))
  assert first[0x389][-1] == ic.tesla_checksum(0x389, first[0x389])
  assert int.from_bytes(first[0x389][:2], "little") == 280
  imperial = dict(display.update(10, True, True, 45, 20, None, 25, False))
  assert imperial[0x659][1] == 45 and imperial[0x659][4] == 56
  off = dict(display.update(11, False, False, 80, 20, None, 25))
  assert off[0x659] == bytes((1, 0, 32, 128, 0, 0, 0, 64))
  assert off[0x389][:2] == bytes(2)
  assert not display.update(20, False, False, 0, 0, None)


def test_buddy_status_transitions():
  display = BuddyDisplay()
  for frame, (enabled, available, active, expected) in enumerate((
    (True, False, False, 1), (True, True, False, 2), (True, True, True, 5),
    (True, True, False, 2), (True, False, False, 1), (True, True, False, 2), (False, True, False, 1),
  )):
    data = dict(display.update(frame, enabled, active, 80, 20, None, available=available))
    assert data[0x399][0] == data[0x659][0] & 15 == expected
    assert data[0x399][7] == ic.tesla_checksum(0x399, data[0x399][:7])
    assert data[0x659][6:] == bytes((0, 64))
