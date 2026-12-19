from openpilot.selfdrive.car.buddy_monitor import ADDRESSES, BuddyMonitor, last_status


def test_feedback_window(tmp_path):
  path = tmp_path / "feedback"
  monitor = BuddyMonitor()
  monitor.start -= 4
  monitor.update([(0, [(a, bytes([16 if a == 0x309 else 5]) + bytes(7), 128) for a in ADDRESSES])], path)
  assert last_status(path) == "CAN 6/6 AP lanes lead"
  monitor.start -= 4
  monitor.update([(0, [(0x659, bytes(8), 192), (0x399, bytes(8), 0), (0x239, bytes(8), 129)])], path)
  assert last_status(path) == "CAN 0/6 rejected 659"


def test_lateral_feedback_survives_idle(tmp_path):
  path = tmp_path / "feedback"
  monitor = BuddyMonitor()
  active = [(0x399, bytes([5]) + bytes(7), 128), (0x389, bytes(4) + bytes([0x26]) + bytes(3), 192),
            (0x659, bytes([0x85]) + bytes(7), 128)]
  monitor.update([(0, active)], path, lateral=True)
  monitor.start -= 4
  monitor.update([], path)
  monitor.start -= 4
  monitor.update([(0, [(0x399, bytes([1]) + bytes(7), 128)])], path)
  assert last_status(path) == "CAN 1/6 no objects | LAT 399 659 rejected 389"

  fresh = BuddyMonitor()
  fresh.start -= 4
  fresh.update([(0, [(0x399, bytes([1]) + bytes(7), 128)])], path, lateral=True)
  assert last_status(path) == "CAN 1/6 no objects | LAT none"
