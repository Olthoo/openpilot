from openpilot.selfdrive.car.buddy_monitor import ADDRESSES, BuddyMonitor, last_status


def test_feedback_window(tmp_path):
  path = tmp_path / "feedback"
  monitor = BuddyMonitor()
  monitor.start -= 4
  monitor.update([(0, [(a, bytes([16 if a == 0x309 else 3]) + bytes(7), 128) for a in ADDRESSES])], path)
  assert last_status(path) == "CAN 6/6 AP lanes lead"
  monitor.start -= 4
  monitor.update([(0, [(0x659, bytes(8), 192), (0x399, bytes(8), 0), (0x239, bytes(8), 129)])], path)
  assert last_status(path) == "CAN 0/6 rejected 659"
