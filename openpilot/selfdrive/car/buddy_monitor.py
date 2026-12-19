"""Last Pre-AP Buddy CAN feedback window. No vehicle position or raw data is stored."""
import os
from pathlib import Path
import time

STATUS = Path("/dev/shm/bogpilot_buddy_status")
ADDRESSES = (0x399, 0x389, 0x659, 0x239, 0x3A9, 0x309)


class BuddyMonitor:
  def __init__(self):
    self.start = time.monotonic()
    self.sent = set()
    self.rejected = set()
    self.items = set()
    self.lateral_seen = False
    self.active_sent = set()
    self.active_rejected = set()

  def update(self, can_list, path=STATUS, *, lateral=False):
    # Keep evidence for this card session across idle windows. A lateral
    # request can be suppressed by the controller before reaching Panda.
    self.lateral_seen |= lateral
    for _, msgs in can_list:
      for addr, data, src in msgs:
        if src not in (0x80, 0xC0) or addr not in ADDRESSES or len(data) != 8:
          continue
        if lateral and ((addr == 0x399 and data[0] == 5) or
                        (addr == 0x389 and data[4] == 0x26) or
                        (addr == 0x659 and data[0] == 0x85)):
          (self.active_rejected if src == 0xC0 else self.active_sent).add(addr)
        if src == 0xC0:
          self.rejected.add(addr)
          continue
        self.sent.add(addr)
        if addr == 0x239 and data[0] & 3:
          self.items.add("lanes")
        if addr == 0x309 and data[0] == 16:
          self.items.add("lead")
        if addr == 0x399 and data[0] == 5:
          self.items.add("AP")
    now = time.monotonic()
    if now - self.start < 3:
      return
    result = f"CAN {len(self.sent)}/6"
    if self.rejected:
      result += " rejected " + " ".join(f"{a:X}" for a in sorted(self.rejected))
    else:
      result += " " + (" ".join(sorted(self.items)) or "no objects")
    if self.lateral_seen:
      result += " | LAT " + (" ".join(f"{a:X}" for a in sorted(self.active_sent)) or "none")
      if self.active_rejected:
        result += " rejected " + " ".join(f"{a:X}" for a in sorted(self.active_rejected))
    try:
      tmp = path.with_suffix(f".{os.getpid()}.tmp")
      tmp.write_text(result, encoding="ascii")
      tmp.replace(path)
    except OSError:
      pass
    self.start = now
    self.sent.clear()
    self.rejected.clear()
    self.items.clear()


def last_status(path=STATUS):
  try:
    text = path.read_text(encoding="ascii").strip()
    return text if time.time() - path.stat().st_mtime < 10 else "Last: " + text
  except (OSError, UnicodeError):
    return "No sample yet"
