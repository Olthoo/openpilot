"""Pre-AP MCU1 speed sign only. No simulated engagement or steering command."""


def buddy_status(limit: int, counter: int) -> bytes:
  # 0x399 uses 5 km/h or mph per step. Clear unknown and unrepresentable signs.
  raw = limit // 5 if 0 < limit < 150 and limit % 5 == 0 else 0
  data = bytes((0, raw, raw, 0, 0, int(raw > 0), (counter & 15) << 4))
  return data + bytes(((0x99 + 3 + sum(data)) & 255,))
