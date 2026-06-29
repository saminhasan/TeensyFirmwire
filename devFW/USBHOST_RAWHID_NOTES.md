# USBHost_t36 RawHID — 3-Device 1KHz System

## What this is

Teensy 4.1 as USB host talking to 3× Teensy 4.1 as USB devices at 1KHz.
Host sends 64-byte RawHID packet to each device, devices process and reply.
Round-trip latency: ~246–371µs (well within 1ms budget).

---

## Files

| File | Role |
|---|---|
| `src/main.cpp` | Host firmware — runs on the Teensy connected to PC |
| `device_test/device_test.ino` | Device firmware — flash to each of the 3 device Teensies (Arduino IDE) |
| `device_test/device_test.cpp` | Same device firmware, PlatformIO-compatible |
| `platformio.ini` | Build envs: `teensy41_host`, `device0`, `device1`, `device2` |

---

## Packet Layout (64 bytes, both directions)

```
[0]     0xAA        START
[1]     seq         rolling uint8, increments each host tick
[2]     msgid       0x01 = host→device command, 0x81 = device→host reply
[3]     dev_id      host sends target channel (0/1/2), device echoes DEVICE_ID
[4-7]   uint32_t    payload (host sends tick count, device echoes it back)
[8]     CRC         XOR of bytes [1..7]
[9]     0x55        END
[10-63] 0x00        zero padding
```

CRC is XOR of bytes [1] through [7] inclusive.

---

## Architecture

### Timing
- `IntervalTimer` fires at 1KHz, sets `tick_flag = true`
- ISR does nothing else — no USB work in interrupt context
- `loop()` checks flag, calls `sendAll()`, then `processRx()`
- `myusb.Task()` must run every loop iteration

### USB Object Setup
```cpp
USBHost myusb;
USBHub  hub1(myusb);

// 6 parsers: each Teensy USB_RAWHID device has 2 HID interfaces
// Interface 0 = RawHID (usage 0xFFAB0200)
// Interface 1 = SerEmu (usage 0xFFC90002) — HID serial emulator, always present
USBHIDParser hid1..hid6(myusb);

// fixed_usage ensures RawHIDControllers only claim RawHID collections, not SerEmu
RawHIDController rawhid0..rawhid2(myusb, 0xFFAB0200);
```

### RX Callbacks
- Fire from EHCI interrupt context
- Do `memcpy + flag` only — no processing
- `processRx()` in `loop()` snapshots with `noInterrupts()` and computes stats

---

## Bugs Found and Fixed

### Bug 1 — Pipe pool exhaustion (red herring, then ruled out)
**Symptom:** `tx=FAIL` for device 1.
**Initial theory:** Only 12 Pipe_t in default pool, 11 needed permanently + transient during
enumeration = potential exhaustion.
**Fix attempted:** Added `extra_pipes[4]` and `extra_transfers[8]` via `USBHost::contribute_Pipes()`.
**Result:** Still failed. Pool wasn't the issue (5 pipes remained free after all devices connected).

### Bug 2 — SerEmu interface poisoning RawHIDController (REAL BUG)
**Root cause:**
Each Teensy `USB_RAWHID` device exposes **two** HID interfaces:
- Interface 0: RawHID, usage page `0xFFAB`, usage `0x0200`
- Interface 1: SerEmu (serial-over-HID), usage page `0xFFC9`, usage `0x0002`

With only 3 `USBHIDParser` instances for 6 HID interfaces, parsers distributed as:
```
hid1 → device A, RawHID   ← rawhid0 binds ✓
hid2 → device A, SerEmu   ← rawhid1 binds ✗  (wrong interface!)
hid3 → device B, RawHID   ← rawhid2 binds
       device B SerEmu     → unclaimed (no parser left)
       device C both       → unclaimed
```

`rawhid1` bound to a SerEmu parser. SerEmu OUT endpoint max packet = 32 bytes.
Host blasted 64-byte packets to SerEmu at 1KHz. Device never drained the SerEmu buffer.
Device NAK'd. EHCI stalled retrying. `_tx_state` bits got stuck. `sendPacket()` returned false.

**Fix:**
1. **6 USBHIDParsers** — one per HID interface per device (2 per Teensy × 3 Teensies)
2. **`fixed_usage = 0xFFAB0200`** on all `RawHIDController` instances — causes
   `claim_collection()` to reject SerEmu collections (usage mismatch), so only
   true RawHID collections get claimed

SerEmu parsers (hid4/5/6) end up active but with no `RawHIDController` bound to them.
They idle, polling SerEmu IN endpoints, discarding data. Harmless.

---

## Key USBHost_t36 Facts Discovered

- `USBHIDParser::claim()` checks `bInterfaceClass == 3` (HID) — SerEmu passes this
- `RawHIDController::claim_collection()` without `fixed_usage` only checks VID/PID —
  both RawHID and SerEmu share VID=0x16C0, PID=0x0486, so SerEmu passes without the usage filter
- `sendPacket()` returns false when `_tx_state == _tx_mask` (all TX buffers stalled)
- `USBHost::countFree()` is public — useful for diagnosing pool exhaustion
- `USBHost::contribute_Pipes/Transfers()` is public — can add pool resources from `setup()`
- Each `USBHIDParser` auto-contributes its own `Pipe_t[3]` and `Transfer_t[5]` on construction
- Callbacks fire from EHCI interrupt context — keep them minimal

---

## Hardware Setup

```
PC ──USB──► Host Teensy 4.1  (USB device port = Serial debug, USB_SERIAL)
            Host Teensy 4.1  (USB host port, 5-pin header)
                └──► USB 2.0 HS Hub (must be High Speed with TT)
                        ├──► Device Teensy 0  (USB_RAWHID, DEVICE_ID=0)
                        ├──► Device Teensy 1  (USB_RAWHID, DEVICE_ID=1)
                        └──► Device Teensy 2  (USB_RAWHID, DEVICE_ID=2)
```

Hub **must** be USB 2.0 High Speed. At Full Speed, interrupt endpoint polling interval
is 1ms minimum — three devices at 1KHz would not fit.
At High Speed, `bInterval=1` = 125µs polling — plenty of headroom.

---

## RTT Profile (observed, steady state)

```
dev0: min/avg/max = 343/370/371 µs
dev1: min/avg/max = 246/246/246 µs
dev2: min/avg/max = 246/246/246 µs
```

246µs and 371µs differ by exactly 125µs (one USB microframe).
Two devices share the same microframe slot — no data loss, just slightly suboptimal scheduling.
All 1000/1000 packets delivered at 1KHz.

---

## What's Next (not yet implemented)

- [ ] Replace test payload with real application data
- [ ] Device identity: currently mapped by enumeration order (hub port order).
      If physical mapping matters, need deterministic ID (serial number or compile-time DEVICE_ID echo)
- [ ] Disconnect/reconnect handling
- [ ] Missed-reply timeout and stale data detection
- [ ] Master report aggregation logic (combine all 3 replies into output)
- [ ] Strip diagnostic code (`send_ok`, `countFree`, pool prints) for production
