# ESP32-S3 notes for timestamps-unchained / libopenrtt

[English](README.md) | [日本語](README.ja.md)

> **Sync note:** `README.ja.md` is the Japanese translation of this document. When either version is revised, revise the other to match.

Fork-side experiments checking whether the ESP32-C3 Wi-Fi MAC timestamp
mechanism described by [tum-itsec/timestamps-unchained](https://github.com/tum-itsec/timestamps-unchained)
also works on **ESP32-S3** with **ESP-IDF v6.1.1**.

This is experimental probe code, not a finished ranging library. Measurements
were taken on real hardware (ESP32-S3, 16 MB flash / 8 MB octal PSRAM, USB
Serial/JTAG console).

## Results so far

### What works

- **RX timestamps**: `wDevCtrl->recv_info` offsets and the conversion
  (1 count = 1.5625 ns, 640 MHz MAC counter) are identical to ESP32-C3.
  Verified on hardware: RX timestamps are monotonic and nominal 10 s
  differences measured 10.000617 s / 10.001713 s, with plausible RSSI/length.
- **Blob comparison**: in the IDF v6.1.1 `libpp.a` for esp32s3,
  `hal_mac_ftm_get_t3`, `wDev_record_ftm_data_local` and
  `lmac_record_txtime` use the same register addresses
  (`0x60034338/0x6003433c/0x60034340`), the same `recv_info` offsets
  (+36/+40 for t3), the same constants (x640, -0x3400, x8) and the same
  `ets_delay_us(50)` as esp32c3. Hook table positions (RX `0x1f4`,
  TX `0x178`, table size `0x310`) are also identical. The v6.2-beta1 /
  `release/v6.2` wifi-lib relevant functions were byte-identical to v6.1.1
  when checked (may change before GA).
- **TX-side time**: reading the counter from the official raw-TX-done
  callback (`esp_wifi_register_80211_tx_cb`) gives a value on the same time
  axis as RX timestamps, advancing ~1 s per second.

### What does not work as-is

- **The TX-complete table hook never fires.** Replacing
  `pp_wdev_funcs[0x178/4]` had no effect. Disassembly of the v6.1.1 blob
  shows `ppTask` calls `lmacProcessTxComplete` **directly**, not through
  `pp_wdev_funcs`. The esp32c3 blob in v6.1.1 does the same, so this looks
  like an IDF-version difference rather than a chip difference (upstream
  analysis was against IDF 5.4-dev). This matches the ESP32-C6 port in
  upstream issue #1, which patches direct `jal` call sites with trampolines.
  Here the official `esp_wifi_register_80211_tx_cb` callback was used as a
  substitute. Caveat: that value is the counter at callback time, not a
  latched departure timestamp, so callback delay becomes ranging error.

### AP round-trip attempt (negative result)

Probe-request to probe-response round trips against nearby APs: two older
APs did not answer directed probes; a phone tethering AP did, with round
trips of min ~86 us / median ~98 us (few samples). Moving the phone ~4 m
away and back produced no visible change in minimum round-trip time
(median of per-second minima ~35.8 ms in a rate-limited serial probe),
while RSSI clearly reflected the move (-51 -> -84 -> -45.5 dBm). Measured
time is dominated by driver queueing and AP response scheduling; the ~27 ns
propagation change for 4 m is buried. Dongle-to-dongle timestamp exchange
looks like the right direction.

### Improvements based on upstream issues #1/#2/#3

- Issue #2 (t3/t4): TX slot registers are the proper latched values. In the
  S3 blob, `lmac_record_txtime` reads slot k at `0x60034338 - 76*k`
  (+0/+4/+8), decodes t1 as `((80*TOD_CYC + ((TOD_DEC&0x7f) - 640)) << 3)`
  ticks and t4 (ACK arrival) from TOA as in #2 (ack_tsf/ack_cyc/ack_dec,
  -13312 ticks); `hal_mac_ftm_get_t3` decodes t3 from `recv_info+36/+40`
  as `((80*cyc + ((dec&0x7f) - 640)) << 3)` ticks.
  `examples/tx_slot` snapshots all 16 slots before/after a directed probe
  and reports slot t1, t4-t1 and t3-t2. First hardware run (v10) found no changed slot in 2301 sends: the ~50 ms driver queue delay meant slots were read before the current frame left the queue, after an ACK belonging to the previous cycle. A v11 probe with a 140 ms polling window then found the changed slot (k0) in all 662 sends against a phone tethering AP, and offline decoding of the raw diagnostic values gives t4-t1 of 838.9-840.1 us whenever an ACK was received (negative otherwise, consistent with TOA being valid only on ACK reception). However the on-device slot statistics stayed at n=0 for reasons not yet identified, so a v12 probe added manual statistics and reject counters, which exposed the cause: `(dec&0x7f)-640` was computed in uint32 and wrapped around, inflating t1 by about 53.7 s (slot_dt about 53.8 s, d41 about -53.68 s, all rejected). Offline decoding in signed arithmetic had been correct. A v13 probe casts to int32 before subtracting (t1 and t3 paths) and prints decoded t1/t4/d41 in us in the diagnostic line. On hardware (82 s, 587 sends, phone tethering AP, near -> far -> near), slot k0 was found in all sends and d41_ack collected n=427 samples: min 838.7 us, weighted mean 839.340 us, max 840.4 us. RSSI clearly showed the move (10 s block medians -37 -> -80.5 -> -41 dBm), but d41_ack did not track distance: weighted means were 839.202 us (initial near, n=64), 839.362 us (far, n=161) and 839.357 us (returned near, n=131), so the +160 ns near-to-far shift did not reverse on return. Per-second correlation between RSSI and d41_ack mean was weak (r=-0.19). The spread is far larger than the signal: per-second range median 1.1 us is about 165 m round-trip equivalent and the full 1.7 us range about 255 m, versus about 27 ns expected for a 4 m move. Latched t1/t4 acquisition works; AP-side ACK timing variation still dominates, so distance is not visible against this AP.
- Issue #1 (C6 port): direct-call trampoline approach and per-chip
  calibration constant (`0x1b3` C3 vs `0x2c9` C6) noted; S3 calibration
  still unverified.
- Issue #3: `--wrap` and `ieee80211_freedom_inside_cb` / `ic_register_tx_cb`
  noted as alternative TX-complete hooks.

## Examples

- `examples/rx_minimal` - minimal RX timestamp proof (promiscuous ch1,
  dummy SSID, no association). Start here.
- `examples/ap_rtt` - serial probe-request RTT against the strongest AP
  (SSID held in RAM only, never printed). Source of the negative result.
- `examples/tx_slot` - TX slot TOD/TOA + t3 probe based on issue #2.
  v10 found no changed slot (queue-delay timing); v11 found k0 in all sends with stable offline t4-t1; v12 exposed a uint32 wraparound in the t1/t3 decode; v13 fixes the cast and collects stable d41_ack (838.7-840.4 us), but its spread still hides a 4 m move.
- `examples/dongle_twr` - dongle-to-dongle SS-TWR timestamp exchange
  (probe v21, hardware-verified). Same firmware on both dongles, no AP
  or tethering: fixed channel (default 1), promiscuous raw data frames,
  all broadcast. Default role is responder; BOOT short press toggles
  role, double-click cycles TX rate (1M_L/11M_S/54M), long press cycles
  TX power (7/13/20 dBm). Serial commands need no Enter: `m` measure,
  `s`/`r` responder, `p` cycle power, `1`/`2`/`3` power, `t` cycle
  rate, `b` reset baseline, `h` help, `c<NN>` channel. Status is shown
  on the ST7735 display (80x160) if present. POLL/RESP/REPORT exchange
  latched t1..t4, ToF = ((t4-t1)-(t3-t2))/2, so responder queue delay
  cancels. Summary every 100 accepted samples: median/mean/trimmed
  mean/sd/p10/p90/mean RSSI.

### Dongle-to-dongle SS-TWR results (hardware, weak chip antenna)

Two ESP32-S3 dongles with small chip antennas, line of sight indoors:

- 3 m, 20 dBm, 1M: ToF median 137.730 us, sd 270 ns, RSSI mean -84.8 dBm.
- 3 m, 13 dBm, 1M: ToF median 137.78-137.83 us, sd 210-262 ns,
  RSSI mean -86.2 dBm. Essentially the same as 20 dBm.
- 3 m, 7 dBm (responder): link almost dead (a few frames in 641 polls).
  TX power setting does apply to raw frames.
- 3 m, 13 dBm, 11M: link almost dead (25 frames, no samples).
- 1 m, 13 dBm, 11M: ToF median 65.57 us, sd 238-242 ns, RSSI -82.6 dBm.
- 1 m, 13 dBm, 54M: link almost dead.
- Earlier 1M distance series (13 dBm): RSSI about -75 dBm at 0.6 m,
  -83 at 1 m, -87 at 2 m, -85 at 3 m; ToF median stayed ~137.4-137.6 us.

Conclusion: jitter sd ~240 ns does not shrink with TX power (13-20 dBm),
rate (1M/11M) or distance (1-3 m). The distance signal is 3.3 ns per
metre, far below the standard error of a 100-sample mean (~24 ns,
about 7 m). RSSI reflects distance more clearly than ToF here. The
bottleneck is the antenna; TX power is already at the 20 dBm cap.
Timestamps themselves work, so proximity/presence proof is plausible,
but metre-level ranging is not possible with these dongles. An
external-antenna variant is the obvious next candidate.

Each example bundles `components/libopenrtt` (upstream, MIT, see its
LICENSE) so it builds standalone.

## Build

Requires ESP-IDF v6.1.1 (other versions untested except blob comparison
above). Defaults assume 16 MB flash, octal PSRAM 80 MHz, USB Serial/JTAG
console; adjust `sdkconfig.defaults` for your board.

```sh
cd examples/rx_minimal
idf.py set-target esp32s3
idf.py build
idf.py -p <PORT> flash monitor
```

If you distribute a merged binary, state the flash offset explicitly
(merged = flash at `0x0`, then verify); app-only binaries go at `0x10000`.
Confusing the two bricks the boot chain until reflash.

## The dongle used

![GNPE Pocket-Dongle-S3](https://qiita-image-store.s3.ap-northeast-1.amazonaws.com/0/4527038/165b21e6-50cc-4498-a51d-76c6cbe489ef.jpeg)

The board is a GNPE Pocket-Dongle-S3 (ESP32-S3, 16 MB flash / 8 MB PSRAM,
0.96-inch 80x160 display). The small red chip at the tip of the board is the
antenna, and it is weak: that is what limited the ranging results above.
A variant with an external antenna connector would suit ranging better.
It runs from a mobile battery, shows status on its display, and is cheap.

Buy it here!! (affiliate link):
<https://s.click.aliexpress.com/e/_c4Vwa4Jj>
(recommended variant: With-Case No-SD; if sold out:
<https://s.click.aliexpress.com/e/_c3AyCzHL>)

## Disclosure

This investigation, the probe firmware and this README were produced with
substantial assistance from an AI agent (Muse, by Meta), with all
measurements taken on real hardware by the author, following the disclosure
style of the C6 port in upstream issue #1.

Radio use was limited to ordinary Wi-Fi frames on the author's own
equipment in a lab setting. Use at your own responsibility and check your
local rules.

## License

MIT. The bundled `libopenrtt` component is by the TUM Chair for IT Security
under MIT (see `components/libopenrtt/LICENSE` in each example). Probe code
in `examples/*/main` is also MIT; see `LICENSE`.

Document version: Ver 1.07
