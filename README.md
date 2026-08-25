# ESP32 AM Modulator — Dual-Channel INT32-LUT-NCO with 8-bit Parallel DAC

A real-time, dual-carrier AM transmitter running entirely on an ESP32, driven
by network-streamed PCM audio. Two independent NCOs are generated in software
and amplitude-modulated in real time, then pushed out through an 8-bit
parallel bus at up to 4 MSPS via the I2S0 peripheral in "LCD mode".

No off-the-shelf DAC chip, no external MCU for signal generation — just the
ESP32's I2S DMA engine, a resistor ladder, and a low-pass filter.

## Features

- **2 independent AM carriers**, each with its own frequency and PCM audio feed
- **32-bit phase accumulator / 12-bit Q15 sine LUT** NCOs — pure integer math, no floating point in the hot path
- **8-bit parallel DAC output** at 4 MSPS via I2S0 DMA (no CPU bit-banging during output)
- **Continuous real-time refill**: a dedicated Core 1 task recomputes DMA segments as they complete, driven by I2S EOF interrupts
- **Raw lwIP UDP** (no BSD sockets) for minimal overhead on the audio and control paths
- **Runtime frequency control** over UDP, no reflash needed to retune
- Designed to be fed by `ffmpeg` for bandwidth-limited, real-time PCM streaming

![main1](https://github.com/radiolab81/ESP32_AMTX/blob/main/www/system_architecture_dataflow.png)

## How it works

```
ffmpeg (PCM, u8, 25 kHz)  ---UDP:1234--->  Core 0 (Wi-Fi/lwIP)  ---ring buffer--->  Core 1
ffmpeg (PCM, u8, 25 kHz)  ---UDP:1235--->  Core 0 (Wi-Fi/lwIP)  ---ring buffer--->  Core 1 (2x NCO + AM mix)
netcat (freq0:freq1)      ---UDP:5000--->  Core 0 (Wi-Fi/lwIP)  ---phase_inc----->  Core 1
                                                                                        |
                                                                                        v
                                                                          I2S0 DMA ring (4 segments,
                                                                          250 us each, EOF-interrupt
                                                                          driven continuous refill)
                                                                                        |
                                                                                        v
                                                                    8-bit parallel bus @ 4 MSPS
                                                                                        |
                                                                                        v
                                                              External R-2R ladder DAC -> LPF -> antenna
```

**Core 0** handles Wi-Fi and all three UDP listeners (raw lwIP, no socket
layer) and only ever touches the PCM ring buffers and the NCO frequency
words — it never touches the DMA buffers directly.

**Core 1** is dedicated, near-100%, to the real-time DSP loop: it is
notified by the I2S0 `OUT_EOF` interrupt whenever a DMA segment has finished
playing, and immediately recomputes exactly that segment with fresh samples
(NCO carrier generation + AM modulation against the two PCM ring buffers).
Because a segment is only ever touched by the DMA engine while it plays and
by the fill task while it's idle, no locking is needed between the two.

The actual DAC output is **100% hardware-driven** — I2S0 emits one 8-bit
byte per bus cycle on 8 GPIOs plus a clock line, with zero CPU involvement
during output itself. Core 1's only job is to keep the ring fed in time.

## Hardware

### GPIO pinout (I2S0 parallel / "LCD mode")

| Signal | GPIO | Role |
|---|---|---|
| D0 (LSB) | GPIO4  | DAC bit 0 |
| D1 | GPIO16 | DAC bit 1 |
| D2 | GPIO17 | DAC bit 2 |
| D3 | GPIO18 | DAC bit 3 |
| D4 | GPIO19 | DAC bit 4 |
| D5 | GPIO21 | DAC bit 5 |
| D6 | GPIO22 | DAC bit 6 |
| D7 (MSB) | GPIO23 | DAC bit 7 |
| PCLK | GPIO25 | Sample clock (optional external latch) |

Data changes are valid on the PCLK edge; an external R-2R ladder does not
strictly need to latch on PCLK (a resistor network responds continuously),
but if you add a discrete latch/buffer stage in front of the ladder, clock
it from GPIO25.

### DAC: external R-2R resistor ladder

The firmware drives a raw 8-bit parallel value on D0..D7 — the actual
digital-to-analog conversion happens in an **external R-2R resistor ladder**
you build yourself (this project does not use a dedicated DAC IC).

- Typical values: `R = 10 kΩ`, `2R = 20 kΩ` (adjust to taste/output impedance)
- MSB (D7/GPIO23) ties to the ladder's most significant tap, LSB (D0/GPIO4)
  to the least significant, per the standard R-2R topology
- Verify your ladder wiring against a standard R-2R DAC reference schematic
  before building — getting the R/2R placement wrong silently produces a
  non-monotonic or badly scaled output
- Follow the ladder's summing node with a low-pass filter (RC or LC) to
  remove the 4 MHz sampling image and out-of-band harmonics before feeding
  an antenna or further RF stages
- Output level and headroom are tunable in firmware via `MOD_GAIN_Q15` and
  `DAC_DIVISOR` — check actual output swing on a scope before connecting to
  sensitive downstream equipment

![dac](https://github.com/radiolab81/ESP32_AMTX/blob/main/www/dac_wiring_schematic.png)

## Firmware architecture

### Signal chain (per output sample, 4,000,000×/s)

1. Two 32-bit phase accumulators are advanced by their `phase_inc` (set via
   UDP port 5000).
2. Each phase indexes a 4096-entry, Q15, 12-bit sine LUT to get the carrier
   value.
3. PCM audio is pulled from the per-channel ring buffer through a
   **rate-converting accumulator** (`pcm_pull`) that holds each 25 kHz PCM
   byte for exactly `FS_HZ / AUDIO_SAMPLE_RATE` output ticks (zero-order
   hold) — this is what keeps the 4 MHz output loop in sync with the much
   slower network audio rate.
4. Carrier and audio are combined per channel:
   `modulated = ((CARRIER_BASE_Q15 + audio * MOD_GAIN_Q15) * carrier) >> 15`
5. Both channels are summed and scaled to 8-bit signed via a **fixed-point
   reciprocal multiply** (`(mix * DAC_DIV_RECIP) >> DAC_DIV_SHIFT`) instead
   of an integer division — the Xtensa LX6 core has no hardware 64x64
   multiplier and only a slow integer divider, so both were eliminated from
   the hot path to keep the loop inside its ~60-cycle-per-sample budget at
   240 MHz / 4 MSPS.
6. The result is written into the DMA segment as an unsigned byte (center
   = 128), in the low byte of a 16-bit sample slot (the high byte is
   zero-padding required by I2S0's 16-bit FIFO channel mode).

### UDP protocol

| Port | Direction | Format | Purpose |
|---|---|---|---|
| 1234 | in | raw 8-bit unsigned PCM, mono, 25 kHz | Audio for NCO 0 |
| 1235 | in | raw 8-bit unsigned PCM, mono, 25 kHz | Audio for NCO 1 |
| 5000 | in | ASCII text `"freq0:freq1"`, e.g. `"603000:828000"` | Set both carrier frequencies (Hz) |

### Key tunables (in firmware)

| Constant | Meaning |
|---|---|
| `FS_HZ` | Output sample rate (default 4,000,000) |
| `AUDIO_SAMPLE_RATE` | Expected PCM input rate (default 25,000) |
| `NUM_DESC` / `SAMPLES_PER_DESC` | DMA ring segmentation (default 4 x 1000 samples = 250 us/segment) |
| `AUDIO_RING_SIZE` | Per-channel PCM ring buffer size in bytes |
| `PREBUFFER_SAMPLES` | PCM samples buffered before streaming starts |
| `UNDERRUN_LIMIT` | PCM samples of silence tolerated before falling back to sync mode |
| `MOD_GAIN_Q15` | Modulation depth scaling — calibrate on a scope/SDR |
| `DAC_DIVISOR` / `DAC_DIV_RECIP` | Output level scaling — calibrate on a scope/SDR |

## Building and flashing

Requires ESP-IDF (tested against ESP-IDF 6.1).

```bash
idf.py set-target esp32
idf.py menuconfig
```

In `menuconfig`, set:

- `Component config -> ESP System Settings -> CPU frequency` -> **240 MHz**
  (mandatory — the real-time DSP loop does not have cycle budget at lower clocks)
- `Compiler options -> Optimization Level` -> **Optimize for performance (-O2)**
  (a debug build will not keep up with the 4 MSPS real-time loop)
- `Component config -> ESP System Settings -> Watchdog Settings` -> uncheck
  **"Watch CPU1 Idle Task"** (`CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU1=n`),
  or rely on the in-code `esp_task_wdt_delete()` call for the Core 1 idle
  task — Core 1 is intentionally kept near 100% busy by the DSP loop, so its
  idle task cannot feed the watchdog in time otherwise.

Then edit `WIFI_SSID` / `WIFI_PASS` at the top of the source file, and:

```bash
idf.py build flash monitor
```

## Usage

### 1. Set carrier frequencies

```bash
echo -n "603000:828000" | nc -u -w1 <ESP32-IP> 5000
```

### 2. Stream audio to each channel

Audio must be **bandwidth-limited before transmission** — AM has no
inherent audio bandwidth limiting, so feed it clean, pre-filtered PCM:

```bash
ffmpeg -re -i <source> \
  -af "lowpass=f=4500,volume=0.8,acompressor=threshold=-10dB:ratio=4" \
  -f u8 -ar 25000 -ac 1 udp://<ESP32-IP>:1234
```

Repeat with a different source and `:1235` for the second channel.

> **Quote the `-af` filter chain.** Unquoted, the shell splits it on commas
> and spaces, silently corrupting the filter graph.

### 3. Monitor

The firmware logs per-channel telemetry once per second over the serial
console: streaming state, ring buffer fill level, last raw audio sample,
received packet/byte counters, and the last computed mix value — useful for
diagnosing network or timing issues without needing a scope.

## Known limitations / tuning notes

- PCM is held via zero-order hold between samples (no interpolation), which
  introduces some aliasing above the 12.5 kHz Nyquist point of the 25 kHz
  audio feed. Irrelevant in practice given the pre-transmission low-pass
  filtering typical for AM broadcast bandwidth.
- Steady-state ring buffer occupancy settles at a few thousand bytes
  (roughly 100-160 ms of latency at 25 kHz) — normal, not a bug, and can be
  reduced by shrinking `AUDIO_RING_SIZE` at the cost of less tolerance for
  Wi-Fi jitter.
- `NUM_CH` is currently fixed at 2. Extending to more channels requires
  re-checking the fixed-point arithmetic overflow margins in `fill_segment`
  (documented inline in the source).
