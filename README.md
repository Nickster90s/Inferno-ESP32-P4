# AoIP → 8-channel DAC on an ESP32-P4

A native AoIP **receiver** for the Waveshare ESP32-P4-ETH, playing out to the
PCM1690 breakout (`../../stm32/pcm1690/pcm1690-breakout`) over one-wire I2S
TDM. It shows up in AoIP Controller as an 8-channel receive-only device, locks
to the network's PTPv1 leader, requests unicast flows from real transmitters,
and disciplines its conversion clock to the network.

**Board:** Waveshare ESP32-P4-ETH (ESP32-P4, IP101 PHY, 100 Mbit/s, CH343 USB-UART)
**DAC:** PCM1690 breakout, 24-bit, 8 line outputs on 4 × 3.5 mm jacks
**Rate:** 48 or 96 kHz, chosen in the controller (see [Sample rates](#sample-rates-48-and-96-khz-chosen-in-the-controller))
**Toolchain:** ESP-IDF v5.5.6 (`~/esp/esp-idf-v5.5.6`; v5.5.0 cannot build for v3.x chips)

## Status: working end to end

Verified on the bench from 2026-09-24 to 2026-10-06, with a RedNet AM2 as PTP
leader and three transmitters: a virtual soundcard (DVS) on a Mac, Inferno on
Linux, and the FPGA N-Series transmitter:

| | |
|---|---|
| discovery | appears in AoIP Controller with name, model, IP, 8 RX channels |
| clock | PTPv1 locked, Sync **green about 20 s after power-on**; no lock drops over 10 min with offset jumps on the network |
| subscription | patch goes **green**; restored from flash after a reboot; re-established when the transmitter reboots onto a new link-local address |
| meters | per-channel signal levels shown in the controller |
| patching | adding or removing a channel causes **0 underruns** on channels already playing |
| audio | DVS, Inferno and an FPGA transmitter → P4 → PCM1690 → jack; output volume −60 to +4 dB and mute |
| web page | status, volume, firmware update from the update server or a file, back to the previous version ([Web page](#web-page-and-firmware-update)) |
| sample rate | 48 / 96 kHz selected in the controller; 96 kHz: 0 I2S underruns, 0 playout steps over 5 min |
| latency | device setting 2 ms (no "custom" warning); receive flow and measured latency reported; the DMA plays the ring, clean down to 1.75 ms from a DVS |
| long run | see [Measured](#measured); transmit survives past the old ~68 min failure (seen up for 1.8 h) |

Open issues are listed under [Known issues](#known-issues).

## Thanks to Inferno

**This project would not exist without [Inferno](https://github.com/teodly/inferno)**
by Teo ([teodly](https://github.com/teodly), also on
[GitLab](https://gitlab.com/lumifaza/inferno)), the open-source AoIP
implementation for Linux. Almost everything a device has to say on this network
was learned from reading it:

- the request/response framing and the flow-control protocol: how to request a
  flow, and the keepalive that keeps it alive
- the ARC opcodes and reply layouts: channel counts, device names, receive
  channels, subscriptions
- the CMC device advertisement, the info multicasts and the heartbeat
- the mDNS records a device has to publish, and the channel-change event that
  lets a patch turn green

Years of careful reverse-engineering are collected in that codebase and
generously published in the open. Inferno was used here as a specification, to
read and learn from; the firmware in this repository is an independent
implementation for a microcontroller. **A huge thank you to Teo and everyone who
contributed to Inferno.**

## Legal

Not affiliated with, authorized by or approved by any AoIP protocol vendor. The
protocol is undocumented; everything here comes from public reverse-engineering
work and from captures on this bench. `inferno` is used only as a
**specification to read**; no code from it is copied. Bench and research use.

---

## Wiring

The breakout's J1 header, straight through except for the pin choice on the
ESP32 side. **No jumper between BCK and MCK is needed**: the firmware routes
the bit clock out a second time on GPIO20 (see [Clocking](#clocking)).

| J1 pin | DAC signal | ESP32-P4 |
|--:|---|---|
| 9 | MCK (SCKI) | GPIO20 — **the BCK signal, routed twice** |
| 5 | BCK | GPIO21 |
| 3 | LRCK | GPIO22 |
| 7 | DIN1 | GPIO23 — all 8 channels |
| 14 | CS / MS | GPIO24 |
| 13 | SCL / MC | GPIO25 |
| 12 | SDA / MD | GPIO26 |
| 11 | RST | GPIO27 |
| 2, 16 | +5 V | 5 V (the breakout makes its own 3.3 V) |
| 1, 4, 6, 8, 10, 15 | GND | GND |

Outputs: `CH1/CH2 → J5`, `CH3/CH4 → J6`, `CH5/CH6 → J7`, `CH7/CH8 → J8`
(odd = tip, even = ring). They are **line level** (~1.4 Vrms, ~150 Ω), not
headphone outputs.

Other pins: **GPIO19** selects the rate at boot (open = 48 kHz). **GPIO15**
drives the sync LED (GPIO → ~1 kΩ → LED → GND; `sync_led.c`): on = PTP locked
and the media clock disciplined, fast blink = leader heard but not locked yet,
slow blink = PTP locked but the media clock not yet disciplined, off = no
leader. The board's Ethernet uses 28–31, 34, 35, 49, 50, 52.

**GPIO24–27 are the P4's USB PHY pads.** `USB_SERIAL_JTAG.conf0.usb_pad_enable`
resets to 1, so the PHY owns them until it is switched off; `pcm1690.c` clears
it first. Without that, RST never reaches the DAC and its internal pull-down
holds it in reset.

## Build, flash, watch

```bash
. ~/esp/esp-idf-v5.5.6/export.sh
idf.py build                                  # ESP32-P4 v1.x chips
idf.py -p /dev/ttyACM0 flash
```

**Check the chip revision first.** Boards are now shipping with ESP32-P4
**v3.x** (the second DAC8 is v3.2), and v1.x and v3.x need different images:
the bootloader built for one refuses the other (esptool: "requires chip
revision in range [v0.1 - v1.99]"). esptool prints `Chip is ESP32-P4
(revision vX.Y)` when it connects. For v3.x:

```bash
V3='-B build-p4v3 -D SDKCONFIG=sdkconfig.p4v3 -D SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.defaults.p4v3'
idf.py $V3 build
idf.py $V3 -p /dev/ttyACM0 erase-flash flash   # erase once on a new board
```

A v3.x chip runs at 400 MHz (v1.x: 360). The web update keeps the two apart:
the firmware product is `dac8` (v1.x) or `dac8v3` (v3.x), and the DAC8 refuses
an image whose chip-revision range does not include its own chip ("firmware is
for another chip revision").

**Output order** is fixed in the firmware: `AP_OUTPUT_REVERSED` in
`main/app_config.h` (1 = receive channel 1 on DAC output 8 … channel 8 on
output 1; 0 = channel n on output n). Meters, the controller and the web page
keep the receive channel numbers.

Console is UART at 115200. On this board, **opening the serial port can reset
the chip** (the CH343's DTR/RTS drive EN and the boot strap), so read logs with
a tool that leaves those lines alone. For anything running, prefer the network
telemetry:

```bash
tools/stats.py 169.254.3.29            # one snapshot, key=value
tools/stats.py 169.254.3.29 watch 120  # follow, and report drift at the end
```

Subscriptions are stored in NVS and come back on their own after a reboot.

USB is needed once, for the first flash with two app slots (it also writes the
new partition table and bootloader); after that, updates go through the web
page. The NVS settings survive that first flash: `nvs` and `phy_init` kept
their offsets.

## Web page and firmware update

Open `http://n-series-dac8-XXXXXX.local/` (XXXXXX = the last three bytes of
the MAC; the same name as under the AVB firmware, and it does not change when
the device is renamed) or its address as Dante Controller shows it, from a
computer on the Dante network:

- **Status**: name, address, clock lock and offset, rate, latency, flows, late
  packets, what each output receives.
- **Output volume**: −60 to +4 dB in 1 dB steps for all 8 outputs, kept in
  NVS; **Mute**, not kept (after a power cycle there is sound again).
- **Firmware**: installed and latest version, **Install** (from the update
  server), install a `.fw` file by hand, and **Go back** to the previous one.
  Since 1.1.3 a choice **AoIP / AVB / Milan** picks which firmware the page
  asks the server for: on AVB it offers **Switch to AVB / Milan x.y**, the AVB
  DAC8 firmware (`../esp32p4-avb-rx`, product `avbdac8`/`avbdac8v3`), and the
  AVB firmware's page offers the way back the same way.

**The browser does the internet part.** The DAC8 has only its link-local Dante
address and no route out, but the computer showing the page usually has one
(Wi-Fi next to the Dante port). The page asks the update server
(`.secrets/update-url`, built in) for the latest version, the same server the
Mac app reports to; that request also records the DAC8 there (MAC, name,
version, rate, latency, volume, flows, uptime) on its **Devices** page. So a
DAC8 is seen only when someone opens its page; it cannot report on its own the
way the Mac app does daily. Without internet on that computer, the page still
works and says the server is not reachable.

**Signed images.** A `.fw` is the app image plus a 128-byte trailer with an
ECDSA P-256 signature (`tools/fwsign.py`). `web.c` writes the image to the app
slot that is not running, checks the signature against
`main/fw_sign_pub.pem` and the project name, and only then boots it. Anything
else is refused (tested: random data 400; wrong key, one flipped bit, no
signature 403) and the spare slot is wiped, so **Go back** can only boot
firmware that was verified. The private key is `.secrets/fw-sign-key.pem`,
not in git: **keep a copy**; without it no update can be made for boards
already in the field (they would need USB again).

**Trial and rollback.** A new image boots on trial and confirms itself after
60 s and one visit of the page after that (since 1.1.3; the page is the only
way back without USB, so an image whose page cannot be reached must not
stay). A reset before that (crash, power cut) makes the bootloader start the
previous image again (tested with a hard reset during the trial). An update
started during a trial confirms the running image first, since ESP-IDF will
not start an update from an unconfirmed one.

The update mutes the outputs (flash writes stop both cores' caches), takes ~8 s
for 750 KB, and the DAC8 is back with clock lock ~20 s later.

**Every software restart is a full system reset now.** `esp_restart()` on the
P4 resets only the CPUs (`rst:0xc`); the Ethernet DMA and the AXI bus keep
running. Interrupted mid-transfer, the next boot's RX DMA stayed in "fetching
descriptor" for good: no frame received, not cleared by an EMAC restart, a PHY
reset or esp_eth's own reset; only a power cycle helped (2 of 3 restarts from
the web page). `eth_ts_reboot()` stops both DMA directions, waits until idle,
then resets the whole system (`rst:0x3`); 9 of 9 restarts clean afterwards. The
controller's rate change and the RX-FIFO-hang reboot use it too.

### Making a release

```bash
echo 1.0.1 > version.txt
tools/release.sh "What changed, one or two lines."
```

That builds both chip variants, checks the version, signs, and writes
`N-Series-DAC8-<version>.fw` and `manifest.json` to `dist/dac8/` (v1.x chips)
and `dist/dac8v3/` (v3.x chips). Copy both folders to the server's
`data/firmware/` (QNAP: `/share/Container/N-Serie-AoIP-Server/data/firmware/`);
the next time a DAC8 page is opened it offers the update for its own chip. One-time setup:
`tools/fwsign.py keygen` (already done; the public key is in `main/`) and
`.secrets/update-url` with the server's address.

---

## Architecture

```
 network                  ESP32-P4                                      PCM1690
 --------  +------------------- core 1 --------------------+
 mDNS      |  mDNS · ARC 4440 · CMC 8800 · info 8700       |
 ARC/CMC ->|  info multicast + 1 Hz heartbeat · telemetry  |
 info      |  subscriber: resolve -> flow request          |
           +-----------------------+-----------------------+
                                   | binds flows
           +------------------- core 0 --------------------+
 audio     |  emac_rx: frame to a flow port is decoded     |
 14336+ -->|  here (aoip_rx) straight into the ring  ------+--> ring = the I2S
           |                                               |   DMA buffers,
 PTPv1  -->|  ptpv1 (HW stamps) -> servo -> rate ff        |   played in a loop
 319/320   |        mclk (10 Hz) <-- DMA position (TX ISR) |   -- TDM8 --> 8 ch
           +------------------------|----------------------+   BCK = SCKI
                              APLL trim (sigma-delta)
```

Three properties hold the design together:

- **The DMA plays the jitter buffer.** The ring *is* the I2S driver's DMA
  buffers, walked in a closed loop; packets are written straight to the slot
  where they play. No task copies audio, so nothing has a per-block deadline
  ([details](#the-dma-plays-the-jitter-buffer)).
- **Audio is decoded where it arrives.** A frame to a flow port is decoded in
  the EMAC receive task and never reaches lwIP or a socket
  ([details](#audio-decoded-in-the-emac-receive-task)).
- **One controller per buffer.** The media clock's phase loop is the only thing
  that acts on playout. The feed-forward term (below) is a rate, taken from
  the PTP servo, and never looks at the buffer.

### Transmit: one descriptor ring, two cores

**`CONFIG_ETH_TRANSMIT_MUTEX=y` is required** (`sdkconfig.defaults`). The PTP
task on core 0 sends Delay_Req with `esp_eth_transmit_ctrl_vargs()` to get a
hardware TX timestamp. lwIP transmits from its own thread on core 1. IDF
leaves the transmit mutex **off** by default, so without it both cores write
the EMAC's TX descriptor ring at the same time.

On the bench that failed slowly rather than at once. Each collision spoiled
one of the 10 TX descriptors, so the board lost sending capacity over about
70 minutes:

| since boot | symptom |
|---|---|
| minutes | stats replies slow (> 0.4 s) and about half time out; unicast ARP probes unanswered |
| ~0–41 min | 7 audio flow drops of ~3 s each (keepalives not getting out) |
| ~68 min | nothing can be sent: no ping, no heartbeat, flow requests fail in 1 ms, **audio gone**. Receive still works (PTP Sync keeps counting) |

With the mutex on, stats replies come back in ≤ 0.02 s with no timeouts, and
the keepalive counters (`rx_ka_sent`, `rx_ka_failed`) show 0 failures.

### Receive: timestamp only what PTP needs

IDF's PTP setup stamps only PTPv2-over-Ethernet frames, so PTPv1 needs its own
classifier setting. The first version set **`en_ts4all`** (timestamp every
frame, 1,600+ audio packets a second included). Under the bursts of a patch
change, the MAC's RX FIFO read controller then **hung while transferring a
frame's timestamp**:

| `EMACDEBUG` | healthy | dead |
|---|---|---|
| RX FIFO read controller | idle | stuck in "reading frame status / timestamp" |
| RX FIFO fill level | empty | **full** |

From then on every frame was dropped before the DMA. Receive was dead for good,
transmit still worked, and the DMA looked healthy ("waiting for packets", free
descriptors). No EMAC restart and no PHY reset recovered it.

`eth_ts.c` now stamps **only PTPv1 event messages over UDP/IPv4**
(`en_proc_ptp_ipv4_udp`, version-1 format, event messages, slave role): a few
frames a second. Measured afterwards: 18 subscribe/unsubscribe changes in a row
with 0 failed requests, correct status after every step, and PTP locked
throughout with `no_hw_ts = 0`.

Two related settings, both kept:

- **802.3x flow control is off.** With the MAC's hardware flow control, a
  receive stall keeps the switch paused, which turns a hiccup into a deadlock.
- **Receive watchdog** (`eth_ts.c`): if the link is up and no frame arrives for
  1 s (PTP alone brings ~8/s), it wakes IDF's `emac_rx` task and pokes the RX
  poll demand; then restarts the EMAC; then soft-resets the PHY. Counters:
  `eth_rx_kicks`, `eth_rx_restarts`, `eth_phy_resets`. It is a safety net, and
  it did **not** recover the timestamp hang; the fix above is what matters.

**The same hang came back at 96 kHz**, with only PTP frames stamped. A flow
start makes the transmitter burst at line rate and exhausts the RX
descriptors; a PTP Sync in the FIFO at that moment is a timestamped frame, and
the read controller hung on it exactly as before. IDF sets the DMA to *flush*
a frame that finds no descriptor; `eth_ts.c` now sets it to **hold** the frame
(`dis_flush_recv_frames`) until a descriptor is returned, and raises the RX
descriptors from 20 to 64. Six flow starts in a row afterwards: no hang. If
the signature (EMACDEBUG 0x340) ever appears again the watchdog reboots the
board (`eth_fifo_hang_reboots`), because only a MAC software reset clears it.

## Clocking

**SCKI = BCK = 256 fS = 12.288 MHz, format `FMTDA = 1000`** (24-bit high-speed
I2S TDM), eight 32-bit slots on DIN1. This is the configuration verified on
this breakout by `../../stm32/ESP32-P4/p4-uac-pcm1690`:

1. IDF's TDM driver forces `mclk_multiple >= 768 fS`, so the P4's own MCLK
   output can never be the 256/512 fS the PCM1690 accepts for TDM.
2. High-speed TDM wants SCKI = BCK = 256 fS, and the datasheet only asks for a
   frequency relationship between SCKI and BCK/LRCK, not a phase one (§7.4.3).
   So the bit clock is routed to the MCK pin too (`route_bck_to_scki()`).
3. SCKI needs a 40–60 % duty cycle (§6.8). `mclk_multiple = 1024` makes the
   BCK divider 4, which is even, so the duty cycle is exactly 50 %.

What this replaced: a second I2S port emitting a nominal 24.576 MHz "SCKI".
It measured 33 % duty (an odd divider), and the DAC stayed silent while audio
reached DIN1 at −5 dBFS.

### The media clock

The APLL is the conversion clock, and it is trimmed through its sigma-delta
fraction (`mclk_hw.c`). One LSB is ~1.55 ppm, so the fraction is dithered at
1 kHz to make the mean exact. Only the DSDM bytes that changed are written:
rewriting the whole APLL config from a 1 kHz ISR once ran the DAC 0.84 % slow
and cost a third of the incoming packets.

The trim is **feed-forward plus phase**:

- **Feed-forward**: the APLL and the PTP clock share one 40 MHz crystal, so the
  rate the PTP servo settles on *is* the crystal error (+41 ppm on this board).
  It is applied directly once PTP locks.
- **Phase loop**: a slewed PI on playout phase error, with anti-windup. It is
  **on by default** (console `a 0` disarms it). Feed-forward alone matches the
  rate, not the phase: disarmed, playout drifted 196 frames (2 ms) late in
  3.7 h, so a configured 1 ms was really 3 ms. Armed, the error stays at 0–9
  frames.
- **Step band**: the loop is clamped at 2000 ppb, which moves playout only
  0.2 frames/s at 96 kHz. An error beyond half the latency (48 frames at 1 ms)
  means silence, so playout is stepped once the error has stayed there for
  0.5 s; beyond 10 ms it steps at once. On the bench, lock losses left playout
  231 frames early with PTP locked: every packet late, ~20 min of silence
  before the old 10 ms band. Single-reading jumps (-53 then +55 frames, 0.1 s
  apart) are logged and ignored; their cause is still open.

## PTP

PTPv1, slave-only, hardware timestamps from the EMAC. IDF's PTP setup stamps
only PTPv2-over-Ethernet, so `eth_ts.c` sets `en_ts4all`, or no PTPv1 frame
would ever be stamped.

Acquisition is staged, each stage as early as it can run:

1. **Starts on link-up, not on IP.** Sync reception, stepping and the frequency
   estimate need no address. Link-local addressing takes ~10 s and used to
   delay all of it.
2. **Step** on the first Sync pair.
3. **Frequency estimate**: a least-squares slope of the raw `t2 − t1` over 4 s.
   The path delay is constant, so it drops out of the slope.
4. **Path delay**: Delay_Req at 4 Hz until known. The Leader answers by
   multicast and identifies us by clock ID, so no IP is needed. Samples taken
   before the frequency fix are discarded: they were biased by up to 7 µs.
5. **Phase snap**: one small step removes whatever phase built up meanwhile.
6. **Servo**: acquisition gains until locked, then locked gains. Those are
   stronger than the FPGA's settled-crystal tuning, because this board's
   crystal warms up after power-on and walks several ppm during the first
   minute.

On a step, the P term is dropped and the servo falls back to its rate estimate.
Keeping the saturated P term once deadlocked the servo at −200 ppm.

### Joining the PTP group (IGMP)

The EMAC's multicast filter admits 224.0.1.129 from link-up, but the board
never sent an IGMP join for it. That held while the clock leader (a RedNet
AM2) shared an unmanaged switch with us. When a leader elsewhere took over,
the board received **0 Syncs**: no master, every audio packet discarded,
silence at the DAC. `main.c` now joins the group once there is an address;
lwIP answers the switch's queries from then on. Syncs and lock within ~30 s of
power-on.

**Re-joining after a link loss.** When the link drops (a switch reboot, a
pulled cable, our own EMAC restart), esp_netif takes the interface down and
lwIP frees every group membership; nothing joins them again. After a Luminex
GigaCore firmware update the board got 0 Syncs and its clock ran free, with no
error anywhere. A task in `main.c` now re-joins any lost group every second, and restarts
mDNS, which stopped too and only comes back on a "got IP" event that a
link-local address never posts (the board kept playing but was invisible;
after a lost flow it could not resolve its transmitter either).

What took the interface down was our own RX watchdog, not the cable: a pulled
cable only drops the link, but the watchdog restarted the EMAC after 4 s
without frames, assuming PTP always arrives. Right after a re-link nothing
does until the join. It now restarts only when RX is stuck, not when it is
quiet: DMA waiting with nothing dropped logs "RX quiet but healthy". Console
`E` forces the restart; tested: groups and mDNS back after the link-local
address (~15 s), audio after ~23 s.

**The other groups.** Like Dante devices, the board also joins 224.0.0.231
(info), 224.0.0.233 (heartbeat) and 239.255.255.255. Switches flood
224.0.0.x anyway, but Luminex Araneo's IGMP tab lists a device under "Dante"
only with these joins.

**Only 8 filter slots.** Every add takes a slot, including lwIP's joins and
duplicates; a 9th fails. `main.c` adds only 224.0.0.1 and mDNS 224.0.0.251
before there is an address. Keep mDNS there: until the PTP join it is the only
traffic a snooping switch sends, and without it the RX watchdog took the
silence for a hung RX and restarted the EMAC until the board never got an
address.

### Lock hysteresis

PTPv1 has no correction field, so switch queueing shows up as microseconds of
offset jitter. With lock < 2 µs and unlock after 4 Syncs > 5 µs, the bench
flapped while the offset sat at 1.5–1.9 µs. Now lock < 3 µs (8 in a row),
unlock after 8 in a row > 10 µs: over 3 minutes, unlocked once (at boot).

### Transient offset jumps

On the bench the Leader's Syncs arrive **late by +9..19 µs every 88–89 s, for
4–7 s**, then return by themselves; the path delay barely moves. 15 µs is one
1500-byte frame on the board's 100 Mbit link: something on the network floods
a burst toward this port and Sync queues behind it (source not identified).

Those bursts are gone (they were very likely the searchfire mDNS bursts from
the Mac), but the 100 Mbit port still delays ~8% of Syncs by 1–10 µs: one
small audio frame from the transmitter is on the wire ahead of them. They come
in runs of up to 11.

### Low-edge filter (replaced the median and outlier gate, 2026-10-13)

Queueing only ever makes a Sync **late**, so it only ever reads the offset
too **high**; the true offset is the low edge of the scatter. The servo now
filters on the **2nd-lowest of a window** of offsets: 8 Syncs while acquiring,
growing to 32 (8 s) over the first ~24 s of lock. Each sample is stored with
the servo's own phase correction taken out, so a sample 8 s old still compares
with one from now.

The median + outlier gate it replaced failed like this, 3 h of bench
telemetry: a late Sync slipped into the median and froze the filtered value,
every *correct* sample after it was then "an outlier", the servo held a stale
rate for 15–25 s, the clock walked 8–20 µs off and was "phase shifted" back
with an overshoot. 4 false shifts and 5 lock losses in 3 h; after one of
them the audio clock had followed a wrong rate for 24 s and the playout was
82 samples off -- 9 s of late packets.

| same recorded Sync jitter, 2 h, host test of `ptp_servo.c` | max offset | rms | lock losses |
|---|---|---|---|
| median + outlier gate | 25–53 µs | 3.5–6.6 µs | 2–4 |
| low edge | 2.4–4.5 µs | 0.2–0.5 µs | 0 |

The path delay is paired with the **filtered** t2 − t1 instead of the last
Sync's, which put half of every late Sync into the average (it read
13.2–16.5 µs on a path that does not move).

### Outliers and phase shifts (the old "71 s step")

When an audio flow starts, the Leader-to-us delay drops by **~36 µs and stays
there**; the path is faster with traffic on the port than when it is idle. It
is not EEE (the switch does not advertise it, and EEE is off on our side
anyway) and not a second clock (every Sync comes from the Leader). The physical
cause is unknown; the servo has to handle it either way.

The old servo mishandled it twice:

1. Outliers went **into** the 7-sample median, so four of them flipped it, and
   the shift was then accepted as truth.
2. It answered a **phase** shift with a **frequency** kick. That overshot for
   ~8 s and dropped lock. Worse, one such kick could leave the output ~20 ppm
   off, and every following sample then "looked like an outlier" against the
   lagging median. The servo froze on the bad rate, the offset ramped 20 µs/s,
   and 50 s later it crossed 1 ms and stepped. That was the 1 ms step **~71 s
   after every boot**.

Now, while locked, a **jump** is the window's low edge itself beyond 8 µs for
8 Syncs (2 s). Late Syncs cannot cause that (they never move the low edge), so
it is the path or the Leader's phase. It is taken as one small phase step with
rate and lock kept, the path delay re-measured at 4 Hz, and the rate held
while it is being confirmed. Fed to the PI instead, a −36 µs jump lost lock and
swung the rate estimate by 5.8 ppm (simulated). Three jumps within 30 s mean a
clock that will not settle: unlock and re-acquire.

A step under 100 µs (< 5 samples) does **not** re-anchor the audio; it is
absorbed as phase error instead of making a click. Measured after the fix: lock
at 14.5 s, the flow-start shift corrected in ~1 s with lock kept, no lock
losses and no steps after boot (`ptp_phase_shifts` counts jump corrections).

## Control plane

What a receiver has to answer before the controller will even show it:

| port | what | notes |
|---|---|---|
| mDNS | `_netaudio-arc`, `_netaudio-cmc`, `_http` | `id=` is the EUI-64 of the MAC and must match everywhere else. Host `n-series-dac8-xxxxxx.local` since 1.1.4 (the same under the AVB firmware); the device name is the instance name |
| 8800 | CMC `0x1001` | the controller's **first** unicast; unanswered, it never sends ARC |
| 8700 → 224.0.0.231:8702 | board, product, network, clock, caps | announced every 3 s; network info carries the IP and gates routing; clock info makes us a v1 Follower of the right Leader |
| → 224.0.0.233:8708 | 1 Hz heartbeat | clock, sync quality, meters, latency blocks |
| 4440 | ARC | channel counts, names, RX channels (paged, 20-byte items), property tables, subscriptions, latency |
| 224.0.0.231:8702 | `0x0102` channel change | sent whenever a channel's status changes; without it a patch stays orange |

Receiving a flow:

- **Resolve** `<channel>@<device>` over mDNS, walking all addresses for IPv4.
  Results are **cached per channel**, so a patch looks up only the channel that
  changed (a lookup can take up to 3 s). Pending subscriptions are retried
  every 5 s, even while other flows play.
- **Request** with flow-control opcode `0x0100` to the transmitter's 4455:
  one flow per transmitter, carrying every channel subscribed to it.
- **Keepalive**: `02 00 00 00` + u32 LE counter, every **250 ms**, counter +1
  per second, **from the audio socket to the audio source address**, on its
  own task. This is what a real receiver sends (measured from a Prodigy,
  `server_vers` 4.2.0, at the FPGA talker's media port). 30 minutes against a
  Prodigy and DVS at 96 kHz: no drops. Opcode `0x0102` is not a keepalive.
  Inferno's transmitter counts any datagram and waits 4 s, but a **Prodigy
  (Brooklyn-3) drops a flow after ~1 s** without one (measured from a PC: no
  keepalive, audio stopped after 1.1 s; `13 37` every 250 ms, 180 s without a
  drop). At 250 ms from the receive loop the DAC8 lost its Prodigy flow 7 times
  in 30 minutes, ~10 s of silence each: the gap log showed ~940 ms without a
  keepalive each time (cause: the IDF driver stall, see "Patched ESP-IDF
  Ethernet driver"), the Prodigy then answered the stop with `0x0103`
  "expired". Every `sendto()` is checked and counted (`rx_ka_sent` /
  `rx_ka_failed` / `rx_ka_errno`), and so are the gaps (`rx_ka_gap_max_us`,
  `rx_ka_gaps_500ms`, a log line over 500 ms).
- **High packet rates are a known limit**: a transmitter that advertises
  `fpp=4,2` at 96 kHz sends 24,000 packets/s, and the DAC8 follows it. With such
  a flow running, starting a Prodigy flow (fpp 8, 12,000 packets/s) held
  keepalives up for over a second (`rx_ka_send_max_us` 1.07 s) and the Prodigy
  dropped its flow every ~10 s. Without that flow: 30 minutes, no drops.
- **Liveness**: a flow whose packet count stops for 3 s is torn down and
  re-requested.
- **Status must be current**: a rebuild works on a snapshot and can take
  seconds. It only marks a channel active or pending if that channel's
  subscription is still the one it worked on; otherwise an unsubscribe made
  mid-rebuild "came back" in the controller.
- **If a transmitter refuses the replacement flow** (the virtual soundcard
  sometimes answers `0x0301` to a second, overlapping flow), the old flow is
  stopped first and the request repeated: a short gap instead of a stuck patch
  (`flow_fallbacks`).
- **Exact packet size**: a packet must be exactly `fpp × channels × 3` bytes,
  or it is dropped (`rx_wrong_len`). Checking only divisibility would let a
  packet in a flow's previous layout be misread during a change.

### Patching without dropouts

`subscriber.c` reconciles the flows it **has** against the flows it **wants**
instead of rebuilding everything:

| situation | action |
|---|---|
| a flow's channel list is unchanged | left alone |
| a flow's channel list changed | **make-before-break**: request a new flow with the new list while the old one keeps playing; stop the old one only once the new one delivers packets |
| a transmitter is no longer wanted | its flow is stopped |
| a new transmitter | a new flow is requested |

While both flows run they write identical, timestamped samples into the same
jitter buffer, so the overlap is inaudible. Measured: patching and un-patching
a third channel caused 0 underruns on the two channels already playing.

The obvious alternative, opcode `0x0102` "update flow" (change the channel
list in place), was tried first. The virtual soundcard acknowledged it and
changed the packet layout, but sent **silence in the added slots**, so it is
not used. `flows_client_update()` stays in the code for transmitters where it
may work.

The old behaviour tore down every flow, re-resolved every channel and
re-requested everything, so each patch silenced all channels for seconds.

Each flow slot is needed only briefly during a change, so with
`AP_MAX_FLOWS = 4` a change still needs one free slot. If all four are busy,
the old flow keeps playing and the new channel stays pending.

Most of the control-plane layouts come from the FPGA project (`../FPGA`),
which was brought up against the same controller, an AM2, an A16R and DVS.
The AM2's replies were replayed and diffed on this bench.

**A transmitter that reboots onto a new address.** Resolutions are cached per
channel so a patch does not re-resolve the others. When a flow stops
delivering (3 s) or a request to its transmitter fails, that transmitter's
cached resolution is now dropped, so the retry resolves it again over mDNS.
Before, the retry kept asking the old link-local address: the patch stayed
pending for good while a RedNet AM2 on the same bench recovered.

**Level meters.** The heartbeat's 0x8002 block carries one byte per channel:
`round(-40 · log10(peak / full scale))`, attenuation in half-dB steps, 0 = full
scale, 255 = silence (inferno `peaks.rs`). It used to be all zeros, which reads
as every channel at full scale. It now carries the peak received per channel
since the previous heartbeat (1 s).

**Latency and missed packets.** The heartbeat's 0x8003 block carries each
flow's highest (now − timestamp) in samples over the last second; 0x8004
carries each flow's **cumulative** count of missed packets (never arrived, or
too late to play). A RedNet AM2's 0x8004 counts up (57, later 62) while its
0x8003 moves every second. The latency measurement is not gated on PTP lock:
gating it froze the controller's display through every brief unlock.

## Encoding: PCM 24 or PCM 32, chosen in the controller (1.2.0)

The board offers PCM 24 and PCM 32 (info 0x82 encoding table). The
controller's SET, captured 2026-12-09 from it switching a Prodigy, is the
encoding query's opcode 0x83 with content `u32 1, u32 bits` (0x18 / 0x20).
As for the rate, the board answers with the new table, info 0x0100 and
0x0106, stores the encoding in NVS (`rate/enc`) and restarts, so every flow
is requested again in the new encoding (a transmitter at another encoding
refuses). The ARC descriptors carry it as the Prodigy does: native 24 in the
first field, the current encoding in the next two; `chan_resolve` reads a
transmitter's current encoding from mDNS `en` (`enc` stays 24 on a Prodigy at
PCM 32). The I2S slots were 32 bit already: PCM 32 goes into them whole and
the PCM1690 uses the top 24 bits, so the analog result is the same. Ported
from USB16 1.2.1. Running on the bench DAC8 (`dac8v3`, 169.254.127.2) since
2026-12-09 via the web update, at PCM 24, receiving 2 channels from
N-Series_USB16: PTP locked, flow up; one burst of 32 late packets / 76
underrun frames ~75 s after boot, nothing after. Then both switched to PCM 32
from Dante Controller: the flow from USB16 came back at 32 bit (USB16 only
accepts requests in its own encoding), late 0, no new underrun frames.

## Sample rates: 48 and 96 kHz, chosen in the controller

The controller's sample-rate menu works. The board advertises 48 and 96 kHz
(info 0x80 rate table, board-info byte 0x17 = configurable). The controller's
SET is the same info opcode as the rate query, 0x81, with content
`u32 1, u32 rate`. The board answers the way a RedNet AM2 does (new rate
table, then info 0x0100 and 0x0106), stores the rate in NVS and restarts onto
it; Sync is green again ~20 s later.

**96 kHz through a BCK divider of 2.** With SCKI = BCK, IDF's TDM master
clocking needs APLL = 2 × 4 × 256 × fS: 196.6 MHz at 96 kHz, over the P4's
125 MHz ceiling. That is why the reference firmware stopped at 48 kHz. IDF's
"BCK divider > 2" rule exists only because data goes wrong when *receiving*
multiple slots, and this port only transmits. So `audio_out.c` has the driver
set up exactly the verified 48 kHz clocking (APLL 98.304 MHz, MCLK 49.152 MHz,
BCK ÷4), then rewrites the BCK divider to 2 before the channel starts: BCK =
SCKI = 24.576 MHz, still an even divider (50 % duty), LRCK = 96 kHz. The APLL
runs at the same frequency at both rates, so the media-clock trim is
unchanged. 44.1 kHz also works electrically but is not offered.

## Latency

Three numbers, kept apart as a real device keeps them (`media_clock.h`):

| | |
|---|---|
| **configured** | the device setting chosen in the controller (ARC 0x1101), stored in NVS; reported in 0x1100 keys 0x8205/0x8301 |
| **floor** | what the transmitters we receive from demand (a DVS asks for 4 ms) |
| **effective** | max(configured, floor, minimum): what playout runs at, and what a receive flow reports |

Reporting the effective value as the setting made the controller show "This
device is using a custom latency" (4 ms is not a preset). The **minimum**
(key 0x8306) decides which presets the controller offers: it is the DMA's
lead + 0.5 ms arrival margin (see below).

The **Latency tab** needs two things. ARC 0x3200 must list the receive flows
(port, channels per slot, rate, latency); an empty list reads "No Receive
Connections". The heartbeat's 0x8003 block then carries each flow's measured
latency in samples: the running maximum of (now − packet timestamp) at
receipt, taken while PTP is locked (inferno `flows_rx.rs`; FPGA
`docs/LATENCY.md`). The heartbeat's 0x8004 block carries each flow's missed
packets (never arrived, or too late), cumulative. Confirmed in the controller
on 2026-10-08: from Inferno-DVS on Linux at 96 kHz the tab shows Average
~0.2 ms, Peak ~0.5 ms, and the Late count.

### 100 Mbit link: bursts from other devices

The ESP32-P4's EMAC runs at 100 Mbit, so it is usually the slowest port on a
Dante network. Any burst the switch floods to every port (mDNS multicast)
drains ten times slower here than on a gigabit device, and the audio queues
behind it. On the bench, every ~96 s a Prodigy refreshed its cache of a Mac's
channels with one 60-question query; the Mac's Inferno mDNS (searchfire)
answered with 60 packets in 3 ms. That queued ~2.5 ms in front of the audio:
Peak 2.6 ms and 4–8 late packets on every refresh at 1 ms latency, while no
gigabit device noticed. Fixed at the source (osx.N-Series.AoIP `a9a3081`,
Inferno-DVS patch 0008: one merged answer, 1400-byte packets 1 ms apart). If
peaks of 2–3 ms come back at a regular interval, look for a sender like
that; switch QoS that honours DSCP EF (Dante audio) also prevents it.

### The DMA plays the jitter buffer

The I2S DMA plays the ring **directly**. The ring *is* the I2S driver's DMA
buffers: 4096 frames in a closed descriptor loop (85 ms at 48 kHz, 42 ms at
96 kHz). A packet is written straight to the slot where it will play,
`timestamp + latency`, with a cache writeback, and the driver zeroes every
buffer once played (`auto_clear`), so an empty slot plays silence and nothing
old can come round again. The TX interrupt (3–5 µs, 3000/s) reports each
finished descriptor; the first lap learns the buffer addresses, and the time
since the last interrupt interpolates the position the media clock compares
against PTP (`jitterbuf.c`).

There is **no audio-copying task and so no per-block deadline**, which is
what limited the old design: a task copied the ring into 3 DMA blocks, 1 ms of
depth, and making the blocks smaller for a lower latency starved it (16-frame
blocks at 96 kHz: hundreds of I2S underruns a minute, stalls up to 100 ms, PTP
lost). Now the only rule is that a packet lands before the DMA reaches it.

The minimum is the DMA's lead (read-ahead `AP_DMA_AHEAD_FRAMES` + I2S FIFO
`AP_I2S_FIFO_FRAMES`, 24 frames) plus a 0.5 ms arrival margin: **0.75 ms at
96 kHz, 1.0 ms at 48 kHz**, so the controller offers 1 ms.

Latency sweep from the DVS at 96 kHz, forcing the effective latency below the
DVS's own 4 ms demand (bench override, UDP 7779 `F<us>`, 20 s per step):

| latency | late packets | underrun frames |
|---|---|---|
| 4.0 – 1.75 ms | **0** | **0** |
| 1.5 ms | 0.01 % | 128 |
| 1.25 ms | 0.39 % | 5 028 |
| 1.0 ms | 11.6 % | heavy |

The phase error stayed at 0–3 frames with no steps throughout. Late packets
start where the DVS's own send timing runs out; a hardware transmitter is
needed to find the receiver's real floor below 1.5 ms.

### Patched ESP-IDF Ethernet driver (`components/esp_eth`)

The project carries a copy of IDF v5.5.6's `esp_eth` (a project component
overrides the IDF one of the same name) with one change, marked
`N-Series DAC8 PATCH` in `src/mac/esp_eth_mac_esp_dma.c`:
`emac_esp_dma_get_remain_frames()` stops at the first complete frame.

IDF's `emac_rx` task calls it after **every** frame to ask "is there another
one?", and it answered by walking every descriptor the CPU owns, with a cache
invalidate per descriptor: O(backlog) work per frame. Once any hiccup filled
the ring, a 96 kHz flow (fpp 8, one frame every 83 µs) cost **104 µs per frame
in the driver** (13 µs in our hook), the backlog never drained, and `emac_rx`
(priority 24) held core 0 for 0.7–1.2 s, every 1–3 minutes. Nothing else on
core 0 ran: PTP, the receive loop, the keepalive. A Prodigy drops a flow after
~1 s without a keepalive, so each stall was ~10 s of silence ("transmitter
refused 0x0103"), plus lock losses and a watchdog reset. Found with the stall
detector in `aoip_rx.c` (core 1 samples which task core 0 runs; it logs
`core-0 stall N ms, F frames, per frame: hook X us, driver Y us`).

After the patch, 30 minutes: 0 stalls, 0 flow drops, 0 late packets, 0 lock
losses, longest keepalive gap 111 ms, PTP offset within ±1.2 µs (rms 0.33 µs).
`free_descs` is only used by IDF's soft flow control, which is off.

### Ported from USB16 (v1.1.0, 2026-12-04)

The 16-channel USB bridge (`../esp32p4-aoip-usb16`, same chip and driver)
paid for these; its `CLAUDE.md` has the measurements.

- **Zero-copy receive.** `components/esp_eth` is now USB16's copy (marked
  `N-Series USB16 PATCH`): the driver shows each frame in its DMA buffer
  through the non-cached alias; `eth_ts.c` `audio_peek()` copies an audio
  frame once into cached memory and decodes it, and the descriptor goes back
  to the DMA without malloc, cache sync or free. Receive interrupts are
  coalesced (7 of 8 descriptors, watchdog ~62 us).
- **`emac_rx` never calls lwIP.** Non-audio frames go through a queue to the
  `net_in` task (core 0, priority 19). `esp_netif_receive()` takes lwIP's
  pool mutex; a control task holding it made emac_rx wait and audio arrive late.
- **`emac_rx` pinned to core 0** (`ETH_MAC_FLAG_PIN_TO_CORE`).
- **32 RX descriptors.** The "64" in `sdkconfig.defaults` was silently 20:
  IDF's Kconfig range is 3..30. The copied driver allows up to 128.
- **Transmit store-and-forward** (threshold 256): IDF's cut-through start
  cut frames under heavy receive load on USB16.
- **PTP time read twice.** The seconds and nanoseconds registers are read
  separately; a read across the second boundary was one second early. In
  `mclk_tick` that is a playout step out and back (two clicks), in
  `eth_ts_step_time` a clock set a second wrong. Counted as
  `eth_ptp_torn_reads`.
- New telemetry: `eth_ptp_torn_reads`, `eth_net_in_dropped`,
  `eth_net_in_max_us`, `eth_rx_peeked`, `heap_int_free`, `heap_int_min`.

First run (DAC8-2, v3 chip, 2 flows, 15 000 packets/s, 5 minutes after the
start-up): 0 late, 0 playout steps, 99.999 % of audio frames zero-copy, one
torn PTP read caught, 227 KB internal heap free. (The 62 662 late packets
on 1.0.2 before it came from a flow from the FPGA transmitter, whose
timestamps run behind PTP -- not from the receiver.)

### DMA depth measured (v1.1.2, 2026-12-04)

`AP_DMA_AHEAD_FRAMES` / `AP_I2S_FIFO_FRAMES` were estimates, 16 + 8 frames.
Measured on this board under the AVB firmware (`../esp32p4-avb-rx`, same
I2S/DMA setup): the first descriptor's EOF comes 326-348 us after the
channel starts, i.e. after 31-33 of its 32 frames have PLAYED, so there are
0-1 frames between the memory the DMA reads and the pins. Now 3 + 0. Three
effects: the minimum latency drops from 0.75 to 0.53 ms (96 kHz; 1.2.1 cut
the arrival margin to 0.43 ms, minimum 0.46 ms, so the controller offers its
0.5 ms preset); packets
that arrive in the last 0.22 ms are no longer dropped as late; and the DAC no
longer plays ~8 frames (~80 us) ahead of the PTP timeline. Telemetry
`dma_depth_measured` repeats the measurement at every boot (expect -1..+1).
Not yet run under AoIP.

### Audio decoded in the EMAC receive task

`eth_ts.c` already sees every frame in IDF's `emac_rx` task (that is how PTP
gets its hardware timestamp). A unicast UDP frame to one of the flow ports
(`AOIP_RX_AUDIO_PORT + idx`) is now handed straight to `aoip_rx.c`, decoded
into the ring there, and freed: it never reaches lwIP's tcpip thread, the
socket, `select()` or the `aoip_rx` task. The socket stays bound only to SEND
the flow keepalive from the audio port; nothing in the fast path calls lwIP
(emac_rx feeds lwIP, so a send from there could wait on itself), so the
first-packet keepalive is flagged to the keepalive task. `X0` / `X1` on UDP
7779 switches between the paths for comparison.

A/B on the same build and source, 2 ms, 60 s windows:

| path | late packets | worst arrival lag per second (median / max) |
|---|---|---|
| EMAC task | 0.50–0.53 % | 2.80 / 3.2 ms |
| socket (lwIP) | 1.80–1.86 % | 3.57 / 4.07 ms |

The lwIP path cost ~0.75 ms. (That source was the FPGA transmitter, whose
timestamps run ~3 ms behind PTP while it advertises 1 ms: its media clock is
anchored once and then free-runs, FPGA `docs/LATENCY.md`.) From Inferno on
Linux at 1 ms, packets arrive 0.2–0.7 ms after their timestamps, with a ~3 ms
stall every 20–40 s on the sender that costs ~8 packets.

## Measured

Bench, 2026-09-24, board up for 100 minutes with audio playing, then a 5-minute
logged window (telemetry every 5 s):

| | result |
|---|---|
| playout phase drift | error **250–254 frames for the whole 100 min**: under 4 frames, i.e. **< ~15 ppb** net drift against the network clock |
| conversion rate | 48 001.9 frames/s by the local crystal = +40.5 ppm, matching the +40.9 ppm feed-forward (the crystal runs ~41 ppm slow) |
| buffer | **0 underruns, 0 late packets**, 0 playout steps in the window |
| flow | 1 500.06 packets/s (fpp 32), liveness 1 933 ok / 0 lost |
| PTP offset | typically ±0.5 µs; outliers to −6.5 µs and +17.4 µs, one brief lock drop |
| PTP steps | 4 in 100 min (boot step, phase snap, and the ~71 s event, since fixed; see [Outliers and phase shifts](#outliers-and-phase-shifts-the-old-71-s-step)) |

The PTP outliers do not reach the audio. The DAC clock follows the servo's
integral (the rate estimate), not the offset, and the playout phase stayed
within ±2 frames through them. They are consistent with switch queueing, which
PTPv1 cannot correct because it has no correctionField.

## Telemetry

`tools/stats.py` asks UDP 7779 for a `key=value` snapshot; parse it by name.
The fields that matter most:

| key | meaning |
|---|---|
| `ptp_locked`, `ptp_offset_ns`, `ptp_path_delay_ns` | PTP state |
| `ptp_rate_ppb` | servo integral, i.e. the crystal error |
| `ptp_steps`, `ptp_no_hw_ts`, `ptp_path_rejected` | should stay flat after boot |
| `ptp_lock_losses` | times lock was lost since boot |
| `ptp_phase_shifts` | small phase corrections while locked (one per flow start is normal) |
| `mclk_ppb_ff` | feed-forward applied to the APLL |
| `mclk_error_frames`, `mclk_reset_steps` | playout phase; steps are audible |
| `jb_underrun_frames`, `jb_pkt_late` | buffer health (underruns also count silence before a flow exists) |
| `rx_packets`, `flow_ka_ok/lost` | flow health (the `ka` counters are the liveness checks) |
| `rx_ka_sent`, `rx_ka_failed`, `rx_ka_errno` | flow keepalives sent / refused by the stack; failures mean transmit trouble |
| `rx_ka_gap_max_us`, `rx_ka_send_max_us`, `rx_ka_gaps_500ms` | longest gap between keepalives, longest `sendto()`, gaps over 500 ms (a Prodigy drops the flow at ~1 s; flow re-requests count too) |
| `rx_src_other`, `rx_src_other_port` | audio packets from a source other than the one the keepalive goes to |
| `rx_stray_packets` | packets dropped on an audio port with no flow: a transmitter that missed the end of a flow |
| `fc_last_op`, `fc_last_code`, `fc_refused`, `fc_timeouts`, `flow_fallbacks` | flow-control requests: last opcode and the transmitter's answer (`0xFFFF` no reply, `0xFFFE` could not send) |
| `eth_rx_kicks`, `eth_rx_restarts`, `eth_phy_resets` | receive watchdog actions (should stay 0) |
| `reset_reason` | why the board last started: 1 power-on, 3 software, 4 panic, 5–7 watchdog, 9 brown-out |
| `peak_in_dbfs`, `peak_out_dbfs` | per-channel level from the network and to the DAC, since last read |
| `dma_isr_gaps` | TX interrupts that covered more than one descriptor (should stay 0) |
| `dma_isr_max_us` | longest TX interrupt since last read (3–5 µs) |
| `rx_fast_packets`, `rx_fast_path` | packets decoded in the EMAC task; fast path on (1) or socket path (0) |
| `rx_lat_max_samples` | highest (now − packet timestamp) at receipt since boot |
| `mclk_latency_us`, `mclk_latency_cfg_us` | effective and configured latency |
| `eth_fifo_hang_reboots` | reboots forced by the RX FIFO hang |

UDP 7779 also answers `L` with the **request log**: recent controller requests
that are not routine polls, as hex. That is how the rate-set command was
captured.

The telemetry **stream** (UDP 7778, sent to whoever last queried 7779) carries
one binary record per Sync (`a` filtered offset, `b` raw offset, `c` ppb,
`d` path delay), plus media-clock and flow events. It is the non-blocking way
to see what PTP is doing sample by sample.

`peak_in` against `peak_out` is the quickest fault split: signal in both and
silence at the jack means the DAC side.

The console's `s` status also prints heap (internal / DMA), the `emac_rx`
task state, the RX DMA state with missed / FIFO-overflow counts, and the raw MAC
config, frame-filter, debug and address-filter registers. That is how the
receive hang above was found. **Opening the serial port can hold this board in
reset**; send `s`, read, and close again rather than leaving it open.

Console (`?` for help): `s` status, `a 0/1` phase loop, `l <us>` latency,
`r` re-anchor, `n <name>` rename, `k` refresh subscriptions, `m 0/1` mute.

## Control over UDP

Settings and bench tools on **UDP 7779**: one command per datagram, plain
ASCII **without a trailing newline** (`echo -n`), one reply back.

| command | effect | saved |
|---|---|---|
| `G<dB>` | output volume −60..+4 dB, saturating; `G` alone reads it (also on the web page) | yes (NVS) |
| `F<us>` / `F0` | force the playout latency (down to the minimum) / off | no |
| `X1` / `X0` | audio decoded in the EMAC task (default) / through lwIP | no |
| `?` | status, `key=value` lines | |
| `L` | recent non-routine controller requests, hex | |
| `P` | DAC pin levels now, % of samples high (clocks ~50 %, DIN1 0 % = digital silence, RST 100 % = out of reset); safe while playing | |
| `D<rr><vv>` | bench: write DAC register 0x<rr> = 0x<vv> (hex), e.g. `D4106` = 24-bit I2S TDM; SPI is write-only | no |

```bash
echo -n G-6 | nc -u -w1 169.254.3.29 7779     # -6 dB
```

Sample rate, latency, subscriptions and names are set in AoIP Controller and
stored on the device.

## Files

| file | role |
|---|---|
| `app_config.h` | pins and every tunable, with the reason for each |
| `rate.[ch]` | rate profiles; the controller's choice in NVS, else the boot pin |
| `reqlog.[ch]` | ring of recent controller requests, fetched over UDP 7779 (`L`) |
| `aoip_wire.h` | wire formats |
| `eth_ts.[ch]` | EMAC bring-up, hardware timestamps, multicast filter |
| `ptpv1.[ch]`, `ptp_servo.[ch]` | PTPv1 slave, staged acquisition, PI servo |
| `media_clock.[ch]`, `mclk_hw.[ch]` | playout phase, feed-forward, APLL trim |
| `jitterbuf.[ch]` | timestamp-indexed ring = the I2S DMA buffers, played directly; position from the TX interrupt |
| `aoip_rx.[ch]` | audio sockets, keepalive, input meters |
| `audio_out.[ch]` | I2S TDM8, SCKI = BCK routing, output meters |
| `sync_led.[ch]` | sync LED: PTP / media-clock lock state on GPIO15 |
| `pcm1690.[ch]` | DAC control (SPI, I2C detected), USB pad release, pin check |
| `chan_resolve.[ch]`, `flows_client.[ch]`, `subscriber.[ch]` | subscriptions → flows, persisted in NVS |
| `aoip_arc.[ch]` | ARC server |
| `aoip_info.[ch]` | device id, CMC, info multicast, heartbeat, channel-change events |
| `aoip_mdns.[ch]` | our advertisement |
| `aoip_msg.[ch]` | request/response builder (absolute string offsets) |
| `telem.[ch]`, `console.[ch]` | telemetry and console |
| `web.[ch]`, `web_page.html`, `fw_sign_pub.pem` | web page: status, volume, signed firmware update |
| `tools/stats.py`, `tools/arc_probe.py` | snapshot/drift, raw ARC probe |
| `tools/release.sh`, `tools/fwsign.py` | signed release for the update server; signing key |

## Known issues

1. **The ~36 µs shift in path delay when a flow starts is unexplained.** The
   servo absorbs it. A side effect: PTPv1 assumes a symmetric path, so if
   the change is only in the Leader-to-us direction, our clock sits a
   constant ~18 µs off the Leader. That is harmless for playout, but it is a
   real offset against other devices.
2. **Something on the network delays the Leader's Syncs by +9..19 µs every
   ~89 s for 4–7 s.** The servo ignores it (see
   [Transient offset jumps](#transient-offset-jumps)); the source is not
   identified and other devices may be affected.
3. **The 100 Mbit port is the first to suffer from other devices' bursts.**
   See [100 Mbit link](#100-mbit-link-bursts-from-other-devices). Mitigation
   is at the sender or in the switch (QoS); the receiver cannot see the queue.
4. **Flow drops under heavy console logging.** Each log line blocks a core-0
   task for ~10 ms of UART time, so per-sample PTP tracing is compiled out
   (`AP_PTP_TRACE=0`). Use the telemetry stream (UDP 7778) instead.
5. **Sub-millisecond latency is untested.** (1.2.1: 0.5 ms can now be chosen
   in the controller; it needs a transmitter with small packets, e.g. USB16
   in its 0.5 ms mode, fpp 16. Bench 2026-12-09: set to 0.5 ms in Dante
   Controller, flow from USB16 at PCM 32 / 96 kHz: no new late packets in
   ~15 minutes, 7 underrun frames; the user hears it as tight but clean.) The receiver's minimum is 0.75 ms
   at 96 kHz, but no transmitter on the bench can go that low: the macOS DVS
   is clean to 1.75 ms; Inferno on Linux stalls ~3 ms every 20–40 s; the FPGA
   transmitter's timestamps run ~3 ms behind PTP while it advertises 1 ms.

## Patching without dropouts (1.2.2)

Every flash write stops both cores and every interrupt not in IRAM (the P4
has no flash auto-suspend in IDF 5.5). Up to 1.2.1 each patched channel
rewrote the 1536-byte subscription blob in NVS: 10-47 ms with the receive
path stopped (measured on USB16, same code). Now the subscriptions are an
append-only log of 128-byte records in the last 64 KiB of the flash, outside
the partition table (`substore.c`, the same file as in USB16), written 2 s
after the last change, ~0.5 ms per channel; erasing only at boot. Bench
2026-12-09: channels 3-4 patched and unpatched three times while 1-2 played
from USB16 at 1 ms: nothing audible; the counters rose by 31 late packets
and 96 underrun frames over the six changes (about 1 ms in total; not yet
split between the stalls and the flow being replaced).

## Device name, rename and IP address (1.2.3, 1.2.4)

- Default name `N-Series-DAC8-xxxxxx` (the MAC's last three bytes). Only
  letters, digits and `-`: Dante Controller's Rename Device field stays
  empty for any other character (the old `N-Series_DAC8`). Renaming from the
  controller (ARC 0x1001) is kept in NVS.
- Network Config in Dante Controller: static address or DHCP / link-local,
  stored in NVS (`netcfg.c`) and applied at the next boot; the controller's
  Reboot button restarts the board. Tested 2026-12-11 (static, then back to
  dynamic). Console `N` returns to DHCP / link-local if a static address
  made the board unreachable. Details in the USB16 notebook.

## Lessons carried across

- 64-bit sample indices everywhere; the FPGA's 32-bit ring pointer wrapped
  after 3.1 hours.
- Sigma-delta the actuator fraction; a servo cannot see how coarsely its own
  output is rendered.
- Telemetry first, parsed by name.
- Never invent a protocol constant that looks plausible; replay a real device
  and diff instead.
- When a working reference exists for the same hardware, match it before
  reasoning from the datasheet: the DAC stayed silent until the clocking
  matched `p4-uac-pcm1690` exactly.
- Anything that calls into a driver from a second task needs that driver's
  locking checked, not assumed. The transmit race took 70 minutes to kill
  the board and looked like network trouble, ARP trouble and a flaky
  transmitter along the way.
- A counter on every "can't fail" call (`sendto()` for a keepalive) turns an
  invisible fault into a number.
