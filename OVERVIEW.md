# PocketQube balloon satellite

A tiny satellite (a 5 cm *PocketQube*) that flies under a high-altitude balloon. It measures
its position, height, temperature and orientation, takes photos, and radios everything down
to a ground station. The ground station shows it live on a web page you can open from any
phone or laptop.

Everything is written in Rust.

```mermaid
flowchart LR
    subgraph Satellite
        CAM[Camera<br/>ESP32-S3 + OV3660] -- SPI: image packets --> MCU[STM32U545<br/>flight computer]
        GPS[GPS] -- UART --> MCU
        IMU[BNO055 orientation<br/>BMP388 pressure/temp] -- I2C --> MCU
        MCU --> RADIO[LR2021 radio]
    end
    RADIO -- "LoRa: telemetry<br/>FLRC: images" --> RX[Ground receiver<br/>E80 board + LR2021]
    RX -- USB --> MON[Monitor on a PC]
    MON --> WEB[Web page<br/>local + public link]
    MON --> SH[SondeHub<br/>balloon tracking]
```

## The parts

| Folder | What it is |
|---|---|
| `src/` | **Satellite flight software** (STM32U545RE). Reads the sensors, collects image packets from the camera and runs the radio schedule. |
| `camera/` | **Camera** (Seeed XIAO ESP32-S3 Sense with an OV3660 sensor). Takes photos, picks the sharpest one, compresses it and cuts it into radio packets. |
| `receiver/` | **Ground receiver** (E80-900MBL-02 board: STM32F103 + LR2021). Follows the satellite's radio schedule and forwards every packet to the PC over USB. |
| `monitor/` | **Ground station program** for the PC. Rebuilds the photos, logs the flight, serves the web dashboard and uploads positions to SondeHub. |
| `assets/` | Stored test photos the satellite sends when the camera is not working. |
| `tests/` | Hardware tests for the satellite board. |

## The hardware modules

### On the satellite

**STM32U545RE – flight computer**
An ultra-low-power ARM Cortex-M33 microcontroller from ST. It is the "brain" that ties
everything together: it reads all sensors, collects image packets from the camera, builds the
telemetry and runs the radio schedule. It runs at 48 MHz and uses the
[Embassy](https://embassy.dev) framework, which lets it wait for the radio, GPS and camera at
the same time without an operating system. A hardware watchdog restarts it if it ever stops
responding. It is programmed and debugged through an ST-Link.

- *Why this one:* plenty of speed and enough connections (SPI, UART, I2C, DMA) for every module,
  in a small package with good Rust support.
- *Biggest advantage:* very low power consumption for its performance (it is from ST's
  ultra-low-power U5 family), which matters when everything runs from a small battery in the
  cold.

**Semtech LR2021 – radio**
A modern radio chip that can do several kinds of radio in one. We use two of them:
- **LoRa**: very slow but extremely sensitive, so it is heard from very far away. Used for
  telemetry.
- **FLRC**: much faster, so it can carry photos, but it needs a stronger signal.

It transmits on 869.5–869.7 MHz in the licence-free 868 MHz band. The STM32 controls it over
SPI and checks it in between packets. It can also measure how busy the frequency is, which is
used for listen before talk.

- *Why this one:* the project needs two very different links, long-range telemetry and fast
  images, and this chip does both with one radio and one antenna.
- *Biggest advantage:* LoRa and fast FLRC in the long-range 868 MHz band from a single chip.
  The common SX1262 has no FLRC, and the SX1280 has FLRC but only at 2.4 GHz, where the
  range is much shorter.

**GPS (GM10 Mini V3, u-blox M10 based)**
Gives position, altitude above sea level and the number of satellites it hears. It sends
standard NMEA text lines over a serial port (UART, 115200 baud). At start-up and every minute
the satellite sends it two settings:
- **Airborne mode**, without which most GPS modules stop reporting above about 12 km.
- **Power saving**, switched on only once it has a position, because power saving makes the
  first fix harder.

The satellite also reports how many GPS satellites it hears and how strong the best one is,
which helps when checking the antenna on the ground.

- *Why this one:* small and light, and its airborne mode keeps it working at balloon altitudes.
- *Biggest advantage:* very low power while listening to several satellite systems at once
  (GPS, Galileo, GLONASS, BeiDou), so it gets a fix faster and more reliably than single-system
  modules.

**Bosch BNO055 – orientation sensor**
A 9-axis motion sensor (accelerometer, gyroscope and magnetometer) with a built-in processor
that directly outputs its orientation. The satellite sends it as a quaternion (a jump-free way
to describe a rotation); Euler angles (heading, roll, pitch) jump by 180° at some
orientations, and this chip is mounted upside down, right where they jump. The monitor turns
the quaternion into the 3D model's rotation, and into heading, pitch and roll for the table. It
is connected over I2C.

- *Why this one:* it delivers finished angles, so the flight software stays simple.
- *Biggest advantage:* the sensor fusion (combining the three sensors into one stable
  orientation) runs on the chip itself. With raw motion sensors like the MPU-6050 or ICM-20948
  that difficult filtering would have to be written and tuned on the STM32.

**Bosch BMP388 – pressure and temperature sensor**
A precise barometer. Air pressure falls as the balloon rises, so it gives a second altitude
measurement that also works when the GPS has no fix. On start-up it stores the ground pressure
(for "height above launch site"). Whenever the GPS has a good fix (5+ satellites), the sea level
pressure the altitude is worked out from slowly follows the GPS altitude (over ~10 minutes): air
pressure changes with the weather by several hPa a day, ~8 m of altitude per hPa, so a reference
taken once would make the altitude drift. The barometer still gives the smooth second-to-second
changes. It measures with 16x pressure oversampling (Bosch's setting for precise slow
altitude). Its temperature is the board's (warmed by the electronics), not the air's, so it isn't
used for altitude. It shares the I2C bus with the BNO055.

- *Why this one:* small, cheap and accurate, and it also measures temperature.
- *Biggest advantage:* very low noise (changes of well under a metre of height are visible)
  at very low power, clearly better than the older BMP280. Its rated range ends at 300 hPa
  (about 9 km). There's no setting to extend it: above that it keeps measuring, but Bosch
  doesn't promise any accuracy, so higher up the GPS altitude is the reliable reference.

**Camera: Seeed XIAO ESP32-S3 Sense with OV3660**
A thumb-sized board with its own ESP32-S3 processor (two cores, up to 240 MHz, 8 MB of extra
memory) and a 3-megapixel OV3660 camera. It works as a small independent computer:
- takes photos in a repeating round: a quick **burst of 5 small ones** (512 × 384), **two XGA
  ones** (1024 × 768) and **one Full HD** (1920 × 1080); the monitor labels each,
- picks the sharpest frame for the normal and Full HD ones,
- compresses it into our loss-tolerant wavelet format,
- cuts it into radio packets.

The STM32 only needs to ask it for "the next packet" over SPI, where the STM32 is the master
and the camera the slave. Each packet carries a CRC; a damaged one is dropped and comes again in
the camera's next pass over the photo. Wi-Fi and Bluetooth are never switched on.

- *Why this one:* a single raw photo (1.5 MB) is far bigger than the STM32's memory, so the
  camera has to process its own photos. This board has the processor and memory for that and is
  only about 2 × 2 cm.
- *Biggest advantage:* we control the whole image pipeline (frame choice, quality, our own
  loss-tolerant compression, packet order). Simple serial camera modules only hand out a
  finished JPEG, which would be ruined by every lost radio packet.

Its LED shows its state:

| LED | Meaning |
|---|---|
| Fast blink | Starting up / taking the first photo |
| Short flash every 2 s | Working, the satellite is reading photos |
| Slow blink | Camera error |
| Off | Camera works, but the satellite is not reading |

The microSD slot must stay empty: the card would share the SPI pins with the satellite link.

### On the ground

**Receiver: Ebyte E80-900MBL-02**
A small development board with an STM32F103 microcontroller and the same LR2021 radio as the
satellite. It listens with exactly the same radio settings and follows the satellite's
LoRa/FLRC schedule. It sends every packet, with its signal strength, to the PC over a USB serial
link (921,600 baud).
- **LEDs:** one shows whether it is listening for LoRa or FLRC, the other flashes for every
  packet received.
- **Key 1:** switches to telemetry only (LoRa).
- **Key 2:** starts a new flight log in the monitor.

- *Why this one:* a ready-made board with the same radio chip as the satellite, plus USB,
  buttons and LEDs.
- *Biggest advantage:* an identical radio on both ends, so every LoRa and FLRC setting matches
  exactly. A typical LoRa receiver or gateway could hear the telemetry but not the FLRC images.

**PC with the monitor program**
Any Windows/Linux/macOS computer. It rebuilds the photos, logs the flight and hosts the web
page. With an internet connection it also creates a public link (through a free Cloudflare
tunnel) and uploads positions to SondeHub.

- *Why this one:* rebuilding photos and serving a web page needs real computing power, and a
  laptop is at the launch site anyway.
- *Biggest advantage:* everyone follows the flight in a normal web browser, on a phone or
  laptop, without installing anything.

### Wiring on the satellite

| STM32 pins | Module | Connection |
|---|---|---|
| PA4–PA7, PB0–PB2 | LR2021 radio | SPI1 + busy, reset and interrupt lines |
| PA9, PA10 | GPS | UART1 (115,200 baud) |
| PB6, PB7 | BNO055 + BMP388 | I2C1 (shared) |
| PB12–PB15 | Camera (XIAO D3, D8, D9, D10) | SPI2: CS, clock, data in, data out |

All modules also need a solid **common ground** with the STM32. Loose or long ground wires are
the most common cause of an unreliable camera link. The full pin list is in
[connections.txt](connections.txt).

## How the satellite works

Every **3 seconds** the satellite runs one cycle:

1. **Read the sensors:** orientation (as a quaternion), air pressure and temperature, and
   the latest GPS position.
2. **Send telemetry** in one small, very robust radio packet (LoRa).
3. **Send image data** for the rest of the cycle (FLRC), packet after packet, until just before
   the next telemetry is due.

The satellite also takes care of itself:
- A **watchdog** restarts it if the software ever hangs, and the radio and sensors are set up
  again automatically if they fail.
- The **GPS** is switched to its "airborne" mode, because normal GPS modules stop working above
  about 12 km; the satellite checks the GPS's acknowledgement and logs whether it took the
  setting. Once it has a position it is put into a power-saving mode.
- If the **camera** stops answering for 10 seconds, the satellite sends stored test photos
  instead, so the image link keeps working and can still be tested.

## Radio communication

The satellite uses **two radio modes** on the licence-free 868 MHz band, both from the same
LR2021 chip:

| | Telemetry | Images |
|---|---|---|
| Mode | LoRa (SF12, 250 kHz) | FLRC (260 kbit/s) |
| Frequency | 869.7 MHz | 869.5 MHz |
| Strength | Very long range, very slow | About 100× faster, shorter range |
| Content | 24 bytes: position, height, pressure, temperature, orientation, GPS status | Pieces of the current photo |

The idea: the telemetry that matters for tracking and recovery uses the most robust setting
possible, and the photos use whatever time is left.

```mermaid
gantt
    dateFormat X
    axisFormat %L ms
    section One 3 s cycle
    LoRa telemetry (~0.75 s)        :0, 750
    FLRC image packets (~2 s)        :780, 2800
    gap before next telemetry        :2800, 3000
```

**Staying in step.** The receiver has to switch between the two modes at the right moments,
but it has no shared clock with the satellite. So every image packet carries a small number:
*"the next telemetry starts in N milliseconds"*. The receiver listens for LoRa until a
telemetry packet arrives, then switches to FLRC, and uses that countdown to switch back just
in time for the next telemetry. If no image packets come at all, it goes back to LoRa after a
short silence.

**Being a good neighbour.** Before every packet the satellite briefly listens on the frequency
(*listen before talk*). If someone nearby is transmitting it waits a few milliseconds and tries
again.

**Speed.** The satellite waits for the radio to report that each packet has gone out, instead
of waiting a fixed time. The receiver forwards one packet to the PC while the next is still on
the air. Together this lets about 90 image packets go out per cycle.

## Photos: from camera to web page

Sending photos over a slow radio link that loses packets is the main challenge of the project.

### 1. Taking the photo (camera)

- The camera takes photos in a repeating round: a burst of **5 small photos** (512 × 384) as
  fast as the sensor gives frames, **two XGA** ones (1024 × 768) and **one Full HD** (1920 ×
  1080). The burst and XGA photos come from the sensor's XGA mode: the whole 2048 × 1536 sensor
  binned 2 × 2, so the full view with low noise and right colours. Full HD is the sensor's
  native 1:1 crop of its centre; that mode comes out purple with its own white balance, so it
  borrows the white balance XGA mode just found. Switching modes resets exposure and white
  balance, so the sensor stays in XGA except for the Full HD shot. It hands over JPEGs (two raw
  Full HD frames wouldn't fit in memory); the ESP32's built-in decoder unpacks them block by
  block straight into our encoder, halving the size for the burst.
- For XGA and Full HD photos it takes **5 frames** and keeps the **sharpest**: the balloon
  payload swings and spins, so some frames are blurred, and a blurred frame has less detail, so
  its JPEG is smaller. The biggest JPEG wins.
- The camera starts the next photo **shortly before** the current one has been sent (timed by
  how long that kind of photo took last time), so a new photo is ready just in time. Photos
  never sit around waiting and going stale.

### 2. Making the photo loss-tolerant

A normal JPEG is ruined if a single byte is lost. We never know which packets arrive and never
resend anything, so our format (`imgcodec/`, shared by the camera and the monitor) is built so
that a lost packet only makes part of the picture **less sharp**, with no holes, blocks or lines:

- A **wavelet** splits the photo into a tiny 16 × 12 **thumbnail** and layers of **detail**, each
  twice as fine as the one before. Every layer is cut into small squares that are coded on
  their own, so each can be decoded without the others.
- A lost detail square leaves that patch of the picture at the next coarser resolution. The
  wavelet blends it smoothly into its neighbours, so it just looks a little softer there.
- The coarser a layer, the more it matters and the smaller it is, so the more **copies** of it
  are sent: 16 of the thumbnail, then 8, 4 and 2, and 1 of the finest layers. The copies are
  spread over the whole send, so even a long burst of lost packets can't take them all.
- Within a layer, squares are sent in a **spread-out order** (a bit-reversed Morton order): any
  part of the send covers the whole frame evenly, never a stripe or a clump.
- There is no header: every packet says which photo it belongs to, its size and quality, and
  its place in the photo's packets, so the monitor shows how far the photo has got and counts
  lost packets as they happen.

At the same airtime as the old JPEG (quality 70) it is sharper with nothing lost, and with 30–70%
of packets lost it is 4–5 dB better and looks like a slightly soft photo instead of a mosaic.
`cargo test --release image_sim -- --ignored --nocapture` in `monitor/` simulates lossy links
on real photos and writes side-by-side comparisons to `monitor/target/image_sim/`.

### 3. Getting the packets out (satellite)

The camera is an SPI device of the satellite and hands over one ready-made packet at a time.
Each transfer carries a CRC-16; the satellite drops damaged ones, and since the camera sends its
photo round and round, the missing packets come again in the next pass. The satellite does not
need to understand the photo at all: it just relays the packets.

### 4. Rebuilding the photo (monitor)

- The monitor decodes whatever squares of the current photo have arrived, in any order. The
  thumbnail comes first, so the live picture appears blurry at once and sharpens as detail
  arrives.
- If every copy of a part of the thumbnail is lost, that part is filled in smoothly from the
  thumbnail around it.
- Complete photos are saved. If a new photo starts before the old one is complete, the old one
  is saved as a *partial* photo.
- Packets that arrived with a radio error are dropped: a damaged square would decode as
  garbage, while a missing one only lowers the resolution there.
- The satellite's stored test photos still use the older restart-marker JPEG packets, which the
  monitor also rebuilds.

## The ground station (monitor)

Start it on a PC with the receiver plugged in. It finds the USB port by itself and then:

- **Web dashboard** on port 8080, plus an automatic **public link** (through a Cloudflare
  tunnel) so others can follow the flight from their phones. It shows:
  - the live photo with a progress bar,
  - a telemetry table,
  - a 3D model of the satellite showing its orientation over a compass,
  - a map of the flight path (map tiles are cached for offline use),
  - charts of altitude, ascent rate, temperature, GPS satellites, radio signal strength
    (with good/weak/bad zones) and link quality,
  - a gallery of all photos and a log.
- **Link quality:** lost telemetry packets are counted from gaps in the satellite's sequence
  numbers, lost image data from the packet count each photo's packets carry.
- **Flight logs:** everything is saved per flight in `monitor/logs/` (telemetry as JSON lines
  and CSV, photo list, text log). Photos go to `monitor/images/`. After a restart within 6
  hours the monitor continues the same flight. Key 2 on the receiver, or `--new`, starts a new
  one.
- **SondeHub:** positions are uploaded to the SondeHub amateur balloon tracker (optional, see
  `monitor/sondehub.example.json`).

The receiver board's **Key 1** switches to telemetry only (LoRa), which is useful when the
balloon is far away and the image link has stopped working anyway.

## Running it

Each part is built and flashed from its own folder with:

```
cargo run --release
```

| Folder | Flashes / runs |
|---|---|
| `pocket-qube/` | Satellite, through an ST-Link (probe-rs) |
| `camera/` | Camera, through USB (espflash), then shows its log |
| `receiver/` | Receiver, through an ST-Link. Build it from inside this folder. |
| `monitor/` | Starts the ground station on the PC. Add `-- --new` for a new flight. |

Wiring between the satellite's STM32 and its modules is listed in
[connections.txt](connections.txt). Tool setup is described in [README.md](README.md).









