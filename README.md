# CubeSat-AE | Vision-guided attitude control

**Avionics and Spacionics · MSc in Aerospace Engineering · University of Aveiro · 2026/27**
Course project supervised by Rodolfo Martins

A suspended cube looks for a dark dot on a light poster, turns towards it and tries to keep it in the camera frame. The ESP32-S3 runs the estimator, image processing and controller on board. The ground station sets the reference and records what happened. During autonomous tracking, the operator does not steer the wheels.

**Bench version** · Three reaction wheels · Optical control on Y and Z · ±2° per axis · Five-second lock before disturbance recovery

[Run the simulator](#run-the-simulator) · [Firmware](#build-the-firmware) · [Seven phases](#seven-development-phases) · [Live tests](#five-live-acceptance-tests) · [TMTC ICD](docs/TMTC_ICD.md)

![Ground station in simulation showing the camera, pointing errors, wheel speeds and gimbal](docs/ground-station-simulation.png)

*Simulation captured during the startup regression. The crosshair marks the measured point. The lower plots show pointing error and commanded versus measured wheel speed.*

## Run the simulator

From the repository root, use Python 3 and GCC. On Windows, the build helper also looks for MSYS2 GCC in the standard UCRT64 and MINGW64 directories.

```powershell
python -m pip install -r requirements.txt
python compilar_core.py
python iniciar_simulacao.py
```

The launcher starts the simulated cube and dashboard on localhost. Wait for calibration, then watch the error and wheel plots as TRACK acquires the point. In simulation, use the disturbance controls to compare the direction of wheel acceleration with the change in attitude. If UDP port 5000 is busy, use `python iniciar_simulacao.py --port 5001`. Both ends of that session use the selected port.

| Session | Entry point | What is real |
|---|---|---|
| Synthetic scene | `INICIAR_SIMULACAO.bat` | PC software, simulated sensors, dynamics and wheels |
| Webcam | Install [webcam dependencies](requirements-webcam.txt), then run `INICIAR_WEBCAM.bat` | Real camera image, simulated cube |
| Physical cube | `python groundstation/gs_app.py --host <cube-ip> --port 5000` | Onboard sensors, estimator and motor feedback. Replace `<cube-ip>` with the address assigned by the access point. |

The desktop launcher builds the scalar C library used by the simulator. The flight-style bench application uses a single three-axis `cc3_t` instance and a separate optical control path. Use [the firmware regression](sim/test_return25.py) to exercise that path on a PC. See [running instructions](COMO_EXECUTAR.md) and [earlier simulator versions](README_HISTORY.md).

## How the cube points

Accelerating a wheel transfers angular momentum to the body in the opposite direction. A wheel can keep spinning while the body holds still. The suspension introduces friction and a restoring torque if the centre of mass is offset. These effects matter when interpreting drift and wheel unloading.

The original teaching model uses one yaw wheel with pendular roll and pitch. The three-wheel rig measures X, Y and Z. The optical build uses **Y for vertical image error and Z for horizontal error**. X is monitored. A single dot supplies two pointing errors and leaves rotation around the line of sight unconstrained.

```mermaid
flowchart LR
    GS["Ground station"] <-->|"Wi-Fi / UDP / TMTC"| NET["comms_task"]
    subgraph ESP["XIAO ESP32-S3 Sense"]
        NET <-->|"commands and snapshots"| CORE["cc3_t attitude and target estimate"]
        CAM["camera_task"] --> DET["Centroid and capture time"]
        DET --> CORE
        CAM -->|"preview"| NET
        IMU["imu.c and battery.c"] --> CTRL["control_task 200 Hz"]
        CTRL <--> CORE
        CTRL --> OPT["TRACK and wheel checks"]
        OPT --> CAN["wheel.c and MCP2518FD"]
        CAN -->|"feedback"| CTRL
    end
    SENSOR["MPU and LIS3MDL"] -->|"I2C"| IMU
    LENS["OV5640"] --> CAM
    CAN <-->|"three CAN-FD buses"| MOT["moteus X, Y, Z"]
    MOT --> BODY["Reaction wheels and suspended body"]
    BODY --> SENSOR
    BODY -->|"change in view"| LENS
```

### Board and interfaces

Use the [three-CAN board definitions](firmware/main/board.h) to interpret the wiring. The introductory slides assign GPIO2 to the buzzer and GPIO4 to an interrupt. This board uses both for CAN chip selection.

| Device | Interface | Firmware responsibility |
|---|---|---|
| XIAO ESP32-S3 Sense | ESP-IDF, FreeRTOS, PSRAM | [Startup](firmware/main/app_main.c) checks NVS, creates the core mutex, initialises devices and checks task creation. |
| MPU-6050 or MPU-6500 and LIS3MDL | I²C at 100 kHz, SDA 5, SCL 6 | [IMU driver](firmware/main/imu.c) checks identity, maps sensor axes and reports sample availability. The gyro measures rate. Acceleration and valid magnetic readings constrain drift. |
| OV5640 | Camera interface and PSRAM | [Camera task](firmware/main/camera.c) supports 160×120 grayscale acquisition and compatibility modes. [Detection](core/src/target_detect.c) scores dark connected regions and estimates a centroid. |
| Three MCP2518FD controllers | SPI at 10 MHz, SCK 7, MISO 8, MOSI 9, CS 2/3/4 | [CAN driver](firmware/main/can_mcp2518fd.c) uses 1 Mbit/s arbitration and 5 Mbit/s data with BRS. Each axis has a separate bus, so each moteus can use ID 1. |
| Three moteus r4.11 controllers | CAN-FD | [Wheel interface](firmware/main/wheel.c) and [codec](core/src/moteus_proto.c) translate references, check faults and track feedback age per axis. The bench signs are +X, +Y and −Z. |
| Battery and alignment indicator | ADC1 channel 0 on GPIO1, active-high buzzer on GPIO44 | [Battery driver](firmware/main/battery.c) uses the 100 kΩ / 13 kΩ divider. [Buzzer](firmware/main/alignment_buzzer.c) requires valid IMU data and recent accepted vision when enabled. The bench uses the USB console to free GPIO44. |

### Tasks and timing

| FreeRTOS task | Core / priority | Data flow |
|---|---|---|
| `control_task` | 1 / 20 | Every 5 ms, read the IMU, sample the magnetometer every fourth cycle, combine feedback and call `cc3_step_with_imu()`. Apply the selected control path and update the wheels. Record cycle time and missed deadlines. |
| `comms_task` | 0 / 8 | Validate commands, return acknowledgements and send state at a default 20 Hz. |
| `camera_task` | 0 / 6 | Acquire and process frames, estimate capture time, submit observations and send previews. Actual frame rate depends on camera mode and lighting. |

The tasks use the same mutex when accessing the shared core. The camera supplies a timestamped direction. The estimator uses attitude history to account for motion during image latency. An unavailable IMU read carries an explicit invalid flag. Reusing an old sample as a new one would corrupt the estimate.

### What happens in TRACK

1. **Entry.** The live request checks IDLE, fresh camera data, valid IMU status and all three motor feedback bits. A manual wheel session prevents entry. The ground station must renew the optical TRACK lease from the same UDP endpoint within 1.2 s.
2. **Search.** With no target, the Y wheel follows a staged speed profile. The optical scan allows a delay before starting and pauses progression at excessive body rate. The Z axis coasts during the scan.
3. **Pointing.** Accepted detections provide angular errors relative to the aim. The [optical controller](firmware/main/track_pointing.c) applies corrections on Y and Z. Within **±2° on an axis**, the controller captures that wheel's measured speed. Once both axes have held for 2 s, references above 250 rpm in magnitude gradually decrease by 5 rpm/s towards that floor. The optional sound indicates image alignment, not completion of the hold test.
4. **Disturbance recovery.** After 5 continuous seconds aligned on both axes, the firmware remembers the attitude and refreshes it while centred. A displacement of at least 10° on Y or Z activates the return. The IMU supplies the direction back to the saved attitude. The test case is ±25°. The return expires 15 s after leaving alignment, and a new TRACK session clears the reference.
5. **Loss and stop.** A short loss of the dot can use the last optical direction for up to 3 s. Stale camera frames clear the extended return. Invalid IMU status, lost wheel feedback, sustained excessive rate or an expired lease can end TRACK. Wheel feedback must be less than 50 ms old. Check the stop reason and the feedback mask before interpreting a transition to IDLE.

### Fast passes during search

The [firmware](firmware/main/app_main.c) checks the larger absolute Y/Z body rate at the first accepted detection during a scan. At up to 0.120 rad/s (about 6.9°/s), the normal visual controller takes over. For a faster pass, the firmware saves the IMU attitude at or just before the latest accepted exposure. If the dot disappears, it suspends the next scan step and tries to return for up to 3 s. A brief high-speed sighting refreshes that reference. A slow sighting can hand control back to vision even at the edge of the frame.

The braking command during fast acquisition is capped at 0.018 N·m per braking axis. The 6,000 rpm wheel limit, sustained body-rate stop and separate five-second disturbance memory remain in place.

## Ground station and TMTC

[Ground station source](groundstation/gs_app.py) · [Python codec](groundstation/gs_protocol.py) · [Firmware endpoint](firmware/main/comms.c) · [Base ICD](docs/TMTC_ICD.md) · [XYZ extension](core/include/cc_proto3.h)

**Operação** shows the video, target, attitude, link and wheel plots. **FIXAR ALVO** requests TRACK and resets the aim to zero. For an offset, apply **Aplicar pontaria** afterwards. The scalar aim command sets the Z component. **STOP · IDLE** requests termination of active control. **Registar dados em CSV** records the session. The PC alignment sound and the physical buzzer are separate outputs.

The ESP32 joins a Wi-Fi access point as a station. The PC sends a valid command such as PING to UDP port 5000 to establish the telemetry destination. One incoming command occupies one datagram. Image previews may group several outgoing frames.

```text
A5 5A | payload length | type | sequence | payload (0..240 bytes) | CRC16 LE
```

The CRC covers length through payload, with polynomial `0x1021` and initial value `0xFFFF`. The ACK carries the command type, sequence and result. An ACK confirms handling of a request. Use subsequent telemetry to verify the response of the cube.

| Traffic | IDs and interpretation |
|---|---|
| State and vision | `0x01` scalar state, `0x02` detection, `0x03` preview chunks, `0x08` XYZ state. The XYZ payload contains version, IMU status, motor mask and three 52-byte records. A mask of 7 means X, Y and Z are valid. |
| Basic commands | `0x80` PING, `0x81` mode, `0x85` aim in degrees, `0x87` streams, `0x88` recalibration. The guarded live build limits ordinary mode requests to IDLE and TRACK. |
| Bench extensions | `0x8A` TRACK keepalive, `0x8C` manual wheel, `0x8D` stop reason, `0x8E` trace and `0x8F` buzzer. Availability depends on build options. |

**Protocol caveat.** The draft core header also assigns `0x8A` to `TC_SET_GAIN3`. The live firmware handles that ID as a zero-length keepalive before the generic core dispatcher. Do not rely on three-axis gain updates through that ID in this build. The [bench trace utility](groundstation/bench_trace.py) and CSV logs provide separate evidence for debugging.

## Build the firmware

Use an ESP-IDF 6.1 terminal with the ESP32-S3 tools installed. Start in a fresh checkout. The default profile simulates the wheels and still expects the embedded board for the sensor and camera interfaces.

```powershell
cd firmware
idf.py set-target esp32s3
idf.py menuconfig
idf.py build
```

In **Cubo**, configure the local Wi-Fi network and UDP port. Keep credentials in the local configuration. The output is `build/cube.bin`. A successful build establishes that the image links for the target. It does not measure sensor alignment, frame rate or physical stability.

### Reproduce the Y/Z bench build

This profile can actuate hardware. It uses [bench defaults](firmware/sdkconfig.track-bench) and the [live build options](firmware/main/CMakeLists.txt). The separate configuration file below prevents a prior simulated-wheel setting from silently taking precedence. Run from `firmware/` in PowerShell.

```powershell
$bench = @(
  '-B', 'build/yz',
  '-DIDF_TARGET=esp32s3',
  '-DSDKCONFIG=build/yz/sdkconfig',
  '-DSDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.track-bench',
  '-DCUBE_TRACK_LIVE=ON',
  '-DCUBE_TRACK_HORIZONTAL_ONLY=ON',
  '-DCUBE_TRACK_LIVE_AXES=6',
  '-DCUBE_TRACK_DARK_TARGET=ON',
  '-DCUBE_WHEEL_MANUAL=ON',
  '-DCUBE_BENCH_TRACE=ON'
)
idf.py @bench menuconfig
idf.py @bench build
```

Check the generated configuration before deployment. The hardware profile disables simulated wheels. The live and manual compile options enable guarded commands even when `CONFIG_CUBE_REAL_WHEEL_READ_ONLY=y`. Keep motor power isolated during programming. With the cube stationary, check boot logs, calibration, IDLE, image updates and wheel diagnostics before a supervised trial. Wi-Fi provides telemetry and commands. This build uses USB for programming.

## Seven development phases

The course brief describes seven firmware phases. Each row points to an implementation and a way to inspect it. A phase can span several commits.

| Phase | Function | Evidence to inspect |
|---|---|---|
| 1 · Inertial telemetry | Acquire gyro, acceleration and magnetic readings | [Sensor driver](firmware/main/imu.c), IMU status, attitude and magnetometer validity |
| 2 · Motor control | Send a wheel reference and read controller state | [Manual wheel handler](firmware/main/manual_wheel.c), [Ground Station controls](groundstation/gs_manual_wheels.py), requested and measured rpm, faults |
| 3 · Autonomous attitude | Estimate attitude and follow a reference | [Three-axis core](core/src/cube_core3.c), [SIL tests](core/tests/test_core3_sil.py). The optical bench profile restricts direct mode selection. |
| 4 · Camera acquisition | Timestamp frames and transmit a preview | [Camera task](firmware/main/camera.c), [UDP preview](firmware/main/comms.c), 40×30 preview versus the larger detection image |
| 5 · Target detection | Estimate the dot position and reject poor detections | [Detector](core/src/target_detect.c), [visual tests](sim/test_visual.py), accepted detections and signed angular errors |
| 6 · Autonomous centring | Search, correct, hold and recover | [Live control task](firmware/main/app_main.c), [optical controller](firmware/main/track_pointing.c), [return regression](sim/test_return25.py) |
| 7 · Offset pointing | Place the dot away from centre using a ground reference | [Aim command](groundstation/gs_protocol.py), [core adapter](core/src/cc_proto3.c). Compare the measured angle against the requested offset. |

## Validation and evidence

[Final report in Portuguese (PDF)](docs/report/CubeSat_AE.pdf) · [LaTeX source](docs/report/latex/CubeSat_AE.tex) · [Bench data and video slots](docs/report/README.md)

**15 December 2026.** The team observed tracking resume after a fast pass on the suspended cube. The [regression test](sim/test_return25.py) also checks braking with recorded body rates, reversal in both directions on Y and Z, slow handover, timeouts and the earlier ±25° cases. The CSV records detections but cannot establish continuous two-axis alignment.

**Model** tests the physics. **SIL** runs control code against simulated inputs. **PIL** requires a real processor connected to the simulated plant. **HIL** adds real sensor and actuator behaviour. Building or flashing an ESP32 image alone does not establish a PIL or HIL result.

Run the following checks from the repository root with GCC on PATH. The GUI tests can use `$env:QT_QPA_PLATFORM='offscreen'` in PowerShell.

```powershell
python compilar_core.py
python sim/test_protocol.py
python sim/test_startup.py
python sim/test_dashboard.py
python sim/test_visual.py
python sim/test_comms_proto3.py
python sim/test_can_driver_mock.py
python sim/test_can_offline.py
python sim/test_bench_trace.py
python core/build_core3.py --test
python core/tests/test_core3_sil.py
python sim/test_return25.py
```

**Physical bench test.** After the cube held the target for five seconds, the team verified on the suspended hardware that it returned to the target after a 25° disturbance. See the [firmware team's test notes](https://github.com/GVcnt251/CubeSat-AE/releases/tag/team-update-v0.1.0).

**Simulation.** The return regression runs the live control code with synthetic feedback. It imposes a 25° displacement over one second, releases the model at rest and exercises both signs on Y and Z with and without continuous vision. The eight cases entered the ±2° band with rate below 0.015 rad/s. The test assumes a single-axis inertia of 0.020 kg·m² and ideal torque response. It also checks the five-second timer, speed retention, return timeout and stop paths.

### Course demonstration levels

| Level | Measurement requested in the brief |
|---|---|
| 0 · Startup | Running software and a telemetry response |
| 1 · Wheel response | Provisional target of 3,000 rpm in under 0.5 s with less than 2% error, subject to confirmation |
| 2 · Attitude estimate | Error below 2° and drift below 2° per minute |
| 3 · Attitude step | A 45° step settling within ±1° |
| 4 · Vision | Detection on more than 98% of frames at 15 fps or faster |
| 5 · Autonomous acquisition | Centre from 30° in under 6 s |
| 6 · Robustness | Pass all five live tests below |

### Five live acceptance tests

For each run, record the firmware commit, profile, lighting, initial angle, timestamps, both image errors, detection validity, body rate, mode, wheel feedback and stop reason. Use the same time base throughout. Evaluate autonomous runs without manual steering.

| Test | Pass criterion | Evidence required |
|---|---|---|
| Acquisition | From 30° off target, centre in under 6 s | Release time and first confirmed entry into the band |
| Hold | Stay within ±2° for a full minute | Peak absolute error per axis over 60 s and any missing samples |
| Disturbance | Recover from approximately 20° in under 4 s | Measured displacement and elapsed time to reacquisition |
| Moving target | Follow a slowly moving poster without losing it | Time series of accepted detections, errors and tracking state |
| Occlusion | Resume autonomously after a 2 s obstruction | Visibility before, during and after the obstruction, with mode transitions |

The physical 25° test confirmed recovery. The course criterion also requires a measured recovery time below 4 s after an approximately 20° disturbance. That timing result remains to be documented. Earlier observations are in the [problem report](CubeSat_AE_Relatorio_de_Problemas.md) and [test report](docs/RELATORIO_ENSAIOS_CUBESAT.md). Keep the original trace with each reported result.
