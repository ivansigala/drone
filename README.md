# FreeRTOS-Based Flight Controller for FRDM-MCXn947

## Project Overview

This project implements a **flight controller** for the FRDM-MCXn947 development board using NXP's MCXn947 ARM Cortex-M33 microcontroller. The system uses **FreeRTOS** for real-time task scheduling and runs the whole chain in one firmware image: radio control input, IMU and range sensing, altitude estimation, a sliding-mode attitude and altitude controller, per-motor speed control and DShot motor commands with ESC telemetry feedback.

![The first prototype on the bench](docs/prototype_v1.jpg)

The drone was built for the Automatic Control course at ITESO: a quadcopter meant to fly a list of GPS coordinates over the university's car park while a camera sends video to a ground station. [`docs/modelling_and_control.md`](docs/modelling_and_control.md) has the modelling, the controller design, the simulations and the sensor measurements behind the firmware.

**Target Hardware:**
- **MCU:** NXP MCXn947 (Cortex-M33, dual-core capable)
- **Development Board:** FRDM-MCXn947
- **Custom board:** a 40 × 40 mm flight controller for the same MCU is in [`hardware/flight_controller/`](hardware/flight_controller/) (designed and checked, not built yet; the firmware has not been ported to it)
- **Motors:** 4× DShot-capable ESCs with telemetry feedback
- **IMU:** BNO085 (SH-2 protocol over SPI)
- **Range sensor:** VL53L0X, read through an ESP32-C3 bridge (ESP-NOW → SPI slave)
- **Receiver:** FlySky FS-iA6B (iBus)

---

## Architecture Overview

### System Design

The flight controller is built on a **task-based architecture** using FreeRTOS, with five concurrent tasks:

```
LPTMR ISR (400 Hz)
    └─> DSHOTGeneratorTask      sends a DShot frame to all 4 motors, requests telemetry from one

DMA completion (LPUART)
    ├─> RCParserTask            parses the receiver frame → s_latest_rc
    └─> ESCTelemetryTask        decodes ESC telemetry → motor speed

IMU interrupt (BNO085 HINT pin)
    └─> SensorTask              services the IMU, reads the range sensor, runs the altitude Kalman filter

FreeRTOS tick (100 Hz)
    └─> ControlLoopTask         sliding-mode controller → motor speed targets → speed PID → s_motor_cmd
```

### Control Chain

```mermaid
graph LR
    RC["RC receiver<br/>FS-iA6B"] -->|roll, pitch, height references| SMC
    IMU["BNO085<br/>rotation vector, gyro,<br/>linear acceleration"] -->|attitude and rates| SMC
    IMU -->|vertical acceleration| KF["Altitude Kalman filter<br/>z, dz, accel bias"]
    VLX["VL53L0X range<br/>via ESP32 bridge"] -->|height measurement| KF
    KF -->|z, dz| SMC["Sliding-mode controller<br/>altitude + roll, pitch, yaw"]
    SMC -->|4 motor speed targets| PID["Speed PID × 4"]
    TEL["ESC telemetry<br/>eRPM"] -->|measured speed| PID
    PID -->|throttle| DSHOT["DShot600<br/>4 ESCs"]
    DSHOT --> TEL
```

### The Five Tasks

#### 1. **RCParserTask** - Radio Control Receiver
- **Purpose:** Parses incoming RC frames from an FS-iA6B receiver
- **Protocol:** UART-based binary protocol (32-byte frames, 115.2 kbaud)
- **Key Features:**
  - Non-blocking reception via DMA (LPUART + eDMA)
  - CRC validation for frame integrity
  - ISR-based notification system (DMA completion triggers task)
  - Handles all 14 RC channels from the receiver
  - Automatically resynchronizes on corrupted frames
- **Data:** `fs_ia6b_channels_t` containing 14-channel (CH1-CH14) PWM values (800-2200 µs)
- **Status:** ✅ Fully implemented and tested

#### 2. **DSHOTGeneratorTask** - Motor Control
- **Purpose:** Sends DShot protocol commands to 4 electronic speed controllers (ESCs)
- **Protocol:** DShot600 (600 kbps) via PWM
- **Key Features:**
  - Timed at 400 Hz (every 2.5 ms) via LPTMR interrupt
  - Every tick sends a frame to all four motors with the throttle computed by the control loop
  - Requests telemetry from one motor per tick, cycling 0→1→2→3, and only once the previous response has resolved
  - DMA-driven PWM signal generation
- **Motor Structure:** `dshotMotor_t` per motor (control + feedback)
- **Status:** ✅ Fully implemented

#### 3. **ESCTelemetryTask** - Motor Telemetry Decoder
- **Purpose:** Receives and parses telemetry data from ESCs
- **Protocol:** DShot telemetry (10-byte frames at 115.2 kbaud UART)
- **Key Features:**
  - Non-blocking DMA-based UART reception
  - CRC8 validation for frame integrity
  - **Motor ID pairing:** the generator task records which motor it asked (`s_pending_motor_id`), so each frame is stored in the right motor struct
  - Extracts: temperature (°C), voltage (centivolts), current (centiamps), power consumption (mAh), eRPM
  - Converts eRPM to mechanical speed (rad/s) for the speed loop
- **Status:** ✅ Fully implemented

#### 4. **SensorTask** - IMU, Range Sensor and Altitude Estimation
- **Purpose:** Produces the attitude, angular rates, altitude and vertical speed the controller needs
- **IMU:** BNO085 over LPSPI + DMA, woken by the sensor's interrupt pin. Three reports at 100 Hz each: rotation vector, calibrated gyroscope and linear acceleration
- **Range sensor:** a VL53L0X on a second board (ESP32-C3), which publishes the latest distance as an SPI slave on LPSPI2
- **Altitude Kalman filter** (`kalman_z/`): state = altitude, vertical velocity and accelerometer bias. Predicted at 100 Hz from the IMU's linear acceleration rotated into the world frame, corrected with each range reading. Covariance update in Joseph form, CMSIS-DSP matrices
- **Status:** ✅ Implemented

#### 5. **ControlLoopTask** - Flight Control (100 Hz)
- **Purpose:** Turns pilot references and the state estimate into four motor commands
- **Outer loop:** a discrete **sliding-mode controller** (`drone_drivers/control/dynamics.c`) on an 8-state model: altitude, vertical speed, roll, pitch, yaw and their rates. It mirrors a Simulink reference model, so a tuning change there is ported by editing the macros in `dynamics.h`
- **Inner loop:** one **speed PID per motor** (`pid.c`, derivative on measurement, integrator clamp, error deadband of one telemetry step) closing the loop on the speed the ESC reports
- **Pilot references:** roll and pitch ±10°, height 0 to 0.20 m above the height at arming, yaw held at the heading at arming
- **Safety:**
  - CH7 is a hard motor-enable switch
  - Tilt failsafe: more than 10° of tilt disarms the motors and latches until the pilot cycles CH7
  - IMU watchdog: no IMU sample for 50 ms disarms the motors
  - Stale ESC telemetry for 50 ms drops that motor to minimum throttle
- **Status:** ✅ Implemented

---

## Modelling and Control Design

The controller was designed on a model before it was written in C. The full account, with plots, is in [`docs/modelling_and_control.md`](docs/modelling_and_control.md); in short:

- **Motors from measurements.** Each motor was driven with a throttle ramp and its speed recorded from the ESC telemetry; a second-order model was fitted to each. The four models settle in 61 to 69 ms and agree within about 2 %.
- **Airframe from its geometry.** A 0.6 kg "squashed X" frame, 107.7° between the front arms and 72.3° between the side arms, with its own thrust and torque mapping.
- **Sliding-mode control** on position and attitude, with a speed PID per motor underneath. In simulation it followed constant positions and a 1 m circle at 5 m height.
- **Sensor noise at rest.** The accelerometer's standard deviation is 0.011 to 0.020 m/s² per axis. The barometer's altitude has a standard deviation of 0.41 m and wanders by about 1.5 m; the altitude filter now uses the range sensor instead.

![Simulated path following a circular reference](docs/smc_circle_trajectory.png)

---

## Hardware & Peripheral Mapping

### Communication Interfaces (DMA-Enabled)

| Peripheral | Purpose | Protocol | DMA | Status |
|------------|---------|----------|-----|--------|
| **LPUART** | RC receiver input | iBus @ 115.2 kbaud | ✅ eDMA | ✅ Active |
| **LPUART** | ESC telemetry | DShot telemetry @ 115.2 kbaud | ✅ eDMA | ✅ Active |
| **LPUART4** | Debug / telemetry stream to MATLAB | Framed binary @ 115.2 kbaud | Interrupt-driven | Driver present, calls disabled in `main.c` |
| **LPSPI** | IMU (BNO085) | SH-2 over SPI | ✅ eDMA | ✅ Active |
| **LPSPI2** | Range sensor bridge (ESP32-C3 + VL53L0X) | SPI master, 16-byte messages | ✅ eDMA | ✅ Active |
| **LPSPI2** | Barometer (BME280) | SPI | - | Driver in `sensors/bme280/`, not built: the range sensor took over its bus |

### Control Interfaces

| Peripheral | Purpose | Frequency | Status |
|------------|---------|-----------|--------|
| **PWM** | DShot motor control (4×) | 600 kHz carrier | ✅ Active |
| **eDMA** | PWM pattern generation | N/A (driven by timer) | ✅ Active |
| **LPTMR** | Motor task timer, millisecond timestamps | 400 Hz | ✅ Active |

---

## Data Flow

### Shared State Between Tasks

| Data | Written by | Read by |
|------|-----------|---------|
| `s_latest_rc` (14 RC channels) | RCParserTask | ControlLoopTask |
| `s_roll`, `s_pitch`, `s_yaw`, `s_omega_x/y/z` | IMU callback in SensorTask | ControlLoopTask |
| Altitude and vertical speed (`kalman_z_get_*`) | SensorTask | ControlLoopTask |
| Motor speed from telemetry (`dshot_motor_omega_rad_s`) | ESCTelemetryTask | ControlLoopTask |
| `s_motor_cmd[4]` (DShot throttle) | ControlLoopTask | DSHOTGeneratorTask |
| `s_tilt_failsafe_latched` | IMU callback | ControlLoopTask |

Every shared field is a single 8-, 16- or 32-bit word, so each read and write is atomic on the Cortex-M33 and no mutex is used.

### Task Synchronization

- **Task notifications** via `vTaskNotifyGiveFromISR()` for low-latency wakeups (timer, DMA completion, IMU interrupt)
- **Telemetry pairing** through `s_pending_motor_id` and `s_response_in_flight`: a new telemetry request is only made after the previous response has arrived
- **Global motor state** through the shared `dshotSystem_t esc`

### Debug Stream

`mcxn_drivers/debug_uart_mcxn947.c` replaces `PRINTF` with a non-blocking framed stream on the board's USB serial port: `[0xAA][0x55][SEQ][ID][LEN][PAYLOAD][CRC8]`. It was used to stream motor speed against its setpoint and the altitude estimate to the MATLAB scripts in `matlab/` and `tools/matlab/`, which also holds the recorded motor telemetry (`.mat`). In this revision the stream is switched off: its calls in `main.c` are commented out.

---

## Initialization

1. `BOARD_InitHardware()`: clocks, pins, interrupt priorities
2. `rc_init()`: receiver LPUART + DMA
3. `dshot_init()`: PWM for 4 motors + telemetry UART
4. `timer_init()`: LPTMR at 400 Hz
5. Create the queues and the five tasks
6. `bno_08x_init()` and `vlx_init()`: IMU and range sensor bridge
7. `vTaskStartScheduler()`
8. `DSHOTGeneratorTask` runs the ESC startup sequence, then starts the timer; `SensorTask` initializes the Kalman filter and enables the IMU reports after the IMU's first reset

---

## Implemented Features

- [x] RC receiver integration (FS-iA6B, 14-channel IBUS protocol)
- [x] DShot600 motor control with PWM + DMA
- [x] ESC telemetry decoding (10-byte frame, CRC8 validation) and motor speed in rad/s
- [x] Non-blocking DMA-based UART I/O (RC & ESC)
- [x] IMU: BNO085 over SPI + DMA, rotation vector, gyroscope and linear acceleration at 100 Hz
- [x] Range sensor through an ESP32-C3 bridge
- [x] Altitude Kalman filter (altitude, vertical speed, accelerometer bias)
- [x] Sliding-mode controller for altitude, roll, pitch and yaw at 100 Hz
- [x] Speed PID per motor on ESC telemetry
- [x] Failsafes: kill switch, tilt latch, IMU watchdog, stale telemetry
- [x] Framed debug stream driver and MATLAB plotting scripts (stream disabled in this revision)

### Not in This Branch

- [ ] Horizontal (X/Y) position control: the model was reduced to altitude and the three Euler angles
- [ ] Barometer in the loop: the BME280 driver is in the repository but not built
- [ ] Drivers that live on the `SensorTask` branch: BMP581 barometer, GPS, INA219 current sensor, VL53L0X direct, I2C
- [ ] The hardware-in-the-loop test on `hil_branch`

---

## Data Structures & Protocol Flow

### Data Structure Hierarchy

```mermaid
graph TB
    ROOT["🚁 dshotSystem_t<br/>(Global ESC System)"]
    
    ROOT --> UART["uart_ctrl_t<br/>(Telemetry UART)"]
    ROOT --> M0["dshotMotor_t<br/>Motor 0"]
    ROOT --> M1["dshotMotor_t<br/>Motor 1"]
    ROOT --> M2["dshotMotor_t<br/>Motor 2"]
    ROOT --> M3["dshotMotor_t<br/>Motor 3"]
    
    M0 --> TELEM0["dshotTelemetry_t<br/>(Feedback)"]
    M0 --> CTRL0["dshotControl_t<br/>(Commands)"]
    M0 --> DMA0["dma_ctrl_t<br/>(PWM buffer)"]
    M0 --> PWM0["pwm_ctrl_t<br/>(PWM config)"]
    M0 --> ID0["motor_id: 0"]
    
    M1 --> TELEM1["dshotTelemetry_t"]
    M1 --> CTRL1["dshotControl_t"]
    M1 --> DMA1["dma_ctrl_t"]
    M1 --> PWM1["pwm_ctrl_t"]
    M1 --> ID1["motor_id: 1"]
    
    M2 --> TELEM2["dshotTelemetry_t"]
    M2 --> CTRL2["dshotControl_t"]
    M2 --> DMA2["dma_ctrl_t"]
    M2 --> PWM2["pwm_ctrl_t"]
    M2 --> ID2["motor_id: 2"]
    
    M3 --> TELEM3["dshotTelemetry_t"]
    M3 --> CTRL3["dshotControl_t"]
    M3 --> DMA3["dma_ctrl_t"]
    M3 --> PWM3["pwm_ctrl_t"]
    M3 --> ID3["motor_id: 3"]
    
    TELEM0 --> TEMP["temperature_u8"]
    TELEM0 --> VOLT["voltage_cv_u16"]
    TELEM0 --> AMP["current_ca_u16"]
    TELEM0 --> MAH["consumption_mah_u16"]
    TELEM0 --> RPM["erpm_u16"]
    TELEM0 --> VAL["valid_b"]
    
    CTRL0 --> THROT["throttle_u16"]
    CTRL0 --> TREQ["requestTelemetry_b"]
    
    style ROOT fill:#ff9999
    style M0 fill:#99ccff
    style M1 fill:#99ccff
    style M2 fill:#99ccff
    style M3 fill:#99ccff
    style TELEM0 fill:#99ff99
    style CTRL0 fill:#ffff99
```

### Protocol Communication Layers

```mermaid
graph LR
    subgraph RC["🎮 RC Receiver Path"]
        RC_HW["Receiver<br/>FS-iA6B"]
        RC_UART["LPUART + DMA<br/>115.2 kbaud"]
        RC_BUF["g_rc_rxBuffer<br/>32 bytes"]
        RC_PARSE["rc_parse_frame()"]
        RC_DATA["fs_ia6b_channels_t<br/>14 channels"]
    end
    
    subgraph MOTOR["⚙️ Motor Control Path"]
        THROTTLE["Throttle<br/>0-2047"]
        DSHOT_PKT["dshot_prepare_packet()"]
        DMA_BUF["dma_buf[18]<br/>PWM pattern"]
        DMA_TX["eDMA<br/>DShot600"]
        MOTOR_HW["Motor 0-3<br/>ESCs"]
    end
    
    subgraph ESC["📊 ESC Telemetry Path"]
        ESC_HW["ESC Response<br/>DShot Packet"]
        ESC_UART["LPUART + DMA<br/>115.2 kbaud"]
        ESC_BUF["g_esc_rxBuffer<br/>10 bytes"]
        CRC_CHK["get_crc8()<br/>validate"]
        TELEM_DATA["dshotTelemetry_t<br/>5 metrics"]
        MOTOR_STRU["esc→motorX<br/>.dshot_telemtry"]
    end
    
    RC_HW --> RC_UART
    RC_UART --> RC_BUF
    RC_BUF --> RC_PARSE
    RC_PARSE --> RC_DATA
    
    THROTTLE --> DSHOT_PKT
    DSHOT_PKT --> DMA_BUF
    DMA_BUF --> DMA_TX
    DMA_TX --> MOTOR_HW
    
    MOTOR_HW --> ESC_HW
    ESC_HW --> ESC_UART
    ESC_UART --> ESC_BUF
    ESC_BUF --> CRC_CHK
    CRC_CHK --> TELEM_DATA
    TELEM_DATA --> MOTOR_STRU
    
    style RC fill:#e1f5ff
    style MOTOR fill:#fff3e0
    style ESC fill:#f3e5f5
```

## Data Structures

### Motor Control
```c
typedef struct dshotMotor_s {
    dshotTelemetry_t dshot_telemtry;  // Decoded feedback
    dshotControl_t   dshot_control;   // Throttle + telemetry request
    dma_ctrl_t       dma;              // DMA channel config
    pwm_ctrl_t       pwm;              // PWM output config
    uint8_t          motor_id;         // 0-3
} dshotMotor_t;

typedef struct dshotSystem_s {
    uart_ctrl_t      telemetry_uart;   // ESC telemetry UART
    dshotMotor_t     motor0;
    dshotMotor_t     motor1;
    dshotMotor_t     motor2;
    dshotMotor_t     motor3;
} dshotSystem_t;
```

### Radio Control
```c
typedef struct {
    RC_Channel_t CH1;   // Roll (right stick horizontal)
    RC_Channel_t CH2;   // Pitch (right stick vertical)
    RC_Channel_t CH3;   // Throttle (left stick vertical)
    RC_Channel_t CH4;   // Yaw (left stick horizontal)
    RC_Channel_t CH5;   // Mode (switch)
    // ... CH6-CH14 (additional channels)
} fs_ia6b_channels_t;
```

### ESC Telemetry
```c
typedef struct dshotTelemetry_s {
    int8_t temperature_u8;              // Temperature in °C
    uint16_t voltage_cv_u16;            // Voltage (centivolts) = V × 100
    uint16_t current_ca_u16;            // Current (centiamps) = A × 100
    uint16_t consumption_mah_u16;       // Energy consumption (mAh)
    uint16_t erpm_u16;                  // eRPM ÷ 100
    bool valid_b;                       // Last frame valid?
} dshotTelemetry_t;
```

---

---

## File Organization

```
├── main.c                          # Entry point, the five FreeRTOS tasks, failsafes
├── drone_drivers/
│   ├── control/                    # dynamics.c/.h (sliding-mode controller), pid.c/.h
│   ├── dshot/                      # DShot motor control & telemetry decoder
│   ├── rc/                         # FS-iA6B RC receiver parser
│   └── sensor_fusion/              # Standalone IMU + range + altitude filter integration (not built)
├── kalman_z/                       # Altitude Kalman filter
├── sensors/
│   ├── bno_08x/                    # BNO085 driver + SH-2 library
│   ├── vlx_esp32/                  # Range sensor bridge (SPI)
│   └── bme280/                     # Barometer driver (not built)
├── mcxn_drivers/                   # UART, SPI, PWM, DMA, GPIO, timer, debug UART for the MCXN947
├── matlab/, tools/matlab/          # Plotting scripts and recorded telemetry
├── hardware/flight_controller/     # Custom MCXN947 flight controller board (KiCad project, order files)
├── docs/                           # Modelling and control design, with plots and the prototype photo
│
├── CMakeLists.txt                  # Build configuration (NXP SDK)
├── CMakePresets.json               # Build presets (debug, release)
├── prj.conf, Kconfig               # Kernel and SDK configuration
└── frdmmcxn947_cm33_core0/         # Board-specific configs
```

---

## Prerequisites
- **NXP MCUXpresso IDE** v12.0+ or **VS Code** with CMake extension
- **FreeRTOS** kernel (included via MCUX SDK)
- **MCUXpresso SDK** for MCXN947

---

## Rates

| What | Rate |
|------|------|
| DShot frames to all four motors | 400 Hz |
| ESC telemetry | one motor per tick, each motor up to 100 Hz |
| IMU reports (rotation vector, gyroscope, linear acceleration) | 100 Hz each |
| Altitude filter prediction | 100 Hz |
| Control loop | 100 Hz |
| RC parser | event-driven, on DMA completion |

---

## References & Standards

- **DShot Protocol:** [Betaflight Dshot Spec](https://betaflight.com/docs/development/API/Dshot)
- **FS-iA6B Receiver:** FlySky iBus protocol
- **FreeRTOS:** [Kernel documentation](https://www.freertos.org/)
- **NXP MCXN947:** [Reference Manual](https://www.nxp.com/design/design-center/development-boards-and-designs/FRDM-MCXN947)
- **eDMA:** Enhanced Direct Memory Access for real-time I/O

---

## Author & License

**Author:** Diego Iván Sigala Sánchez  
**Modelling and controller design:** with Andres Padilla Camarena, Automatic Control course, ITESO  
**Created:** April 2026  
**Development Status:** Alpha  
**License:** MIT (see `LICENSE`)

---

## Safety & Disclaimer

⚠️ **WARNING:** This flight controller is under active development. **Do NOT use on actual aircraft without thorough testing and failsafe verification.** Ensure proper:
- PWM signal integrity (scope-verified)
- ESC response verification
- RC link failsafe behavior
- Motor rotation direction testing (on bench, without props)
- Emergency stop/disarm procedures

---
