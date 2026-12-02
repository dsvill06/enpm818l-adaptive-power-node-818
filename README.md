# ENPM818L — Adaptive Power Manager for a Motion-Triggered Sensor Node

**Course:** ENPM818L — Low Power Design for Embedded Systems  
**Author:** David Villavicencio  
**Platform:** STM32F401RE Nucleo-64 · ADXL345 Accelerometer · DFRobot SEN0291 Wattmeter · Arduino Uno

---

## Overview

This project implements and measures three firmware configurations for an interrupt-driven motion sensor node:

| Config | Strategy | Idle Current | Notes |
|--------|----------|-------------|-------|
| A | Always-on (baseline) | ~70 mA | MCU runs at 84 MHz continuously |
| B | Fixed Stop mode | ~52 mA | HAL_PWR_EnterSTOPMode between events |
| C | Adaptive (Stop + WFI + voltage policy) | ~52–59 mA | 2 s WFI active window after bursts; ODR reduces below 2.9 V |

All configs share the same event detection (ADXL345 activity interrupt on PA10/EXTI10), 5-sample XYZ capture, and UART logging. The B1 blue button cycles configs at runtime (A→B→C→A) without reflashing.

---

## Repository Structure

```
enpm818l-adaptive-power-node/
├── nucleo/                  # STM32CubeIDE project (key files only)
│   ├── Core/
│   │   ├── Src/
│   │   │   ├── main.c       # Application code — all three configs
│   │   │   └── adxl345.c    # ADXL345 HAL driver
│   │   └── Inc/
│   │       ├── main.h       # CubeMX-generated pin/peripheral definitions
│   │       └── adxl345.h    # ADXL345 register map and API
│   └── 818 Project.ioc      # STM32CubeMX project (regenerates HAL/startup)
├── arduino/
│   └── sen0291_bridge/
│       └── sen0291_bridge.ino  # Wattmeter reader + Nucleo UART forwarder
└── README.md
```

> **Note:** The full STM32CubeIDE project (Drivers/CMSIS, HAL sources, linker scripts) is not committed. Open `818 Project.ioc` in STM32CubeMX, generate code, then drop `main.c`, `adxl345.c`, and `adxl345.h` back into the generated project.

---

## Hardware

### Wiring

```
ADXL345 breakout → Nucleo-64
  VCC  → 3V3
  GND  → GND
  CS   → 3V3          (selects I2C mode)
  SDO  → GND          (I2C address 0x53; tie to 3V3 for 0x1D)
  SDA  → PB9 (D14)
  SCL  → PB8 (D15)
  INT1 → PA10 (D2)

Passive buzzer → PA8 (labeled MARKER in CubeMX)

DFRobot SEN0291 wattmeter (in series with supply)
  VIN+  → bench 5V supply
  VOUT− → Nucleo E5V (JP5 set to E5V)
  I2C   → Arduino Uno A4/A5

Arduino Uno bridge
  Pin 10 (SoftwareSerial RX) → Nucleo PA9 (USART1 TX, 3.3V logic)
  GND   → Nucleo GND
  USB   → host PC (115200 baud)
```

### Jumper Setting

Set Nucleo **JP5 to E5V** so power flows through the wattmeter, not the USB regulator.

---

## CubeMX / STM32CubeIDE Setup

1. Open **STM32CubeMX**, select board **NUCLEO-F401RE** → "Initialize peripherals to default".
2. Configure peripherals:
   - **I2C1** — Fast Mode 400 kHz, pins PB8/PB9
   - **PA10** — GPIO_EXTI10, Rising edge, No pull. Enable NVIC: *EXTI line[15:10] interrupts*
   - **PA8** — GPIO_Output, user label `MARKER`
   - **USART1** — Async 9600 8N1 (PA9 TX → Arduino bridge)
   - **USART2** — Async 115200 8N1 (PA2/PA3, ST-Link virtual COM — used when USB is connected)
   - **ADC1** — enabled (for VREFINT VCC measurement in Config C)
3. Generate code → open in **STM32CubeIDE**.
4. Copy `adxl345.c` → `Core/Src/`, `adxl345.h` → `Core/Inc/`
5. Replace the generated `Core/Src/main.c` with the one from this repo.
6. Build and flash (Run → Debug or Run as STM32 Application).

---

## Arduino Setup

**Sketch:** `arduino/sen0291_bridge/sen0291_bridge.ino`

**Library required:** `DFRobot_INA219` — install via Arduino Library Manager.

1. Open the sketch in Arduino IDE.
2. Select board: **Arduino Uno**.
3. Upload.
4. The Uno prints wattmeter readings prefixed `[W]` once per second and transparently forwards all bytes from Nucleo USART1.

---

## Running a Measurement Session

```bash
# 1. Start logging (from any directory)
script config_a_log.txt

# 2. Connect to the Arduino's USB port (find it with: ls /dev/cu.usb*)
cu -l /dev/cu.usbmodem<ID> -s 115200

# 3. Reset or re-power the Nucleo. You should see:
#    === Config A: always-on ===
#    ADXL345 0x53 ready. VCC=3304mV

# 4. Tap the sensor to generate events. You will see:
#    [STOP]                           ← MCU entering Stop (Config B/C only)
#    [WAKE]                           ← MCU exited Stop
#    EVT id=1 ts=1665ms n=5 peak=1400mg pol=1
#    [W] 5.01V  52.0mA  261.0mW      ← wattmeter reading

# 5. Press the blue B1 button to cycle configs: A → B → C → A

# 6. Disconnect when done
~.

# 7. Exit script
exit
```

The log file is saved in the directory where you ran `script`.

---

## Serial Output Format

```
HB                                      heartbeat every 5 s (confirms UART alive)
=== Config B: fixed Stop ===            printed on startup or config switch
ADXL345 0x53 ready. VCC=3304mV         I2C address and measured supply voltage
[STOP]                                  MCU entering Stop mode
[WAKE]                                  MCU exiting Stop mode
EVT id=7 ts=42831ms n=5 peak=1247mg pol=1   motion event record
STATE->HOLDOFF                          state machine transition
STATE->IDLE                             state machine transition
STATE->ACTIVE_WIN                       Config C: 2 s WFI active window started
STATE->IDLE (win expired)               Config C: window closed, back to Stop
[W] 5.01V  52.0mA  261.0mW             wattmeter: voltage, current, power
POL->LOW_V                              Config C: dropped to 12.5 Hz ODR
POL->NORMAL                             Config C: restored to 100 Hz ODR
```

**Event record fields:**
- `id` — monotonic event counter since reset
- `ts` — HAL_GetTick() at capture start (ms since boot)
- `n` — number of XYZ samples captured (nominally 5)
- `peak` — max acceleration magnitude across all samples (mg)
- `pol` — policy: 0=always-on, 1=fixed-stop, 2=adapt-normal, 3=adapt-low-v

---

## Measurement Results Summary

| Config | Idle Current | Idle Power | Active Spike | Detection Rate | Est. Battery Life* |
|--------|-------------|-----------|-------------|---------------|-------------------|
| A | 70 mA | 348 mW | 72 mA | 100% (48 events) | 24.3 h |
| B | 52 mA | 261 mW | 83 mA | 100% (16 events) | 32.7 h |
| C | 52 mA Stop / 59 mA WFI | 261 / 296 mW | 82 mA | 100% (34 events) | 32.1 h |

*2000 mAh cell, 85% usable. Measurement boundary includes ST-Link sub-board (~20–25 mA continuously).

---

## Key Design Decisions

- **AC-coupled activity detection** (`ACT_INACT = 0xFF`) prevents the 1 g gravity vector from permanently exceeding the inactivity threshold.
- **Phantom interrupt suppression** — `__HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_10)` and `motionFlag = 0` are called after `adxl_arm_activity()` at startup to discard the spurious EXTI edge that fires before the main loop.
- **Clock restore after Stop** — `SystemClock_Config()` re-locks the PLL from HSI, then `MX_I2C1_Init()` restores the 400 kHz I2C bus.
- **Dual UART** — USART2 (PA2, ST-Link) is used when USB is connected; USART1 (PA9, Arduino bridge) is used for power measurements with USB disconnected from the Nucleo.

---

## Dependencies

| Component | Version |
|-----------|---------|
| STM32CubeIDE | 1.14+ |
| STM32CubeMX | 6.9+ |
| STM32F4 HAL firmware pack | 1.28+ |
| Arduino IDE | 2.x |
| DFRobot_INA219 library | latest (Arduino Library Manager) |
