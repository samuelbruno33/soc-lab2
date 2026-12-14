# SoC Architecture — Laboratory 2: Machine-to-Machine Communication

Bare-metal embedded firmware for the **STM32F4-Discovery (`STM32F407VGT6`)** developed for **Laboratory 2** of the *System-on-Chip Architecture* course at **Politecnico di Torino**.

The system implements a host-to-board serial command interface over **USB OTG (CDC Virtual COM Port)** to control software PWM generation, synthesized audio playback, 3-axis accelerometer sampling, user LEDs, and microcontroller low-power modes using an event-driven architecture (`ISR callbacks → volatile bitmask flags → main loop with WFI`).

---

## System Architecture & Peripherals

| Subsystem | Peripherals / Middleware | Description |
| :--- | :--- | :--- |
| **Host Serial Interface** | `USB_OTG_FS` (`USB_DEVICE` CDC) | Receives newline-terminated commands (`\n` / `\r`) of arbitrary length from the host PC and sends execution feedback or error messages. |
| **Software PWM & LEDs** | `TIM10` (APB2, 168 MHz) + `GPIO` | Generates a software PWM signal on `LED_BLINK` (`PD12`) by alternating two `ARR` values on update interrupts, supporting 3 preset frequencies and 3 duty cycles (25%, 50%, 75%), plus manual ON/OFF/toggle control. |
| **Button Pulse Measurement** | `PA0` (`EXTI0`) + `TIM2` (32-bit) | Measures the user button hold duration between rising and falling edges (`pwmman`) to dynamically reconfigure both the PWM frequency and the audio tone frequency. |
| **Audio Signal Generation** | `CS43L22` Codec (`I2C1` + `I2S3` + `DMA`) | Streams a stereo sinusoidal signal in circular DMA mode whose audible frequency scales proportionally with the active PWM frequency. Supports `mute` and `unmute`. |
| **3-Axis Accelerometer** | `SPI1` + ST BSP + `TIM11` (10 ms) | Periodically samples X, Y, and Z accelerations every 10 ms via `TIM11` interrupts and lights up the LED corresponding to the dominant axis (`PD13`, `PD14`, `PD15`). |
| **Low-Power Management** | `PWR` (`Sleep`, `Stop`, `Standby`) | Defaults to **Sleep mode** (`WFI`) in the main loop when no ISR flags are pending. Supports **Stop mode** (woken via User Button `EXTI0` with clock/peripheral restoration) and **Standby mode** (woken via Reset button). |

---

## Hardware Pinout & Timer Configuration (`SYSCLK = 168 MHz`)

### GPIO Mapping
* **`PD12` (`LED_BLINK` — Green):** Software PWM output or manual LED control.
* **`PD13` (`LED_ACC_X` — Orange):** Dominant X-axis acceleration indicator.
* **`PD14` (`LED_ACC_Y` — Red):** Dominant Y-axis acceleration indicator.
* **`PD15` (`LED_ACC_Z` — Blue):** Dominant Z-axis acceleration indicator.
* **`PA0` (`USER_BTN` — Blue Button):** `GPIO_EXTI0` configured on both Rising and Falling edges (manual LED toggle, `pwmman` duration measurement, and Stop mode wakeup).

### Hardware Timers
* **`TIM10` (APB2 @ 168 MHz, 16-bit):** `PSC = 16799` ($10\text{ kHz}$ tick, $0.1\text{ ms}$ resolution), auto-reload preload disabled for immediate duty-cycle updates via alternating `ARR` values.
* **`TIM11` (APB2 @ 168 MHz, 16-bit):** `PSC = 16799`, `ARR = 99` ($10\text{ ms}$ periodic interrupt for accelerometer polling).
* **`TIM2` (APB1 @ 84 MHz, 32-bit):** `PSC = 8399` ($10\text{ kHz}$ tick, $0.1\text{ ms}$ resolution), free-running counter (`ARR = 0xFFFFFFFF`) for button press duration capture.

---

## Serial Commands

Commands can be sent from any serial terminal connected to the STM32 Virtual COM Port (terminated by `\n` or `\r\n`):

| Command | Category | Action |
| :--- | :--- | :--- |
| `changefreq` | PWM / Audio | Cycles the PWM frequency across 3 presets (*slow*, *medium*, *fast*) and updates the proportional audio sine frequency. |
| `changedut` | PWM | Cycles the PWM duty cycle across `25%`, `50%`, and `75%`. |
| `pwmman` | PWM / Audio | Arms manual frequency configuration: pressing and releasing `USER_BTN` sets the new PWM period (and scaled audio frequency) from the hold duration. |
| `ledpwm` | LED Control | Switches `LED_BLINK` (`PD12`) to PWM-driven mode. |
| `ledman` | LED Control | Switches `LED_BLINK` (`PD12`) to manual mode (controllable via PC commands or `USER_BTN` toggle). |
| `ledon` | LED Control | Turns `LED_BLINK` ON (in manual mode). |
| `ledoff` | LED Control | Turns `LED_BLINK` OFF (in manual mode). |
| `accon` | Accelerometer | Enables 10 ms accelerometer sampling (`TIM11`) and axis LED indication. |
| `accoff` | Accelerometer | Stops `TIM11` sampling and turns off all accelerometer LEDs. |
| `mute` | Audio | Mutes the `CS43L22` audio codec output. |
| `unmute` | Audio | Unmutes the `CS43L22` audio codec output. |
| `stop` | Low Power | Stops audio/peripherals and enters **Stop mode** (`WFI`). Press `USER_BTN` to wake up and restore system state. |
| `standby` | Low Power | Enters **Standby mode** (1.2V domain powered off). Press the **Reset** button to restart the firmware. |

---

## Repository Structure

```text
├── Inc/                  # Application headers, HAL/USB configs, and BSP headers
├── Src/                  # Firmware source files (main.c, peripheral init, ISRs, CS43L22 & MEMS drivers)
├── stm32f4disc.ioc       # STM32CubeMX hardware configuration file
└── platformio.ini        # PlatformIO build & upload configuration (disco_f407vg)
```

---

## Build & Flash

The project is configured for **PlatformIO** using the `stm32cube` framework with CubeMX directory layout (`include_dir = Inc`, `src_dir = Src`).

```bash
# Build the firmware
pio run

# Flash to the STM32F4-Discovery via ST-Link
pio run -t upload

# Generate compile_commands.json for clangd / IDE indexing
pio run -t compiledb
```

If hardware peripherals are modified in `stm32f4disc.ioc` via **STM32CubeMX**, regenerate the initialization code using `stm32pio`:

```bash
stm32pio init -d ./ -b disco_f407vg
stm32pio generate
```
