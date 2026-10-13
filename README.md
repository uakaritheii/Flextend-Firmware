# Flextend Firmware

C3 firmware for the Flextend hand exoskeleton, running on the **STM32 Nucleo-G474RE**.
Plain C on the STM32Cube HAL, built and flashed with PlatformIO.

**Current state:** blink test (SC3.2) to prove the build → flash → run cycle works.

## Setup (once)

1. Install **Git**, **VS Code**, and the **PlatformIO IDE** extension in VS Code.
2. Install the **ST-LINK driver** ([STSW-LINK009](https://www.st.com/en/development-tools/stsw-link009.html)).
3. Clone the repo:
   ```
   git clone https://github.com/uakaritheii/Flextend-Firmware.git
   ```
4. In VS Code, **File → Open Folder** and open the cloned folder. The first time, PlatformIO
   downloads the toolchain automatically, which takes a few minutes.

## Build and flash

1. Connect the board through the **ST-LINK USB port** (top of the board). Use a data cable,
   not a charge-only one.
2. **Build:** ✓ in the bottom status bar (or `pio run`). Expect `[SUCCESS]`.
3. **Flash:** → in the status bar (or `pio run -t upload`).

**Expected result:** the green LED **LD2** blinks about once per second.

## Toolchain versions

Pinned in `platformio.ini`, so everyone builds with the same versions.

| Package | Version |
|---|---|
| PlatformIO platform `ststm32` | 20.0.0 |
| STM32CubeG4 framework | 1.6.3 |
| ARM GCC | 7.2.1 (`toolchain-gccarmnoneeabi` 1.70201.0) |

## Files

```
platformio.ini      Board, framework, pinned versions, ST-LINK settings
src/main.c          Blink program
src/stm32g4xx_it.c  Interrupt handlers (SysTick drives HAL_Delay)
```

## Pins in use

| Pin | Function |
|---|---|
| PA5 | LD2 user LED (output) |

## Troubleshooting

| Problem | Fix |
|---|---|
| "No ST-LINK detected" | Use a data cable in the ST-LINK port; check the driver is installed. |
| Flashes but LED stays off | Check that the GPIOA clock is enabled and the pin is PA5. |
| LED turns on once, never blinks | `SysTick_Handler` must call `HAL_IncTick()`. |

Tested on Windows 11. Last clean-clone test: TBD.
