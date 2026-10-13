# Flextend Firmware

C3 firmware for the Flextend hand exoskeleton, running on the **STM32 Nucleo-G474RE**.
Plain C on the STM32Cube HAL, built and flashed with PlatformIO.

## Setup (once)

1. Install **Git**, **VS Code**, and the **PlatformIO IDE** extension in VS Code.
2. Install the **ST-LINK driver** ([STSW-LINK009](https://www.st.com/en/development-tools/stsw-link009.html)).
3. Clone the repo:
   ```
   git clone https://github.com/uakaritheii/Flextend-Firmware.git
   ```
4. In VS Code, **File → Open Folder** and open the cloned folder. The first time, PlatformIO
   downloads the toolchain automatically, which takes a few minutes. Versions are locked in
   `platformio.ini`, so everyone gets the same build.

## Build and flash

1. Connect the board through the **ST-LINK USB port** (top of the board). Use a data cable,
   not a charge-only one.
2. **Build:** ✓ in the bottom status bar (or `pio run`). Expect `[SUCCESS]`.
3. **Flash:** → in the status bar (or `pio run -t upload`). Expect `Verified OK`.

**What you should see right now:** the green LED **LD2** blinks about once a second.

## Troubleshooting

**"No ST-LINK detected"**: use a data cable in the ST-LINK port, and check the driver is installed.
