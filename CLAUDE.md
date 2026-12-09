# Astrolab v5 firmware

Firmware for a battery-powered motorized table that opens and closes, controlled from Apple HomeKit and from two buttons on the table. ESP32 + HomeSpan, built with PlatformIO (Arduino framework).

`README.md` is the user-facing doc (LEDs, configuration mode, battery levels, serial commands). Keep it in sync when behaviour changes.

## Working on this project

- **Nothing can be tested from here.** There is no test suite and the motor logic depends on the real table. The workflow is: change, build, the user flashes over USB and pastes the serial log. Say clearly what is built versus what has been run on the table.
- **Tune from logs, not from guesses.** Every stall and speed value in the code was set from measured logs. When a value needs changing, ask for a log of the move (the `MOTOR:` lines) before picking a number.
- **The user flashes the board.** Do not upload unless asked.
- **No git.** The project is not under version control. The pre-rework original is in `../Firmware_v5 copy/` (do not edit it). Suggest `git init` before large changes.

## Commands

PlatformIO is not on the PATH, use the full path:

```
~/.platformio/penv/bin/pio run                 # build
~/.platformio/penv/bin/pio run -t upload       # build + flash over USB
~/.platformio/penv/bin/pio device monitor      # serial monitor, 115200 baud
~/.platformio/penv/bin/pio run -t erase        # wipe flash (WiFi, pairing and stored position are lost)
```

Only one program can hold the serial port: close the monitor before uploading.

Serial commands are HomeSpan user commands and need an `@` prefix: `@b` battery, `@s` motor status, `@p <0-100>` set position without moving, `@v <20-100>` manual speed, `@t <num>` over-current stall limit, `@f <num>` flat-current stall range. `@v`, `@t` and `@f` are not saved across reboots.

## Hardware

Custom PCB (BOM in `../PCB/`), not a dev board, although `platformio.ini` uses the `az-delivery-devkit-v4` board definition.

- ESP32-WROOM-32E, CP2102N USB-serial (shows up as `/dev/cu.usbserial-*`)
- VNHD7012 H-bridge motor driver with MultiSense current output on GPIO35
- LM2596 5V buck + AMS1117 3.3V; 12V battery (7.5V empty, 12V full, about 13.3V on the charger)
- Battery voltage on GPIO39 through a 2.43k / 604 ohm divider (x0.199, inferred from the BOM, there is no schematic in the repo); charger detect on GPIO4 (HIGH = charger plugged in)
- Pin map is at the top of `src/main.cpp`. The OPEN/CLOSE button pins (21/19) are deliberately the reverse of what the original code named them, to keep the physical behaviour; do not "fix" them.

## Code layout

- `src/main.cpp`: pins, calibration constants, HomeSpan setup, serial commands, low-battery deep sleep.
- `lib/Motor/MotorDriver.h`: `MOTOR_DRIVER`. Owns the motor and the buttons in one FreeRTOS task (`motorTask`, 5 ms period). Speed profiles, position estimate, stall handling, timeouts.
- `lib/Motor/VNHSense.h`: `VNHSENSE`, stall detection from the current sense reading.
- `lib/Motor/MotorService.h`: thin HomeKit `WindowCovering` service.
- `lib/Battery/Battery.h`: battery reading task, HomeKit `BatteryService`, and the "Not Charging" contact sensor.

All library code is header-only and compiled through `main.cpp`.

## Design rules that must hold

- **Only the motor task touches the motor.** Other tasks talk to it through `requestTarget()`, `requestPosition()`, `setDefaultSpeed()`, `shutdown()` and read back with `takePositionChanged()` / `currentPos`. Never drive the pins or block in HomeSpan's `update()` / `loop()`: stall detection must keep running whatever HomeSpan is doing.
- **Nothing blocks.** No `delay()`-based moves. The only delay in the motor path is the 20 ms between setting direction and applying PWM.
- **The buttons always win**: any button press stops a HomeKit move; a HomeKit request while a button is held is ignored.
- **Every move has a way to end**: stall detection, target reached, button release, or timeout (30 s for full moves).
- **Position is an estimate** integrated from PWM and time (no encoder). A full open/close always runs to the end stop and resets it to 0 or 100. It is stored in NVS through the HomeKit characteristics.

## Stall detection (measured on the table)

The current reading cannot separate "moving" from "blocked" by level alone at low PWM, so there are two checks in `VNHSENSE`:

- **Over current**: 10 consecutive readings (200 ms) above `VNHSENSE_STALL` (2500). A blocked motor reads about 35 per PWM point: ~1750 at 50%, ~2850 at 80%, 3500-4095 at 100%. So this only works above roughly 75% PWM.
- **Flat current**: the last 25 readings (500 ms) stay within `VNHSENSE_FLAT` (30) and above 300. While the table moves the spread is 47-700; once blocked it is about 20. The window restarts on every PWM change, so this only works at steady PWM. It is what stops the table at the low arrival speeds.

Readings while moving are 180-1450 with the mechanism in good condition. Readings are ignored for the first second of a move.

## Speed and position calibration

- PWM is 20 kHz (5 kHz made the motor whistle at partial power). `LedPin(pin, level, freq)`: the second argument is the level, not the frequency.
- Travel time formulas come from `../Time_vs_PWM.xlsx` (2024), scaled by `TRAVEL_TIME_FACTOR_OPEN` (1.00) and `TRAVEL_TIME_FACTOR_CLOSE` (0.95). Last measured at 100%: 9.4 s to open, 8.8 s to close.
- **Travel time depends heavily on mechanical friction.** With a stiff mechanism it was 14.2 s / 12.3 s and the current doubled. If the table seems slow or the slow-down lands in the wrong place, have the user do a manual open and close and compare the time of the `stall detected` line.
- HomeKit full moves (tuned by the user, who is happy with the result):
  - Close: 35% to 100% over 6 s, slow down over the last 40% of estimated travel to 50%.
  - Open from closed: 40% to 100% over 6 s, full power until 8.4 s, then down to 37% over 5 s. Time-based because the position-based slow-down came too early. Opening from a part-open position uses the position-based slow-down.
- The last ~2 s of opening has a much higher load (reading jumps from ~350 to ~1000).
- Manual buttons: constant `MANUAL_PWM` (100%), no ramp. Partial HomeKit moves: constant speed until the estimated position reaches the target.

## Battery

- `VBATT_ANALOG_MAX` 2800 = 12V; `VBATT_ANALOG_MIN` 1700 = 7.5V. The 1700 is calculated from the divider, not measured.
- Below 0% with no charger: the motor refuses to start, and after 60 s the ESP32 parks the motor driver, turns the LEDs off and goes to deep sleep. It wakes on charger plug-in (ext0 on GPIO4) or every 10 minutes to re-check. The motor driver pins are held LOW in sleep and released at boot (`releaseSleepPinHolds()`): a held pin ignores `pinMode`/`digitalWrite`.
- Powered from USB without the battery, the board reads 0V and sleeps right after boot. Set `LOW_BATT_SLEEP_ENABLED` to 0 for bench work.
- "Not Charging" contact sensor opens at 90% or below with no charger, because HomeKit does not push notifications for battery level.

## Library versions

- PlatformIO platform `espressif32@^8.0.0` (Arduino-ESP32 core 3.3.x), HomeSpan `^2.1.8`. HomeSpan 2.x needs core 3.3.0 or later and the `min_spiffs.csv` partition table (1.9 MB app).
- In HomeSpan 2.x `HomeSpan.h` already provides `LedPin`; do not include `extras/PwmPin.h`.
- For HomeSpan or core API questions, check the installed sources in `.pio/libdeps/` rather than relying on memory.

## Open items

- `MOTOR_START_LOG_FOR_MS` is set to 60000 so the current is logged every 200 ms for the whole move. This was for tuning; set it back to a few seconds once tuning is finished.
- `VBATT_ANALOG_MIN` (7.5V) has not been checked against a multimeter.
- Deep sleep cannot cut the regulator, USB chip and driver standby current; a true 7.5V cutoff needs hardware.
- Pairing code and setup WiFi password live in `include/secrets.h` (git-ignored; `secrets.h.example` is the template). Never commit that file or put the values in anything published. After a fresh clone, copy the example to `secrets.h` before building.
