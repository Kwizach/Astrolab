# Astrolab Firmware

## Boot
When starting red LED will be on for 60 seconds.

## Device Configuration Mode
To put the table in configuration mode, set button to OFF for 4 seconds. LED will start to blink. Put the button back to ON.
If you put it back to OFF and ON the LED will start to blink twice, meaning you are in mode 2, if you do it again you will be in mode 3...

Once you are happy with the selected mode, set the button to OFF for 4 seconds to select that mode.

Here are the different modes:
1. **Exit** Device Configuration Mode.
2. **Reboot** the device.
3. Launch HomeSpan’s temporary **WiFi** network.
4. **Unpair** the device from Apple HomeKit.
5. **Erase** stored WiFi Credentials.

## Green LED
LED turns green when you open the table manually or through homekit

## Low battery
When the battery stays under the minimum voltage (`VBATT_ANALOG_MIN`) for 60 seconds and the charger is not plugged in, the table turns everything off (motor, LEDs, WiFi) and goes to deep sleep. It will show as "No Response" in HomeKit and the buttons will not work.

Plug the charger to wake it up.

Long before that, when the battery goes down to 90% and the charger is not plugged in, the "Not Charging" sensor of the table opens in HomeKit. It closes when the charger is plugged in. To get a notification on your iPhone, enable notifications for that sensor in the Home app (it needs a home hub, Apple TV or HomePod, when you are away).

When working on the bench powered by USB without the battery, set `LOW_BATT_SLEEP_ENABLED` to `0` in `src/main.cpp`, otherwise the board goes to sleep right after boot.

### Battery levels

The battery is empty at 7.5V (0%) and full at 12V (100%).

| What happens | Level | Battery voltage |
| --- | --- | --- |
| "Not Charging" notification (charger not plugged in) | 90% or below | about 11.55V |
| "Low battery" shown in HomeKit | below 70% | about 10.65V |
| Motor refuses to start, then shutdown after 60 seconds | 0% | 7.5V |
| Restart after a shutdown, without the charger | analog 1850 | about 8.1V |

### Battery calibration

The battery voltage is read through a divider (2.43kΩ / 604Ω, x0.199) on the ADC of the ESP32. The two reference values are in `src/main.cpp`:

| Constant | Value | Battery voltage |
| --- | --- | --- |
| `VBATT_ANALOG_MAX` | 2800 | 12V |
| `VBATT_ANALOG_MIN` | 1700 | 7.5V |

`VBATT_ANALOG_MIN` is calculated from the divider, it has not been measured, and the ADC of the ESP32 is only accurate to about ±0.2V on the battery. To check it, measure the battery with a multimeter and compare with the `analog` value given by the `@b` serial command. All the levels above follow these two constants.

## Serial commands

Open the serial monitor (115200 baud), type the command and press Enter. What you type is not shown on screen.

| Command | What it does |
| --- | --- |
| `@b` | show the battery status |
| `@s` | show the motor status |
| `@p 0` to `@p 100` | tell the table where it is, without moving it (0 = closed, 100 = open) |
| `@v 20` to `@v 100` | set the speed of manual moves (until reboot) |
| `@t 0` to `@t 4095` | set the stall over current limit (until reboot) |
| `@f 0` to `@f 4095` | set the stall flat current range, 0 = off (until reboot) |
| `?` | list all HomeSpan commands |
