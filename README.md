[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-blue.svg)](https://www.gnu.org/licenses/gpl-3.0)

# DShot ESC Sync Manager - 4 Motor

ESP32-S3 firmware for reading RC PWM throttle input and driving four DShot ESC outputs in synchronized fashion.

## Status

⚠️ **Bench-tested prototype** — Use with caution. Always test with vehicle safely restrained.

## Features

- **ESP32-S3 target** (ESP-IDF 6.0.1+)
- **RC PWM throttle input** via RMT peripheral
- **Four synchronized DShot600 ESC outputs** via RMT TX
- **DShot throttle clamping** for safety (0-2047 range enforcement)
- **Neutral/failsafe handling** with configurable timeout
- **Forward and reverse support** using AM32 3D DShot behavior
- **Configurable throttle limits and slew rate control**
- **State machine** for STOP, FORWARD, BRAKE_REVERSE, REVERSE, and FAILSAFE

## Hardware

![Bench test setup](images/bench-setup.jpg)

- ESP32-S3 development board
  - **Note:** ESP32-S3 is required due to its improved RMT peripheral with 4 dedicated TX channels and better sync manager support for simultaneous multi-channel DShot output. The original ESP32's RMT peripheral has limitations when using 4+ synchronized TX channels.
- RC receiver with PWM output (tested with RadioMaster ER5C V2)
- Four DShot-capable ESCs (tested with AM32 firmware)
- Four BLDC motors
- Common ground between receiver, ESP32-S3, and ESC signal ground

### Pinout

| Function | GPIO |
|---|---:|
| RC throttle PWM input | GPIO8 |
| DShot ESC 1 | GPIO17 |
| DShot ESC 2 | GPIO18 |
| DShot ESC 3 | GPIO6 |
| DShot ESC 4 | GPIO7 |

*Note: GPIO pins can be changed in `main/dshot_esc_example_main.c`*

## Build

Requires ESP-IDF v5.0 or later (tested with v6.0.1).

```bash
idf.py build
idf.py flash -p /dev/ttyUSB0 monitor
```

Replace `/dev/ttyUSB0` with your serial port.

## Configuration

Key parameters are defined in `main/dshot_esc_example_main.c`:

- `RC_PWM_NEUTRAL_US` — Neutral throttle position (default: 1500 µs)
- `RC_PWM_DEADBAND_US` — Deadband around neutral (default: 75 µs)
- `DSHOT_THROTTLE_MIN` — Minimum forward DShot value (default: 110)
- `DSHOT_THROTTLE_TEST_MAX` — Maximum forward DShot value (default: 300)
- `DSHOT_REVERSE_MIN` — Minimum reverse DShot value (default: 1200)
- `REVERSE_ARM_TIME_MS` — Delay before reverse engages (default: 300 ms)

## Safety Notes

⚠️ **Read this before running:**

1. **Remove propellers/wheels** or keep the vehicle safely restrained during testing
2. DShot values above zero **will start motors** depending on ESC configuration
3. Always power ESCs from an appropriate battery or bench supply
4. Ensure all grounds (receiver, ESP32, ESC) are connected together
5. Test failsafe behavior before first use
6. This is prototype firmware — use at your own risk

## How It Works

### DShot Protocol

DShot is a digital ESC protocol that encodes throttle values as pulse widths:

- **DShot 0** = Stop
- **DShot 1-47** = Special commands (avoided in normal operation)
- **DShot 48-2047** = Throttle range

### AM32 3D Mode Reverse

This firmware assumes ESCs are running AM32 firmware configured for 3D mode:

- **DShot 48-1047** = Forward
- **DShot 1048** = Neutral (no rotation)
- **DShot 1049+** = Reverse

The firmware conservatively uses DShot 110-300 for forward and 1200-1300 for reverse.

### State Machine

1. **STOP** — Throttle at neutral, DShot 0
2. **FORWARD** — Throttle above neutral deadband
3. **BRAKE_REVERSE** — Reverse requested, but arming delay active (300 ms default)
4. **REVERSE** — Reverse engaged with slew-rate limiting
5. **FAILSAFE** — No valid RC signal received for 500 ms

## Troubleshooting

**Motors don't spin:**
- Check that ESC is receiving power and signal ground is connected
- Verify RC receiver is outputting PWM on the configured channel
- Check serial monitor output — RC PWM pulse width should change with transmitter input

**Motors spin at full power unexpectedly:**
- Check that `DSHOT_THROTTLE_MIN` and `DSHOT_THROTTLE_TEST_MAX` are appropriate for your ESCs
- Verify throttle clamping is working (negative values should not appear in monitor output)

**Reverse doesn't work:**
- Ensure ESCs are configured for 3D/bidirectional mode (AM32: set to 3D mode)
- Check that `DSHOT_3D_NEUTRAL` value (1048) matches your ESC's neutral point

## License

This project is licensed under the GNU General Public License v3.0 or later.

Files derived from Espressif ESP-IDF examples retain their original SPDX license headers (Apache-2.0). These are GPL-3.0-compatible and may be used as part of this GPL-3.0 project.

See `LICENSE` file for full license text.

## References

- [DShot ESC Protocol](https://github.com/betaflight/betaflight/wiki/Dshot)
- [AM32 ESC Firmware](https://github.com/AlkaMotors/AM32)
- [ESP-IDF Documentation](https://docs.espressif.com/projects/esp-idf/)

## Contributing

Contributions welcome! Please ensure:
- Code follows existing style
- Safety-critical changes are clearly documented
- Licensing remains GPL-3.0-or-later compatible
