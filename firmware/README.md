# Firmware: MagisV2 for the Pluto drones

This folder holds the MagisV2 flight-controller firmware that runs on every drone ( Pluto 1.2 / Primus V5, STM32F303 ),
version **3.9.1**. All drones in the swarm must run the same build: the hardware stack checks the version over MSP and
refuses to fly a drone that reports another one ( `bridge.expected_fc_version` in `../hardware/config/hardware.yaml` ).

The upstream MagisV2 overview ( features, API, PlutoIDE, repository structure ) is in
[`MAGISV2_README.md`](MAGISV2_README.md); the change history is in [`CHANGELOG.md`](CHANGELOG.md).

| Path | Content |
|---|---|
| `src/main/` | Firmware source: main loop `mw.cpp`, flight control, sensors, drivers, MSP, targets |
| `src/main/API/`, `src/main/API-Src/` | User-facing C++ API headers and implementations |
| `PlutoPilot.cpp`, `PlutoPilot.h` | User code hooks ( `plutoInit`, `plutoLoop`, ... ) |
| `lib/` | Vendored upstream libraries ( CMSIS, STM32 peripheral library, VL53L0X / VL53L1X ) |
| `Makefile` | Build; `FW_Version` 3.9.1, `API_Version` 1.8.0 |
| `docs/` | Firmware and API documentation, development reference ( DMA / timer / pin maps, pipeline docs ) |
| `support/`, `tools/` | Flashing helpers, flight-log and build-warning tools |

Left out of this copy: build outputs ( `Build/` ), IDE settings ( `.vscode/`, `plutoide.ini` ), the STM32 datasheets
( `docs/fw-development-reference/datasheets/`, available from ST ) and the team's AI-assistant files.

## How the swarm uses the firmware

The swarm does not change the flight-control loop. The laptop sends RC sticks and commands over Wi-Fi with MSP, as the
Pluto app does; the firmware keeps attitude and altitude control, take-off, landing and the link-loss failsafe.
The exact protocol contract is in [`../hardware/docs/FIRMWARE_CONTRACT.md`](../hardware/docs/FIRMWARE_CONTRACT.md).

| Used by the swarm | Firmware side |
|---|---|
| RC sticks ( MSP 200 ): roll, pitch, throttle, yaw, AUX1-4 | Angle mode, altitude hold ( throttle stick = climb rate ), developer mode off |
| Take-off / land ( MSP 217: 1 = take-off, 2 = land ) | Firmware take-off to its set height, firmware LAND |
| Telemetry ( MSP 101, 108, 109, 110 ) | Armed state, attitude, altitude, battery |
| Version ( MSP 7 ) | `3.9.1` |
| Link loss | No RC for about 2.5 s: the drone lands by itself |

## Build and flash

The firmware builds with the `arm-none-eabi` GCC toolchain; the team builds, selects the target and flashes with the
PlutoIDE VS Code extension.

```bash
make TARGET=PRIMUS_V5          # the swarm drones; also PRIMUS_X2_v1, PRIMUSX2
make TARGET=PRIMUS_V5 memory   # flash / RAM use
make help                      # all targets
```

Flash the resulting image to every drone with PlutoIDE, then check each drone with
`python ../hardware/scripts/pluto_link_check.py <ip>`: it must report firmware `3.9.1`.
