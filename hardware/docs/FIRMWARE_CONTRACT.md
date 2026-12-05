# Firmware contract

Board: Pluto 1.2 / Primus V5, as confirmed by the user. The local project's selected target is `PRIMUS_V5`. No MCU source change or flashing is part of this generated host package.

The host must match the exact image installed at Airlink. A version string is only a preliminary check, not evidence that EEPROM RC settings match. Save the image/configuration identity and bench results with the run.

| Contract | `local_v391` implementation |
|---|---|
| Transport | MSP v1 framing over each drone's TCP endpoint |
| RC | Command 200, eight little-endian unsigned 16-bit channels: roll, pitch, throttle, yaw, AUX1–4 |
| Discrete commands | Command 217; local parser reads two bytes. Value 1 TAKEOFF, 2 LAND |
| Firmware version | Local command 7: five ASCII bytes, e.g. `3.9.1`. Legacy command 3 (three numeric bytes) is also requested/decoded |
| Armed state | Command 101 status flags; ARM is the first active box bit in inspected source |
| Attitude | Command 108, signed roll/pitch in deci-degrees and yaw in degrees |
| Altitude | Command 109, signed cm altitude and signed cm/s vario |
| Battery | Command 110, 10-byte local millivolt/current/capacity/SOC/warning layout |
| Mode | Rx_ESP: AUX1=1500 HEADFREE; AUX2=1000 developer off; AUX3=1500 BARO; AUX4=1500 arm |
| Tilt mapping | RC expo/rate table and PID Rewrite `2*rcCommand` angle scaling; verify stored settings |
| Vertical mapping | Deadband 40; 500-count travel; 40 cm/s normal maximum climb and 30 cm/s descent; distinct firmware LAND profile |

`legacy_div4` is an explicit compatibility option, not an automatic fallback. It expects the older normal `deflection/4` climb mapping and seven-byte legacy battery reply. Set the verified command width/version and RC configuration. The upgraded climb-rate modulator delivers low average rates as bounded pulses outside the deadband, accumulating 20 mm travel before a pulse. This applies only to legacy_div4; local_v391 retains the deadband-subtracted mapping. Verify the actual response on the installed firmware.

Firmware LAND remains the terminal authority. The bridge does not change IMU measurements, write motors, run a competing attitude PID, or inject fictitious positions through MSP 216. The host's camera/formation loops stay outside the MCU. Receiver-loss behavior must be validated on the installed firmware, including loss during takeoff and interruption while RC sending would otherwise continue.

If custom MCU changes are subsequently required, supply a matching Primus V5 image/hash, protocol contract and recovery image through the organizer's approved flashing procedure. Container deployment alone cannot install it.
