# Validation of the 16 November update

The latest source integrates the team's updated 0.35 m separation support and selectable firmware profiles. The extended Airlink logger and profiled transport remain in place. Camera acquisition is through the browser and HTTP.

## Automated checks

The Dockerfile runs a colcon build, 17 regression tests and a ROS/HTTP integration smoke test. The tests cover firmware mapping and legacy low-rate pulses, heading transforms, sandbox mission entries, rectangular boundaries, camera coverage at the 9 ft sandbox height, stale/replayed/out-of-order frames, ArUco position recovery, tracking expiry, recording, MSP decoding and command expiry.

The integration test starts the real ROS nodes with links and flight disabled, loads the browser page/config, uploads synthetic marker JPEGs over HTTP, observes four valid tracks, verifies dropout invalidation and replay rejection, and checks that an unready mission start is rejected. No drone endpoints are contacted.

The marker PDF contains nine pages: eight printable marker sheets followed by a placement illustration. The eight marker sheets were rendered; their ArUco IDs and 80 mm black-square sides were checked at the rendering scale. The appended illustration was visually checked; it is not a printable marker sheet. JavaScript and Python syntax checks were also performed.

## Build environment limitation

The application build and tests were run using the existing local ROS Humble dependency image with `PREINSTALLED=1`. A separate build from the standard `ros:humble-ros-base-jammy` image was attempted but local disk space was exhausted. Only that failed build's temporary cache was removed. The clean-base build therefore remains unverified on this machine.

The submitted Dockerfile declares its dependencies and uses the standard public ROS base by default; the organizer does not need the local dependency image. Build it normally on a machine with sufficient free disk. The locally tested image based on the previous dependency image is for local validation; submit the masked source tree and build from its standard base for evaluation.

## Not established by these checks

Physical camera calibration, camera/driver buffering, lighting and marker visibility, actual IP routing, installed firmware/EEPROM matching, onboard takeoff response, axis signs, receiver-loss behavior, gains and flight performance require the booked hardware session. Coverage computed from the nominal placeholder lens is a planning estimate. Hardware readiness flags remain false until measured verification is complete.

The point-mass baseline uses the selected hardware geometry and limits, synthetic noisy positions and a simplified velocity plant. It is not Gazebo, a firmware test or physical flight evidence. Independent localization/drift results are explicitly unmeasured until real reference data and observations are supplied.

## Acceptance record

Record clean-base build and physical test evidence in [ACCEPTANCE_RECORD.md](ACCEPTANCE_RECORD.md). Pending items remain pending until supported by actual logs and measurements. The supplied firmware profile and example endpoints are not confirmed Airlink hardware settings.
