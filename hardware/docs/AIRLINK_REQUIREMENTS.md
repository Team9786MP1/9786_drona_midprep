# Organizer setup sheet

Prepared for the team's submission; no message or GitHub invitation has been sent automatically.

- Masked team identifier and booking reference: fill in without institute identity.
- Repository: a fresh masked repository with Dockerfile at its root. Give **OverLordPlutoMaster** collaborator access.
- Application: ROS 2 Humble, Python, OpenCV ArUco, browser webcam ingress, HTTP port 8080 and outbound TCP MSP.
- Build: `docker build -t swarm-airlink:2026-11-16 .`
- Preview: `docker run --rm --init -p 8080:8080 swarm-airlink:2026-11-16`; open localhost:8080 in the browser on the remote arena computer. No webcam device mapping.
- Hardware: four Pluto 1.2 / Primus V5 drones. Supply distinct drone IP addresses and TCP ports/routing, plus installed firmware identity and applicable stored settings.
- Camera: **one mount**, centred overhead, long image dimension along the 9 ft arena axis. Sandbox mounting height **9 ft / 2.7432 m**; final-evaluation maximum stated mounting height **10 ft / 3.048 m**. Measure the actual lens height/pose.
- Sandbox floor: **9 x 7 ft / 2.7432 x 2.1336 m**. Origin at centre, Z upward. Confirm the mount/arena orientation and measured vehicle clearance.
- Browser: access to the arena webcam, camera permission, `requestVideoFrameCallback`, and selected 1280 x 720 capture. Fixed focus, crop and zoom through calibration and testing. If manual focus is not supported by browser controls, configure it on the host.
- Markers: print and attach the supplied **docs/markers/markers.pdf** at actual size. Four 80 mm black-square drone tags (IDs 0–3, DICT_4X4_50), with 16 mm white margins retained. TOP faces the nose. Measure tag side and vertical body offset. Floor reference IDs 10–13 at surveyed, non-collinear positions; example positions are in config and must be replaced by measurements.
- Calibration equipment: a flat checkerboard of known square size; a measured elevated fixture for independent XYZ validation. Keep the camera mounted for capture/calibration/flight.
- Default planned task: radius 0.50 m, altitude 0.60 m, line spacing 0.64 m, transition peak 0.85 m. These settings accommodate the lower sandbox camera under nominal intrinsics; measured coverage decides readiness.
- Networking: container-to-drone connectivity on supplied TCP ports, normally 23. Browser HTTP enters mapped port 8080; no host networking dependency.
- Storage: persistent writable `/data` mount and ability to retrieve CSV, JSONL, video and report outputs. Raw video is capped around 250 MB per run.
- Onsite assistance: camera/marker setup, surveyed floor points, propeller-off protocol/axis/failsafe verification and supervised touchdown/recovery.
- Requirements must be communicated at least one working day before the booked session. Booking and remote access are organizer processes, not functions of this container.

Discord facts transcribed from the supplied 15 November messages: browser HTTP camera path; collaborator name/root Dockerfile; masked repository; one camera mount/marker PDF; sandbox 9 ft camera and 9 x 7 ft floor. Unanswered questions and the pictured audio attachment were not treated as additional requirements.
