# Evaluation day: command set

Everything runs from the hardware folder in **PowerShell**, with one tool: `scripts/swarm_ctl.py`. It never edits the
calibrated config; it writes `config/active.yaml`, and the container flies that file. Flying, landing and plots are on
the dashboard front page, http://localhost:8080.

## Once, before the day

```powershell
cd <path>\hardware                              # the folder with Dockerfile, config\, scripts\
docker build -t swarm-airlink:test .            # runs the unit tests; ends with "passed"
$env:AIRLINK_IMAGE = "swarm-airlink:test"       # image name swarm_ctl starts ( add to your PowerShell profile )
notepad config\fleet.yaml                       # each drone: ESP name, MAC, tag, in flying order
```

`config/fleet.yaml` lists the drones in the order they are used: `--drones 3` takes the first three. Take the MACs
from Windows Settings > Network & internet > Mobile hotspot ( "Connected devices" ). A drone with an empty `mac` is
found by its ESP name ( `ESP_51AF30` has a MAC ending `51:af:30` ).

## Each session ( window 1 )

```powershell
python scripts\swarm_ctl.py setup --base config\<your calibrated config>.yaml --drones 4 --mission line
python scripts\swarm_ctl.py check
python scripts\swarm_ctl.py start
```

1. `setup` takes the first N drones of the fleet, finds their current IPs by MAC, applies the mission settings and
   checks the geometry. It prints each drone as `tag 0 ESP_51AF30 192.168.137.211 port 23 open`.
2. `check` runs the config check and, for every drone, the link check: firmware version, battery ( at least 3.70 V ),
   round trip. It ends with `READY` or `NOT READY` and the reason.
3. `start` runs `check` again, then starts the container on `config/active.yaml`. Open http://localhost:8080.

## Camera ( window 2 )

```powershell
python scripts\swarm_ctl.py camera --camera 1
```

## Flying ( dashboard front page )

- Buttons: **Start line wave**, **Start circle wave**, **Start line → circle**, **Land all drones**.
- **Live flight** panel, one card per drone: link and telemetry age, firmware, battery ( volts, %, amps ), armed, tag
  tracked, roll / pitch / yaw, position and speed, and a check line ( link, firmware, battery, tag ).
- Live charts: trajectory top view with the reference, position x / y / z with the reference, velocity, roll / pitch /
  yaw, battery. Window 30 s / 60 s / 2 min / whole session; hover a chart for the values.
- Export: **PNG** on each chart ( drawn on white for the report ), **Save all charts**, **Export live CSV**, and after
  touchdown **Download run report + plots ( zip )**: the same report and `plots/` as below, plus the run's logs.

## After each flight

```powershell
python scripts\swarm_ctl.py report             # stops the container, report + plots, zip on the Desktop
python scripts\swarm_ctl.py start              # next flight ( the stack must restart after every landing )
```

## Changing things between flights

| To change | Command |
|---|---|
| Mission | `python scripts\swarm_ctl.py mission --mission circle` |
| Height, radius, circle speed | `python scripts\swarm_ctl.py mission --altitude 0.8 --radius 0.43 --omega 0.3` |
| Wave on / off | `python scripts\swarm_ctl.py mission --wave 0.1` ( `--wave 0` = off ) |
| Line spacing | `python scripts\swarm_ctl.py mission --spacing 0.8` |
| Number of drones ( 2-4 ) | `python scripts\swarm_ctl.py setup --drones 3` |
| Exactly these drones | `python scripts\swarm_ctl.py setup --tags 0,1,6` |
| New IPs after a hotspot reconnect | `python scripts\swarm_ctl.py ips` |
| One IP by hand | `python scripts\swarm_ctl.py ips --ip 6=192.168.137.217` |
| See the active settings | `python scripts\swarm_ctl.py show` or `status` |
| Stop everything | `python scripts\swarm_ctl.py stop` |

Each change is checked straight away ( `PASS` or the reason it is refused ). `setup --fresh` starts again from the base
config. `ips`, `check` and `setup` refuse to run while the container is running, because each drone takes one
connection: `stop` first.
