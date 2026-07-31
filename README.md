# NoFlyZone — UAV Route Planning Around Restricted Areas

Path planning for fixed-wing UAVs that must reach a target and return home
without ever entering a no-fly zone. The planner samples the flight area,
builds a probabilistic roadmap, searches it with A\*, smooths the result into a
flyable path, and exports the route in the three formats PX4 and
QGroundControl actually consume.

Built for the TEKNOFEST autonomous UAV competition, where flying into a
restricted zone is an instant disqualification.

![Planned route](docs/route.png)

*Grey mesh: the probabilistic roadmap. Orange discs: no-fly zones with their
safety buffer. Cyan: outbound route. Purple: return route, deliberately
routed around the other side. The blue polygon is the flight boundary with
its own edge buffer.*

## How it works

![Planning pipeline](docs/pipeline.png)


**1. Field definition.** Flight boundary and restricted circles are drawn in
QGroundControl and saved as a `.plan` file. `plan_parser` converts that into a
flat JSON the planner reads, so the operating area can be changed without
touching code.

**2. Obstacle inflation.** Every no-fly zone is buffered by a safety margin
before planning, so the aircraft keeps a configurable distance instead of
grazing the boundary. Area edges get their own buffer to stop routes from
hugging the border.

**3. Roadmap construction.** Random points are sampled inside the flight
polygon, rejecting anything that falls inside an inflated zone. Each sample is
connected to its *k* nearest neighbours to form a probabilistic roadmap (PRM).

**4. Search.** A\* runs over the roadmap with straight-line distance as the
heuristic, producing an outbound route to the goal and a separate return route
so the aircraft doesn't retrace the same corridor.

**5. Smoothing.** The raw A\* path is a polyline with sharp corners a
fixed-wing aircraft cannot follow. It's smoothed with a clamped uniform
B-Spline (`geomdl`), falling back to Chaikin corner-cutting when `geomdl`
isn't installed. Smoothed paths are re-checked against the obstacles, since
smoothing can cut a corner back into a restricted zone.

**6. Export.** The route is written as QGroundControl `.plan`, QGC WPL 110
`.waypoints`, and plain JSON — and can be uploaded straight to a vehicle over
MAVSDK.

## Install

```bash
git clone https://github.com/Ugurhandasdemir/NoFlyZone.git
cd NoFlyZone
pip install -r requirements.txt
```

`numpy`, `shapely` and `matplotlib` are required. `geomdl` is optional
(B-Spline smoothing degrades to Chaikin without it) and `mavsdk` is only
needed to upload missions to a vehicle.

## Usage

### Plan a route — no simulator needed

```bash
# Built-in sample area
python scripts/plan_route.py

# Your own area, exported from QGroundControl
python noflyzone/plan_parser.py missions/atolye.plan examples/my_field.json
python scripts/plan_route.py --field examples/my_field.json --out output
```

Options: `--buffer` sets the safety margin in degrees, `--no-plot` skips the
matplotlib window (useful in CI or over SSH).

Outputs land in `output/`:

| File | Format | Use |
| --- | --- | --- |
| `mission.plan` | QGroundControl | Open directly in QGC |
| `mission.waypoints` | QGC WPL 110 | Mission Planner / ArduPilot |
| `smooth_route.json` | JSON | Downstream tooling |

### Fly it in simulation

Start PX4 SITL first, then:

```bash
python scripts/run_mission.py --field examples/my_field.json --altitude 100
```

The script reads the vehicle's current position over MAVSDK, plans from
*there* rather than from a hardcoded origin, uploads the mission, and monitors
progress. `--once` disables the repeating mission loop.

## Layout

```
noflyzone/
  planner.py       PRM + A* planner, smoothing, export (.plan/.waypoints/.json)
  mission.py       MAVSDK connection, mission upload, progress monitoring
  plan_parser.py   QGroundControl .plan → planner JSON
scripts/
  plan_route.py    Plan and visualise offline
  run_mission.py   Plan and upload to PX4/MAVSDK
missions/          Sample QGroundControl .plan files
examples/          Sample parsed field definitions
```

## Notes and limitations

- Coordinates are handled in **(longitude, latitude)** order throughout, which
  is the opposite of how QGroundControl displays them. `plan_parser` does the
  conversion; keep the convention in mind when extending the code.
- Distances use a flat-earth approximation (`1° ≈ 111325 m`). That is accurate
  enough over a competition field of a few hundred metres, but not for
  long-range planning.
- PRM is randomised, so successive runs produce different routes. Seed
  `numpy.random` if you need reproducible output.
- Altitude is constant across the mission; there is no terrain following.

## License

MIT — see [LICENSE](LICENSE).
