# MowBite Planner for OpenMower (ROS 1 Noetic)

OpenMower plans every area through `/slic3r_coverage_planner/plan_path`. `mowbite_planner_ros1` answers that service
with the MowBite Planner instead: same request, same answer, so `mower_logic` and the app's preview (`mowing.plan`)
just use it. It runs in its own container next to OpenMower's.

## What you get on top

- **Forward-only turns.** OpenMower's FTC only drives forwards, so lanes are mowed in skip order (every k-th first)
  and every turn is a forward U-turn of `turn_radius`. Tight spots get a bulb, a smaller arc, a detour along the
  edge, or a pivot as the last resort.
- **The body check** with margins, see the [main README](../README.md#the-body-check-in-short).
- **Settings per area.** An area's `planner` property in the map takes any planner setting:

  ```json
  "properties": {"name": "Front", "type": "mow", "planner": {"fill_pattern": "crosshatch", "turn_radius": 0.3}}
  ```

  An obstacle's `margin` property (m) beats `obstacle_margin` for that one. A bad value there and the area gets no
  plan, the log says why. An area's `recorded_body` (`{"robot_width", "robot_front", "robot_rear", "robot_outline"}`,
  the body it was recorded with) counts for where the body was while recording; a mower larger than that mows it as
  far as it fits, `planner.plan` names the area in `body_hints`.
- **Areas in areas.** A mowing area inside another is mowed round like an obstacle and gets its own plan.
- **Narrow parts.** Where lanes would lie in a strip narrower than a U-turn, loops go on in there instead.
- **Clean stripes** (`headland_turns`) and **turning on the spot** (`turn_on_spot`), for all areas or per area.
- **Sensible drives.** The shortest way between parts of an area, also through other lawns, never over navigation
  areas or areas set to not mowable (the blade stays on). Parts with no way between them get their own paths.
- **Navigation areas next to a lawn.** The body may reach over the edge into one (the path stays on the lawn), so a
  bed close to that edge is mowed round. Where only a real edge is beyond, a slot too narrow for the body is closed
  if going round the bed leaves less unmowed. The blade stays off a navigation area; with `blade_over_navigation`
  the running blade may reach over it where the mower turns, goes round something or mows what was left, up to
  `blade_ahead` and half the blade past the lawn's line (0.275 m with `blade_ahead` 0.185 and an 18 cm blade; the
  settings page shows it for the mower's own).
- **Docking station.** Plans start on the loop next to it and end close to it.
- **Same map, same plan.** The plan never depends on where the mower is, so an interrupted mow resumes.

## Setup

Needs open_mower_ros 1.5.0 or newer (#363 for `OM_PLANNER=external`, #364 so `mower_map` keeps the extra area
properties; released 21 November 2026, image tags `1.5.0`, `1.5`, `latest`), or `edge`. The planner is built on
OpenMower's image: `OPENMOWER_VERSION` in its stack's `.env` is OpenMower's `VERSION` (default `latest`).

On OpenMowerOS v2, in this order. The planner has to answer before OpenMower drops slic3r: with `OM_PLANNER=external`
and no planner, `mower_logic` gives up after 60 s and starts again every 70 s, and the mower does nothing.

1. OpenMower on 1.5.0 or newer: `VERSION` in its `.env` (Dockge, stack `openmower`) `latest`, `1.5.0` or `edge`,
   restarted. Still with slic3r.
2. A stack of its own, e.g. `/opt/stacks/mowbite-planner/`, with [`compose.yaml`](compose.yaml) and in its `.env`
   `OPENMOWER_VERSION` as OpenMower's `VERSION`. It builds the planner on the mower from this repository, on top of
   OpenMower's image. `docker compose up -d` there (Dockge: Deploy) and
   wait until `docker logs -f mowbite_planner` says `MowBite Planner answers /slic3r_coverage_planner/plan_path`.
   With the mower docked and idle, and step 3 right after: till then the planner and OpenMower's slic3r run under the
   same node name (`slic3r_coverage_planner`) and push each other out.
3. Only then `OM_PLANNER=external` in OpenMower's `.env`, and OpenMower's stack restarted (`docker compose up -d`).
   OpenMower then doesn't start slic3r, the planner container starts again with it and answers.

Updating: the [MowBite Updater](https://github.com/mkaaaaaay/mowbite-updater) (part of MowBite) offers a new build
when this repository's `main` moved or OpenMower's image changed under it, and restarts the planner only when the image
changed. By hand: Update in Dockge (`docker compose up -d`: with `pull_policy: build` it builds the newest planner every
time, so starting it from Dockge needs the internet). After an OpenMower update too (`OPENMOWER_VERSION` as its new
`VERSION`), then `docker image prune -f && docker builder prune -f`: the planner image is built on OpenMower's, the old
one would keep the old OpenMower image (GBs) on the disk, and every build leaves some build cache.

Going back, the other way round: `OM_PLANNER` out of OpenMower's `.env`, OpenMower restarted (`VERSION` as before if
you like), then the planner stack stopped.

It plans in up to 3 processes of their own at once (`MOWBITE_WORKERS` in the stack's `.env`, `0`: in one), the
CM4 has 4 cores. Settings and plans live where OpenMower keeps its ROS data (`/home/openmower/ros`). When OpenMower restarts, the
planner container ends and comes back on its own (`restart: unless-stopped`).

## First run

- [ ] A small, simple area, mower docked.
- [ ] `docker logs -f mowbite_planner 2>&1 | grep MowBite` says `MowBite Planner answers
  /slic3r_coverage_planner/plan_path`. If OpenMower's log still starts `slic3r_coverage_planner`,
  `OM_PLANNER=external` didn't arrive.
- [ ] Your mower's size set (the app's planner menu, the settings page, or `robot_width`, `robot_front`, `robot_rear`,
  for a rounded front or back `robot_front_width`, `robot_rear_width`), the blade too (`mower_width`,
  `blade_ahead`). Until then the log says `no body check` with every plan.
- [ ] Check the plan in the app (map, the area, "show mowing plan"): loops along the edge and around obstacles,
  then lanes. If the log says `MowBite Planner: <reason>` instead, the area isn't planned and the reason says why.
- [ ] Mow it, emergency stop at hand. If the mower struggles in the turns, give the area a larger `turn_radius`.

## Settings and RPCs

Set them in the MowBite app, on the planner's own settings page or over OpenMower's JSON-RPC (MQTT `rpc/request`),
no new image needed. They're kept in `/home/openmower/ros/mowbite_planner_settings.json` and used from the next plan
on. An interrupted area whose plan changes starts again.

**Stored settings not readable** (a damaged file, or a value this version doesn't take): the planner plans without
them and says which (`planner.settings` `stored_unreadable`, every plan's warnings), a damaged file is kept beside it as
`mowbite_planner_settings.json.unreadable`. Where your mower's size may be among them, it plans nothing (the mower
doesn't mow) till you store it again: on the settings page or with `planner.settings.set`, or remove the file and
restart the planner (the settings are back at their defaults then).

**Settings page:** `http://<mower>:8090` (`MOWBITE_WEB_PORT` in the stack's `.env`, `0` turns it off). Every setting
with a short help, for all areas or one area's own, an obstacle's own gap (tap it on the map), and a preview of the
plan with what's left unmowed. An area's settings and an obstacle's gap go into OpenMower's map, the map before is
kept in `/home/openmower/ros/mowbite_map_backups` (the last 10). No login: anyone on your network can change them, as
over MQTT. Open it by the mower's address, its host name or `<host name>.local` (another name gets 403).

Loops, `perimeter_offset` and `lane_overlap_passes` come from OpenMower's parameters (`outline_count`, ...) until you
set them here. An area's own values in the map beat both. The lane spacing the planner picks itself from the blade
width, `mower_width` (or `OM_BLADE_WIDTH`). With `lane_spacing_mode: fixed` it's OpenMower's `tool_width` until you
set `overlap`, but never wider than the blade (the plan's warnings say so then): set `OM_BLADE_WIDTH` to your blade.

| Method | What it does |
| --- | --- |
| `planner.settings` | every setting with value, default, type, unit, range, and where it comes from (`blade_over_navigation` with `reach`: how far the running blade may then reach over a path, m); `interface`: the planner's number in contract.json |
| `planner.settings.set` | `{"turn_radius": 0.3, ...}`, checked as a whole, `null` resets one |
| `planner.area.set` | `{"area_id": ..., "settings": {"turn_radius": 0.3, ...}}` an area's own settings (`null`: back to all areas'), `{"area_id": ..., "margin": 0.2}` an obstacle's own gap (`null`: gone), written into OpenMower's map (`map.replace`) |
| `planner.plan` | a plan like the app's preview, plus segments, stats, warnings and how long mowing it takes (`duration`, gets better with every finished mow); `report: true` adds a check (unmowed bits, their outlines in `left` to draw them, where the body would stick out) |
| `planner.drive` | how close the body really got to the edges on a mow (from OpenMower's position history), also logged after every mow |
| `planner.leftovers` | what a mow really left (from its track: `left_m2`, and `mowed_pct`, the % of the area the blade went over) and the passes over it; with `arm: true` the next start of the mower only mows those, `arm: false` takes that back |
| `planner.simulate` | a plan driven by a simulated mower (OpenMower's controller and mower_logic, the errors of a real one with RTK): what it would leave, where the body would get into the margins, how long it takes; `model` picks `realistic` (the default), `ideal` or `omsim`, `track: true` adds its track and events, `playback: 1` where the mower really was every second (to play it back); one at a time |
| `planner.simulate.status` | how far the running simulation got (`phase`, `fraction`, `elapsed_s`) |
| `planner.simulate.cancel` | ends the running simulation |
| `planner.angle.reset` | puts the stripe rotation (`angle_increment`) back to the start |
| `planner.log` | the planner's last 2000 log lines since it started (`since`: only newer ones, `limit`), e.g. for an app to download |
| `planner.calib.check` | what stands in the way of a recording (`problems`, each with `reason` and `message`) and the GNSS receiver's RTK (`fixed`, `accuracy`), also in the dock; records nothing |
| `planner.calib.start` | records a drive to calibrate the mower, counting only what's driven with RTK fixed: `{"mode": "joystick"}` driven by hand in the recording mode (straight runs of 5 m and more, three slow full turns on the spot each way with a few metres straight between), `{"mode": "mow"}` the next mow (also begun without RTK fixed, in the dock: it waits for it); says why where it can't start |
| `planner.calib.stop` | ends the recording (it ends by itself with enough data, after 20 min by joystick or 2 h, or after the mow), then it's evaluated |
| `planner.calib.result` | the evaluation: ticks per metre, wheel distance and antenna offset, each new and old with its sigma and quality and whether it's fit to take, and warnings (one wheel smaller, the IMU tilted, ...). The planner never changes OpenMower's parameters |

```bash
mosquitto_pub -h <mower> -t rpc/request \
  -m '{"jsonrpc": "2.0", "id": "1", "method": "planner.settings.set", "params": {"turn_radius": 0.3}}'
```

A few worth knowing:

- `planner`: `mowbite` or `slic3r`. With `slic3r` OpenMower's own planner plans every area (no body check).
- `angle_increment` (rad): turns the stripes a bit every `angle_increment_every` finished mows, within an area's
  `angle_min`..`angle_max`. Leave OpenMower's `mow_angle_increment` at 0, else both add up.
- `perimeter_direction: random`: the loops go round one way or the other at random, drawn again after every finished
  mow, the same for all areas of a mow. Resuming it and the preview go the same way.
- With the body set (`robot_outline`, a model's contour in the app, or `robot_width`, `robot_front` and
  `robot_rear`) the outermost loop goes the way the edge was recorded (with `auto` and `random`): the body stays where
  it was while recording, a long front gets round the bends of the edge. The other loops go as set.
- `recorded_loop`: the outermost loop along the outline is the line the area was recorded on itself. The mower's
  centre drives on that line, the way round it was recorded (whatever `perimeter_direction` says), the body where it
  was while recording: `edge_margin` and `spin_margin` don't count for this one loop. It takes the outermost loop's
  place (`perimeter_passes` counts it), the other loops and the ones round obstacles stay as they are.
  `recorded_loop_margin` (m) moves that one loop in from the recorded line; 0: on the line itself, the blade mows half
  its width past it (more than half the cutting width: a strip along the line stays unmowed). Where the body doesn't
  fit on the line (a corner by an obstacle, a sharp corner with a margin set) that stretch runs further in.
  Only with the body set, `edges: recorded`, `blade_offset` 0, loops along the outline and not `fill_pattern:
  concentric`, and not for a mower larger than the one the area was recorded with (the map's `recorded_body`):
  else the area is planned without it, the plan's `warnings` say why (`recorded_loop ignored: ...`) and
  `planner.settings` says `ignored` with why. Only for areas recorded by driving along their edge: drawn ones are
  planned without it too, with no warning about that.
- `lane_spacing_mode: auto`: the planner picks the lane spacing, `perimeter_passes: -1` the number of loops.
- `lane_overlap_limit`: on the lanes and the turns between them the mower gets no further out than the lanes reach
  (`lane_overlap_passes`, OpenMower's `outline_overlap_count`), so it keeps further off the edge there. Without it
  the turns take the room there is in the headland, which looks like more overlap than set. Best with an overlap of
  2: with 0 or 1 about half of the turns are on the spot then.
- `leftovers_auto`: after every finished mow the planner looks at what it left (like `planner.leftovers`). If the
  passes over that mow 0.3 m² or more, it sends the mower out again once it's idle in the dock. Not in an emergency
  and, with OpenMower's `rain_mode` on, not in the rain. Once per mow. Not after a mow an area was skipped in (skip
  area in the app or by button); skipping a path sends no event, so that one doesn't count. Not while the MowBite
  Updater holds the starts (`mowbite/hold` on the mower's own MQTT broker), nor when the planner can't reach that
  broker.
- `remote_planning`: plans on a computer in the house where one runs the planner's house service
  (`house/compose.yaml` there: `MOWER_HOST=<the mower's address> docker compose up -d --build`; it fetches the planner
  code the mower runs by itself). The mower builds each plan's geometry itself, checks the plan with its own body and
  plans itself where the house computer isn't there, runs other code, is too slow or sends a plan that doesn't pass.
  `planner.settings` says `ignored` with why while there's none to plan on.
- `drive` (for all areas, or an area's own with `planner.area.set`): `forward`; `slope`: lanes only, up forwards, an S
  backing down to the next lane, down it backwards (no turning on a slope); `reverse`: the whole plan backwards;
  `strip`: a narrow area with no room to turn, tracks along it driven in forwards and backed out with the blade off.
  Only where OpenMower's FTC has `back_up_with_plan` on (open_mower_ros PR #371) and the body is set, else forwards with
  a warning (`strip` refused: no plan). Backing up the mower feels nothing behind it: these always plan with `body_fit`
  on and `spin_margin` 0.05 m at least, whatever is set.
- Body: `robot_width`, `robot_front`, `robot_rear` (m from the middle of the drive wheels) or `robot_outline`
  (`[[x, y], ...]`, x ahead, y left). Without them (or with only a part) the body isn't checked: every plan warns of
  it, in its `warnings` and the log. Blade: `blade_ahead`, `blade_offset`.

Plans are kept (the 16 last asked for, the ones of an older planner version go when it starts) and every active area is
planned ahead 5 s after the map or settings change, so the preview and the next mow find their plan at once. The full
list of settings is in [`../ros2/README.md`](../ros2/README.md#parameters).

## Tests

```bash
python3 -m pytest ros1/mowbite_planner_ros1/test   # rospy and the messages are stood in for, shapely is enough
```

They run on Python 3.8 with shapely 2.0.7 (what the planner's image has) and on newer versions. ROS Noetic's own
shapely 1.7 isn't enough any more: it plans, but worse, and 8 of the tests fail.
