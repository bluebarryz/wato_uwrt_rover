# WATO x UWRT Mars Rover Autonomy

A ROS 2 rover that drives itself across a simulated Mars, with no GPS, using the same approach as NASA's Perseverance. Everything runs in Docker (Linux or Apple Silicon Mac) and you watch it in Foxglove.

![The rover driving all six waypoints of the traverse in Foxglove](assets/foxglove/traverse.webp)

*The full `traverse` scenario at 16× speed: a startup look-around, then all six waypoints in about 6.5 minutes. ([8× video with the full Foxglove layout](assets/foxglove/traverse_8x.mp4))*

## Quick start

1. Install Docker (Docker Desktop on Mac, with at least 8 GB of memory under Settings → Resources).
2. Build and start the simulator, the rover and the Foxglove bridge:

   ```bash
   ./watod build
   ```

   ```bash
   ./watod up
   ```

   The first build takes a while. A `failed to configure registry cache importer ... 403` warning is harmless.
3. Open Foxglove ([desktop app](https://foxglove.dev/download) or [app.foxglove.dev](https://app.foxglove.dev)):
   - *Open connection* → `ws://localhost:<FOXGLOVE_BRIDGE_PORT>`. The port is in `modules/.env`.
   - *Import layout* → `config/rover_foxglove_config.json`.

The rover spins once to map its surroundings, then drives a ~140 m loop through six waypoints. It takes about 6 minutes.

> If Foxglove can't connect, check that a VPN isn't blocking local Docker ports.

## How it works

### Why a rover has to drive itself

Mars is 4 to 24 light-minutes from Earth. By the time a "stop!" from Earth arrives, the rover has already hit the rock. So nobody joysticks Perseverance. Engineers send a goal ("drive to that outcrop 100 m away"), and the rover works out every step itself.

It does this without the tools a car would use. Mars has no GPS satellites, and no global magnetic field, so a compass is useless. The rover has its own sensors, an orbital photo-map made before it landed, and a lot of caution.

Driving itself comes down to four jobs, repeated twice a second:

1. **Where am I?** Estimate position and heading.
2. **What's around me?** Build a 3D map of the ground ahead.
3. **Which way is safe?** Pick a path that won't tip, beach or trap the rover.
4. **Drive, and watch for trouble.** Follow the path, and stop the moment something looks wrong.

Each job is a ROS 2 node (a separate program that publishes and subscribes to messages):

```mermaid
flowchart LR
  sim[Gazebo: rover + Mars world] -- IMU, wheels, sun --> loc[localization]
  sim -- navcam images --> vo[visual_odometry] --> loc
  loc -- pose --> enav
  sim -- navcam depth --> enav
  enav -- height map --> gl[global_localization] -- orbital fix --> enav
  enav -- chosen path --> mob[mobility] -- wheel speeds --> sim
```

### The rover and its sensors

The rover is a six-wheeled **rocker-bogie**, the suspension on every NASA Mars rover. On each side, a *rocker* holds the front wheel and pivots on the body. A smaller *bogie* hangs off its back end and holds the middle and rear wheels. A *differential* links the two rockers, so when one side climbs, the other side drops, and the body tilts only half as much. All six wheels stay on the ground, and the rover can roll over rocks about as tall as a wheel.

| Sensor | What it measures |
| --- | --- |
| **Navcam** (mast camera) | A colour image, plus depth: how far away every pixel is |
| **IMU** | Gyro: how fast it is rotating. Accelerometer: which way gravity pulls |
| **Sun sensor** | The direction of the sun |
| **Wheel encoders** | How far each wheel has turned |
| **Suspension angles** | The rocker and bogie joint angles |

[Gazebo](https://gazebosim.org) simulates the rover and a 60 m × 60 m patch of Mars with craters, mounds, boulders and a sand dune. The autonomy never reads where the rover *really* is. It only sees what its sensors see, like the real thing.

### 1. Where am I? (`localization`, `visual_odometry`, `global_localization`)

Every sensor drifts or fails in some way, so the rover stacks three estimates, each fixing the one before it.

**Which way it's facing.** Adding up the gyro's rotation rate gives orientation, but small gyro errors add up. Two references pull it back: gravity tells the rover which way is *down* (so it knows its tilt), and the sun tells it which way is *east*, because the sun's position in the sky at a given time is known. A filter blends all three.

**How far it's moved.** Counting wheel turns gives distance, but wheels slip in sand. So the rover also runs **visual odometry**: it picks ~600 distinctive spots in one navcam frame, finds them again in the next, and works out how the camera must have moved (PnP, with RANSAC throwing out bad matches). When visual odometry succeeds, it replaces the wheel estimate. Comparing the two also gives **slip**: if the wheels turned 1 m but the camera only moved 0.6 m, slip is 40%.

**Where it is on the map.** Even good odometry drifts a little every metre. So every 8 m, the rover takes the terrain it has mapped and slides it around on the **orbital elevation map** until the bumps line up, like fitting a puzzle piece. A good match resets the drift to nearly zero. (The rover starts with a deliberate 0.9 m error, so the first match has something to fix.)

These estimates live in three coordinate frames: `base_link` is the rover, `odom` is where odometry thinks the rover started (smooth, but drifts), and `map` is the orbital map. Orbital fixes move `odom` inside `map`, so the rover's pose never jumps under the controller.

### 2. What's around me? (`enav`)

Every navcam depth pixel becomes a 3D point. The points are dropped into a **height map**: a 12 m × 12 m grid of 5 cm cells, centred on the rover, where each cell stores how high the ground is there. This is the only picture of the terrain the rover uses to judge safety.

Cells the camera has never seen stay *unknown*, and the rover won't drive onto unknown ground. The camera can't see directly under the rover, so it spins in place at startup to map everything around it.

### 3. Which way is safe? (`enav`)

The rover plans at two scales.

**The route (far away).** Every cell of the orbital map gets a cost: steep slopes cost more, rocks the rover has seen cost more, big boulders and *keep-out zones* (like a dune the ground team ruled out) are forbidden. A shortest-path search (Dijkstra) spreads out from the goal and gives every cell its *cost to go*. Rolling downhill on that cost gives the route.

**The next few metres.** The rover has a fixed menu of **972 candidate paths**: turn in place to one of 12 headings, then drive two 1.2 m arcs, each one of 9 curvatures. It ranks them all cheaply (how costly is the path, and how close does it end to the goal?), then checks them best-first for safety until one passes.

**The safety check (ACE).** For each pose along a candidate, *Approximate Clearance Evaluation* looks up the lowest and highest ground under each of the six wheels and pushes those ranges through the suspension geometry. Out comes the **worst case** for body tilt, rocker and bogie angles, and belly clearance. If any worst case breaks a limit (more than 20° of tilt, less than 8 cm under the belly, and so on), the path is rejected. ACE may reject a path that would have been fine, but it never accepts one that isn't, as long as the map is right. It takes only a few multiplications per pose, so checking hundreds of paths takes ~14 ms.

**Thinking while driving.** The rover drives only the first arc of the winner. Meanwhile it is already planning again, so it rarely has to stop.

### 4. Drive, and watch for trouble (`mobility`)

`mobility` turns the rover toward the chosen arc, then steers along it. Independently of the planner, it watches for **faults** and stops the rover when one trips:

| Fault | Trips when |
| --- | --- |
| Tilt | The body tilts more than 25° |
| Suspension | A rocker or bogie gets close to its hard stop |
| Slip | The wheels slip more than 60% |
| Stall | A wheel turns much slower than commanded |
| No safe path | ENav finds no safe path for 5 s |

These limits are looser than ACE's, so a path ACE approved never trips a fault on terrain it measured correctly. A fault means the map was wrong or something unexpected happened.

After a fault the rover waits for a human, as Perseverance does. With auto-recovery on (the `traverse` scenario does this), it backs out 1 m along its own tracks (ground it knows is safe), marks the spot as a keep-out zone, spins to re-map, and tries again, up to 3 times.

### Same ideas as Perseverance

| Perseverance | This repo |
| --- | --- |
| ENav path tree + ACE safety check | `enav`, `rover_core/planner`, `rover_core/ace` |
| Stereo navcam height map | Mast RGB-D navcam, 5 cm height map |
| Visual odometry over wheel odometry | `visual_odometry` (ORB features + PnP/RANSAC) |
| IMU + sun finding for attitude | Gyro, gravity and sun sensor filter |
| Orbital map localization | `global_localization` against an orbital elevation map |
| Slip, tilt, suspension fault protection | `mobility` |

## Reading Foxglove

![The Foxglove layout with its five panels numbered](assets/foxglove/layout.jpg)

**① 3D view.** The simulated world. The terrain you see here is the real one: the rover never sees it, only its camera and the orbital map.

![3D view close-up: the chosen green arc, red rejected arcs and the cyan route](assets/foxglove/3d.jpg)

![3D view close-up: a grey reached goal and the magenta current goal](assets/foxglove/goals.jpg)

A red fan means ACE is busy rejecting paths, usually next to a rock or slope. The yellow lines just connect the `map`, `odom` and `base_link` frames. To see what the rover sees, open the 3D panel's settings and turn on `/enav/height_cloud` (its height map) or `/enav/cost` (route costs).

**② Navcam.** The image from the mast camera.

**③ Localization error.** How far the rover's position estimate is from the truth, in metres. Orange is odometry alone; blue adds orbital fixes. Blue climbs slowly as odometry drifts, then drops each time an orbital match lands:

![Localization error plot: the blue estimate drops sharply at an orbital fix](assets/foxglove/error.jpg)

**④ Slip.** Near 0 means the wheels are rolling cleanly. At 0.6 the rover faults. Click *ACE paths checked* or *planning ms* in the legend to plot those too.

**⑤ Mobility status.** Scroll down in the panel to see `mode` (0 idle, 1 panorama, 2 driving, 3 fault, 4 recovering), `fault` (0 none, 1 tilt, 2 suspension, 3 slip, 4 stall, 5 no safe path) and a plain-language `detail`.

## Scenarios

Pick one with `SCENARIO`:

```bash
SCENARIO=rock_field ./watod up
```

| Scenario | What it shows |
| --- | --- |
| `traverse` (default) | Six waypoints around craters, mounds and boulder walls, with orbital fixes along the way |
| `manual` | No waypoints: you click goals in Foxglove |
| `rock_field` | Threading a dense rock field |
| `sand_trap` | A goal on a sandy dune, meant to trigger slip detection (see [limitations](#known-limitations)) |

## Operating the rover

| To… | Do |
| --- | --- |
| Send a goal | *Publish point* in Foxglove's 3D panel (replaces the scenario's waypoints) |
| Clear a fault | `ros2 service call /mobility/clear_fault std_srvs/srv/Trigger` |
| Look around (360° turn) | `ros2 service call /mobility/panorama std_srvs/srv/Trigger` |
| Force an orbital fix | `ros2 service call /global_localization/localize std_srvs/srv/Trigger` |

Run these from a shell inside the robot container: `./watod -t robot`.

## Development

```bash
MODE_OF_OPERATION=develop ./watod up
```

```bash
./watod -t robot_dev
```

Inside the container, `src/robot` and `src/common` are mounted at `/ament_ws/src`:

```bash
colcon build && colcon test && colcon test-result --verbose
```

| To change… | Edit |
| --- | --- |
| Rover geometry, sensors, safety limits | `src/common/rover_description/config/rover.yaml` |
| Terrain, rocks, sand, sun | `src/common/rover_description/config/world.yaml` |
| Node parameters | `src/robot/bringup_robot/config/params.yaml` |
| Waypoints, keep-out zones, auto-recovery | `src/robot/bringup_robot/config/scenarios/*.yaml` |

The algorithms live in `rover_core` as plain C++ with no ROS, so they can be unit tested.

## Results

The `traverse` scenario reaches all 6 waypoints, with a final position error of 0.10–0.2 m. Runs vary: some are fault-free, others hit a suspension or *no safe path* fault, and the rover recovers by backing out and re-mapping. On an Apple M1, planning takes ~14 ms per cycle, and the whole stack uses about 1.3 CPU cores in real time.

## Known limitations

- The rover drives at 0.4 m/s, about 10× faster than Perseverance, to keep demos short.
- Depth comes straight from Gazebo's RGB-D camera, not stereo matching.
- Gazebo has no wheel sinkage, and the dune's sand hasn't caused slip yet, so `sand_trap` doesn't trigger a fault. Slip detection is covered by unit tests.
- Wheels never stall in simulation (no torque limit). Stall detection matters on hardware.
- Only the sun sensor and the `eval` scorer read Gazebo ground truth. Nothing that navigates does.
- Don't teleport the rover with Gazebo's `set_pose`: it freezes the camera. Restart the simulator instead.
