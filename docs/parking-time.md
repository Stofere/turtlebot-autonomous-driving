# Why the robot takes so long to park

`xy_goal_tolerance` is the main reason. It tells Nav2 how close the robot must get to its target before it counts as arrived. In our test, cutting it from 25 cm to 8 cm took parking from about 3 seconds to about 5.

We also made `yaw_goal_tolerance` stricter, so the robot has to face the target direction more exactly. That added about 1 more second.

In return, the robot stopped about 10 cm from its target instead of 25.

The wait *after* the robot has parked is a different problem. Before every goal, `nav.py` spends 4 seconds checking that Nav2 is ready.

## How long parking takes

Parking time starts when the robot is 25 cm from its target and ends when Nav2 reports that it has arrived.

| `xy_goal_tolerance` | `yaw_goal_tolerance` | Median time | Shortest to longest | Median distance from target |
| --- | --- | --- | --- | --- |
| 25 cm | 0.25 rad (14°) | 2.8 s | 0.0–5.1 s | 25 cm |
| 8 cm | 0.25 rad (14°) | 4.8 s | 1.8–14.4 s | 10 cm |
| 25 cm | 0.15 rad (9°) | 3.6 s | 0.0–6.8 s | 24 cm |
| 8 cm | 0.15 rad (9°) | 5.8 s | 2.1–22.7 s | 9 cm |

The first row is where we started, and the last row is our final setup. Each row covers 56 stops. A time of 0 means the robot already faced the right way when it came within 25 cm. That often happened at QR station C.

These numbers come from [a test with a simulated robot](#how-the-test-works). Videos of the real one fit them:

- **Practice with 25 cm:** Five stops took 3 to 5 seconds each. RViz put the robot 19 to 24 cm from its target when it stopped.
- **Competition:** Twelve stops took 5 to 22.5 seconds each, with a median of just under 10. These were timed by eye, to within about a second. The videos don't show which settings were loaded, but our last saved file has 8 cm, and no stop with 25 cm took longer than 7 seconds.

## Why 8 cm takes longer

### The last few centimeters are the slowest

The robot slows down near its target with either setting. With 25 cm, it can stop before the slowest part. With 8 cm, it has to drive through it.

| Distance from target | Speed with 25 cm | Speed with 8 cm |
| --- | --- | --- |
| 40–30 cm | 21 cm/s | 21 cm/s |
| 30–25 cm | 16 cm/s | 16 cm/s |
| 25–15 cm | braking to a stop | 11 cm/s |
| 15–8 cm | | 5 cm/s |

### The robot sometimes turns back

The robot drives to the spot first, then turns to face the right way. While it turns, its estimate of its own position shifts by a few centimeters. In our practice run, it shifted by about 4 cm.

With 25 cm, that rarely matters. With 8 cm, the robot can end up "too far away" again. It turns back, drives closer, and starts the final turn over. In the test, that happened at 28 of 112 stops with 8 cm and at 5 of 112 with 25 cm. Every stop longer than 10 seconds was one of these.

Nav2 notices the shift because it plans a new path every second, and [each new path makes it check the distance again](https://github.com/ros-navigation/navigation2/blob/1.1.20/nav2_controller/src/controller_server.cpp#L456).

## Why it stands still after parking

In our practice run, the robot stood still for about 6 seconds in each box, and for about 7 seconds at a QR station when it could read the code. The time went to:

- `waitUntilNav2Active()`: 4 seconds at every stop
- The voice clip, plus reading the code at a QR station: about 2 seconds
- A pause at each QR station so the camera can focus: 1 second

`waitUntilNav2Active()` is meant for startup. It checks two Nav2 programs and [sleeps for 2 seconds after each check](https://github.com/ros-navigation/navigation2/blob/1.1.20/nav2_simple_commander/nav2_simple_commander/robot_navigator.py#L549), even when both are already running. `nav.py` calls it before each of its seven goals, which adds up to 28 seconds per run.

## What to change

1. In `nav.py`, remove `waitUntilNav2Active()` from `nav_to_point()`. `init_pose()` already calls it at startup. This saves 28 seconds per run and doesn't change how the robot drives.
2. Keep `xy_goal_tolerance` at 8 cm. A wheel on the tape cost five points, while time only decided ties.

## How the test works

[`run.sh`](../parking_test/run.sh) starts the real Nav2 programs with [`config/nav2.yaml`](../config/nav2.yaml). [`drive.py`](../parking_test/drive.py) sends the robot around the course in the order it drove in our second competition round, and [`robot.py`](../parking_test/robot.py) stands in for the wheels and the laser.

The simulated robot is close to the real one, but not a perfect copy:

- With our first settings on the practice route, three of four drives took within half a second of the real ones. The fourth took 7 seconds instead of 10.5.
- Its position shifts by about 3 cm while it turns, not 4. That may be why the real robot's competition stops took longer than the ones in the test.

To repeat a row of the first table, follow the setup in the [README](../README.md#run-the-parking-test) and run its two settings with seeds 1 to 8:

```bash
for seed in 1 2 3 4 5 6 7 8; do
  docker run --rm -v "$PWD:/repo:ro" parking-test 0.08 0.15 $seed
done
```
