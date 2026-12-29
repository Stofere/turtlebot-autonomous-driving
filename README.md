# TurtleBot autonomous driving

Our TurtleBot 4 reads a QR code at three stations and parks in the box each code names. Our team of four took second place with it in the Intelligent Robot Task Challenge at Guangxi Normal University's robotics summer camp in July 2026.

The robot runs ROS 2 Humble and Nav2.

## What's here

- [`config/nav2.yaml`](config/nav2.yaml): the Nav2 settings from our final setup. The top of the file lists what we changed.
- [`config/coordinates.csv`](config/coordinates.csv): the seven places the robot drives to, as `[x, y, yaw]` in meters and degrees. In order: QR stations A, B, and C, then boxes I, II, and III, then the finish.
- [`docs/parking-time.md`](docs/parking-time.md): why the robot takes so long to park, with measurements.
- [`parking_test/`](parking_test): the test behind those measurements. It runs on a laptop, without the robot.

`nav.py`, the program that drives the robot, isn't here yet.

## Run the parking test

You need Docker and about 1 GB of disk space.

```bash
docker build -t parking-test parking_test
docker run --rm -it -v "$PWD:/repo:ro" parking-test 0.08 0.15
```

The two numbers are `xy_goal_tolerance` in meters and `yaw_goal_tolerance` in radians. The test drives the course once, which takes about 2 minutes, and prints how long each stop took.

## License

[Apache-2.0](LICENSE). `config/nav2.yaml` and `parking_test/localization.yaml` come from the official [TurtleBot 4 package](https://github.com/turtlebot/turtlebot4), which has the same license.
