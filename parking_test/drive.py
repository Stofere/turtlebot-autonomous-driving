"""Drives the competition course once with real Nav2 and times every stop.

Usage: drive.py <coordinates.csv> <track.csv>
"""
import math
import statistics
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

CLOSE = 0.25  # m, parking starts when the robot is this near the target
PLACES = ('QR A', 'QR B', 'QR C', 'Box I', 'Box II', 'Box III', 'Finish')
ROUTE = ('QR A', 'Box II', 'QR B', 'Box III', 'QR C', 'Box I', 'Finish')  # the order in our second competition round

coordinates, track_file = sys.argv[1:]
with open(coordinates) as file:
    stops = dict(zip(PLACES, ([float(n) for n in line.strip().strip('[]').split(',')] for line in file)))
speeds = {band: [] for band in ((30, 40), (25, 30), (15, 25), (8, 15))}  # cm from the target

rclpy.init()
nav = BasicNavigator()


def pose(x, y, degrees):
    message = PoseStamped()
    message.header.frame_id = 'map'
    message.header.stamp = nav.get_clock().now().to_msg()
    message.pose.position.x, message.pose.position.y = x, y
    message.pose.orientation.z = math.sin(math.radians(degrees) / 2)
    message.pose.orientation.w = math.cos(math.radians(degrees) / 2)
    return message


def measure(name, began, ended):
    """Returns the time to park, the real distance from the target, and how often it drove again."""
    x, y, _ = stops[name]
    track = np.genfromtxt(track_file, delimiter=',', names=True, invalid_raise=False)
    track = track[(track['t'] >= began) & (track['t'] <= ended)]
    away = np.hypot(track['believed_x'] - x, track['believed_y'] - y)
    driving = track['forward'] > 0.01
    for (near, far), seen in speeds.items():
        seen.extend(track['forward'][driving & (away * 100 >= near) & (away * 100 < far)])

    close = np.flatnonzero(away <= CLOSE)
    first = close[0] if close.size else len(track) - 1
    drove_again = np.count_nonzero(~driving[first:-1] & driving[first + 1:])
    missed_by = math.hypot(track['x'][-1] - x, track['y'][-1] - y)
    return ended - track['t'][first], missed_by, drove_again


nav.setInitialPose(pose(0.0, 0.0, 0.0))
nav.waitUntilNav2Active()

# Nav2 is running now, so asking again should cost nothing. It does not.
began = time.time()
nav.waitUntilNav2Active()
print(f'waitUntilNav2Active() when Nav2 is already running: {time.time() - began:.1f} s\n', flush=True)

results, failed = [], 0
for name in ROUTE:
    began = time.time()
    nav.goToPose(pose(*stops[name]))
    while not nav.isTaskComplete():
        pass
    ended = time.time()
    time.sleep(1.0)
    if nav.getResult() != TaskResult.SUCCEEDED:
        failed += 1
        print(f'{name:8} did not arrive', flush=True)
        continue
    parking, missed_by, drove_again = measure(name, began, ended)
    results.append((parking, missed_by, drove_again))
    print(f'{name:8} parked in {parking:4.1f} s, {missed_by * 100:4.1f} cm from the target,'
          f' drove again {drove_again}x', flush=True)

parking, missed_by, drove_again = zip(*results)
print(f'\n{len(results)} stops, {failed} failed'
      f'\ntime to park  median {statistics.median(parking):.1f} s, from {min(parking):.1f} to {max(parking):.1f} s'
      f'\nmissed by     median {statistics.median(missed_by) * 100:.0f} cm'
      f'\ndrove again   at {np.count_nonzero(drove_again)} of {len(results)} stops'
      '\nspeed on the way in:')
for (near, far), seen in speeds.items():
    if seen:
        print(f'  {far}-{near} cm away  {statistics.median(seen) * 100:3.0f} cm/s')
rclpy.shutdown()
