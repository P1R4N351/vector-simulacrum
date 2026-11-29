"""Capture a fixed passive IMU window using an already paired SDK."""
import argparse
import csv
import time
import threading
import anki_vector as av
from anki_vector.events import Events

args = argparse.ArgumentParser()
for name in ("serial", "ip", "output"):
    args.add_argument(name)
options = args.parse_args()
with open(options.output, "x", buffering=1) as stream:
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow("sec ax ay az gx gy gz head_rad pitch_rad lift_mm left_mm_s right_mm_s status".split())
    lock = threading.Lock()
    start = time.monotonic()
    def state(_, __, m):
        with lock:
            writer.writerow([time.monotonic()-start, m.accel.x, m.accel.y, m.accel.z,
                             m.gyro.x, m.gyro.y, m.gyro.z, m.head_angle_rad, m.pose_pitch_rad,
                             m.lift_height_mm, m.left_wheel_speed_mmps, m.right_wheel_speed_mmps, m.status])
    with av.Robot(options.serial, ip=options.ip, behavior_control_level=None) as robot:
        print("start",robot.get_battery_state().is_on_charger_platform,flush=True)
        robot.events.subscribe(state, Events.robot_state)
        time.sleep(45)
        robot.events.unsubscribe(state, Events.robot_state)
        print("end",robot.get_battery_state().is_on_charger_platform,flush=True)
