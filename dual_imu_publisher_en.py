#!/usr/bin/env python3
"""
dual_imu_publisher.py

Runs `dual_imu_euler.main()` in the same asyncio loop and publishes a compact JSON
message containing end-effector position, orientation and gripper value over
ZeroMQ PUB socket.

Design/assumptions:
- SUB side (your MuJoCo receiver) connects to tcp://localhost:5555
- Publisher binds to tcp://127.0.0.1:5555
- Strategy: latest-only (no growing buffer). The publisher reads the latest
  IMU-derived values from the `dual_imu_euler` module at a fixed interval and
  publishes them. This keeps data fresh while avoiding queue buildup.
- Configurable publish interval and simple "buffered" mode flag are provided.

Usage:
    python3 dual_imu_publisher.py

"""
import asyncio
import time
import json
import zmq
import zmq.asyncio
import argparse

# Import the dual_imu_euler module (must be in the same folder)
# It defines async `main()` and exposes globals `imu1_euler`, `imu2_euler`,
# `imu1_yaw_offset`, `imu2_yaw_offset`, and `calculate_end_effector_position()`.
import dual_imu_euler as imu_mod

# Default publisher settings
PUB_BIND = "tcp://127.0.0.1:5555"
DEFAULT_PUBLISH_INTERVAL = 0.2  # seconds (5 Hz)

# Simple policy flag: if True, publish only when both IMUs are "online"
# (determined by imuX_last_update < 1s in the monitor). Otherwise we always publish.
PUBLISH_ONLY_WHEN_ONLINE = False

# Small helper to safely read floats from module globals
def to_float_list(arr):
    return [float(x) for x in arr]

async def publisher_loop(pub_socket, publish_interval, publish_only_when_online=False):
    """Read latest IMU globals and publish JSON messages at fixed interval.

    Message format (JSON string):
        {
          "position": [x, y, z],
          "orientation": [roll, pitch, yaw],
          "gripper": gripper_value (float),
          "t": timestamp (float)
        }

    position is computed by `imu_mod.calculate_end_effector_position(imu1_euler, imu2_euler)`
    orientation uses IMU2's euler angles (you can adjust as needed).
    """
    print(f"Publisher: start publishing to {PUB_BIND} @ {1.0/publish_interval:.1f} Hz")

    # Keep track of last-published time (for diagnostics)
    last_published = 0.0

    while True:
        t0 = time.time()

        try:
            # Optionally require both IMUs to be "online"
            if publish_only_when_online:
                time_diff1 = time.time() - getattr(imu_mod, 'imu1_last_update', 0) if getattr(imu_mod, 'imu1_last_update', 0) else 999
                time_diff2 = time.time() - getattr(imu_mod, 'imu2_last_update', 0) if getattr(imu_mod, 'imu2_last_update', 0) else 999
                if time_diff1 >= 1.0 or time_diff2 >= 1.0:
                    # skip publishing until both are recent
                    await asyncio.sleep(publish_interval)
                    continue

            # Read latest euler angles and compute end-effector position
            try:
                euler1 = imu_mod.imu1_euler
                euler2 = imu_mod.imu2_euler
                end_pos, link1, link2 = imu_mod.calculate_end_effector_position(euler1, euler2)
            except Exception as e:
                # If something goes wrong reading IMU globals, publish empty heartbeat
                print(f"Publisher: failed to read IMU globals: {e}")
                end_pos = [0.0, 0.0, 0.0]
                euler2 = {"roll":0.0, "pitch":0.0, "yaw":0.0}

            # Compose message
            msg = {
                "position": [float(end_pos[0]), float(end_pos[1]), float(end_pos[2])],
                # orientation: use IMU2's euler as wrist orientation (roll,pitch,yaw)
                "orientation": [float(euler2.get('roll', 0.0)), float(euler2.get('pitch', 0.0)), float(euler2.get('yaw', 0.0))],
                # gripper: if dual_imu_euler exposes target_qpos or similar, use it; otherwise 0
                "gripper": float(getattr(imu_mod, 'target_qpos', [0.0]*7)[6] if hasattr(imu_mod, 'target_qpos') else 0.0),
                "t": time.time()
            }

            # Send as JSON string
            await pub_socket.send_string(json.dumps(msg))
            last_published = time.time()

        except Exception as e:
            print(f"Publisher loop error: {e}")

        # Sleep until next publish time, accounting for time used
        elapsed = time.time() - t0
        to_sleep = max(0.0, publish_interval - elapsed)
        await asyncio.sleep(to_sleep)


async def main_async(publish_interval=DEFAULT_PUBLISH_INTERVAL, publish_only_when_online=False, bind_addr=PUB_BIND):
    # Use zmq.asyncio for async send
    ctx = zmq.asyncio.Context()
    pub = ctx.socket(zmq.PUB)
    pub.bind(bind_addr)

    # Start dual_imu_euler main() as a task in this same loop.
    # This runs BLE scanning, connects to IMUs and runs display task as defined in module.
    imu_task = asyncio.create_task(imu_mod.main())

    # Start publisher task
    pub_task = asyncio.create_task(publisher_loop(pub, publish_interval, publish_only_when_online))

    # Wait for tasks to finish (they normally run until cancelled)
    try:
        await asyncio.gather(imu_task, pub_task)
    except asyncio.CancelledError:
        print("main_async: tasks cancelled")
    finally:
        print("Shutting down publisher and zmq context")
        try:
            pub.close()
            ctx.term()
        except Exception:
            pass


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Run dual_imu_euler and publish end-effector pose via ZMQ PUB')
    parser.add_argument('--interval', '-i', type=float, default=DEFAULT_PUBLISH_INTERVAL, help='Publish interval in seconds (default 0.2s)')
    parser.add_argument('--bind', '-b', type=str, default=PUB_BIND, help='Bind address for ZMQ PUB (default tcp://127.0.0.1:5555)')
    parser.add_argument('--online-only', action='store_true', help='Publish only when both IMUs are online (last update < 1s)')

    args = parser.parse_args()

    try:
        asyncio.run(main_async(publish_interval=args.interval, publish_only_when_online=args.online_only, bind_addr=args.bind))
    except KeyboardInterrupt:
        print('\nPublisher interrupted by user')
