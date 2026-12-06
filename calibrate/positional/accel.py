#!/usr/bin/env python3

import freenect
import numpy as np
import time

ctx = freenect.init()

try:
    count = freenect.num_devices(ctx)
    print(f"Detected {count} Kinects")

    for i in range(count):
        dev = freenect.open_device(ctx, i)

        if dev is None:
            print(f"Kinect {i}: Failed to open")
            continue

        try:
            samples = []

            for _ in range(20):
                freenect.update_tilt_state(dev)
                state = freenect.get_tilt_state(dev)

                samples.append(
                    freenect.get_mks_accel(state)
                )

                time.sleep(0.05)

            x, y, z = np.mean(samples, axis=0)

            magnitude = np.linalg.norm([x, y, z])
            gravity = np.array([x, y, z]) / magnitude

            print(f"\nKinect {i}")
            print("-" * 35)

            print("Raw accelerometer counts:")
            print(f"  X: {state.accelerometer_x}")
            print(f"  Y: {state.accelerometer_y}")
            print(f"  Z: {state.accelerometer_z}")

            print("Acceleration (m/s²):")
            print(f"  X: {x:+.4f}")
            print(f"  Y: {y:+.4f}")
            print(f"  Z: {z:+.4f}")

            print(f"Magnitude: {magnitude:.4f} m/s²")
            print(f"Normalized vector: {gravity}")

            tilt = freenect.get_tilt_degs(state)
            print(f"Motor tilt: {tilt:.2f}°")

        finally:
            freenect.close_device(dev)

finally:
    freenect.shutdown(ctx)
