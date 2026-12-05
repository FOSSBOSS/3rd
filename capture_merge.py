#!/usr/bin/env python3

import freenect
import open3d as o3d
import numpy as np
import argparse

parser = argparse.ArgumentParser()
parser.add_argument("--rgb", action="store_true")
parser.add_argument("--calibrated", action="store_true")
parser.add_argument("--voxel", type=float, default=0.01)

parser.add_argument("--yaw", type=float, default=0)
parser.add_argument("--pitch", type=float, default=0)
parser.add_argument("--roll", type=float, default=0)

parser.add_argument("--x", type=float, default=0)
parser.add_argument("--y", type=float, default=0)
parser.add_argument("--z", type=float, default=0)

args = parser.parse_args()

intrinsic = o3d.camera.PinholeCameraIntrinsic(
    640, 480,
    525.0, 525.0,
    319.5, 239.5
)

orientation = np.diag([1., -1., -1., 1.])


def capture(index):
    print(f"Capturing Kinect {index}...")

    for _ in range(15):
        d = freenect.sync_get_depth(
            index=index,
            format=freenect.DEPTH_REGISTERED
        )

        if d is None:
            raise RuntimeError(
                f"Kinect {index}: depth capture failed"
            )

        depth = d[0].copy()

        v = freenect.sync_get_video(index=index)

        if v is None:
            raise RuntimeError(
                f"Kinect {index}: RGB capture failed"
            )

        rgb = v[0].copy()

    rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(
        o3d.geometry.Image(rgb.astype(np.uint8)),
        o3d.geometry.Image(depth.astype(np.uint16)),
        depth_scale=1000.0,
        depth_trunc=5.0,
        convert_rgb_to_intensity=False
    )

    cloud = o3d.geometry.PointCloud.create_from_rgbd_image(
        rgbd, intrinsic
    )

    cloud.transform(orientation)

    if args.voxel > 0:
        cloud = cloud.voxel_down_sample(args.voxel)

    if cloud.is_empty():
        raise RuntimeError(f"Kinect {index}: empty cloud")

    filename = f"kinect{index}.ply"

    if not o3d.io.write_point_cloud(filename, cloud):
        raise RuntimeError(f"Failed to save {filename}")

    print(f"Saved {filename}: {len(cloud.points):,} points")

    return cloud


# Capture both cameras
try:
    cloud0 = capture(0)
    cloud1 = capture(1)
finally:
    freenect.sync_stop()

# Apply spatial calibration if requested
if args.calibrated:
    T = np.load("calibration.npy")
    cloud1.transform(T)
    print("Spatial calibration applied")
else:
    print("WARNING: Clouds are not spatially calibrated")

# Diagnostic colors
if not args.rgb:
    cloud0.paint_uniform_color([0.0, 0.5, 1.0])
    cloud1.paint_uniform_color([1.0, 0.2, 0.0])

R = o3d.geometry.get_rotation_matrix_from_xyz(np.radians([args.pitch, args.yaw, args.roll]))

cloud1.rotate(R, center=(0, 0, 0))
cloud1.translate([args.x, args.y, args.z])

# Merge point clouds
combined = cloud0 + cloud1

if not o3d.io.write_point_cloud("merged.ply", combined):
    raise RuntimeError("Failed to save merged.ply")

print()
print(f"Kinect 0: {len(cloud0.points):,} points")
print(f"Kinect 1: {len(cloud1.points):,} points")
print(f"Combined: {len(combined.points):,} points")
print("Saved merged.ply")

# Display merged point cloud
axis = o3d.geometry.TriangleMesh.create_coordinate_frame(
    size=0.3
)

o3d.visualization.draw_geometries(
    [combined, axis],
    window_name="Dual Kinect Capture",
    width=1280,
    height=720
)
