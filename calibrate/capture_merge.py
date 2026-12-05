#!/usr/bin/env python3
"""Capture N Kinect v1 RGB-D point clouds using libfreenect and Open3D."""
import argparse
from pathlib import Path
import numpy as np
import freenect
import open3d as o3d


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('-c', '--count', type=int, default=2)
    parser.add_argument('--capture-only', action='store_true')
    parser.add_argument('--rgb', action='store_true', help='Use RGB colors in merged output')
    parser.add_argument('--voxel', type=float, default=0.01)
    parser.add_argument('--calibrated', action='store_true')
    parser.add_argument('--output-dir', type=Path, default=Path('.'))
    
    for name in ('yaw', 'pitch', 'roll', 'x', 'y', 'z'):
        parser.add_argument('--' + name, type=float, default=0)
    args = parser.parse_args()
    if args.count < 1 or args.voxel < 0:
        parser.error('count must be positive and voxel must be nonnegative')
    manual = any(getattr(args, k) != 0 for k in ('yaw','pitch','roll','x','y','z'))
    if manual and (args.count != 2 or args.calibrated or args.capture_only):
        parser.error('manual pose arguments require an uncalibrated two-camera merge')
    if args.calibrated and args.capture_only:
        parser.error('--calibrated applies to merged output only')
    out = args.output_dir
    out.mkdir(parents=True, exist_ok=True)
    poses = [np.eye(4) for _ in range(args.count)]
    if args.calibrated:
        if args.count == 2:
            poses[1] = np.load(out / 'calibration.npy', allow_pickle=False)
        elif args.count > 2:
            for i in range(1, args.count):
                poses[i] = np.load(out / f'calibration{i}.npy', allow_pickle=False)
        for T in poses:
            if T.shape != (4,4) or not np.isfinite(T).all() or not np.allclose(T[3], [0,0,0,1]) or not np.allclose(T[:3,:3].T @ T[:3,:3], np.eye(3), atol=1e-4) or not np.isclose(np.linalg.det(T[:3,:3]),1,atol=1e-4):
                raise ValueError('Invalid rigid calibration matrix')
    if manual:
        poses[1][:3,:3] = o3d.geometry.get_rotation_matrix_from_xyz(np.radians([args.pitch,args.yaw,args.roll]))
        poses[1][:3,3] = [args.x,args.y,args.z]
    intrinsic = o3d.camera.PinholeCameraIntrinsic(640,480,525.,525.,319.5,239.5)
    orientation = np.diag([1.,-1.,-1.,1.])
    clouds = []
    for i in range(args.count):
        print(f'Capturing Kinect {i}...', flush=True)
        try:
            for _ in range(15):
                d = freenect.sync_get_depth(index=i, format=freenect.DEPTH_REGISTERED)
                if d is None:
                    raise RuntimeError(f'Kinect {i}: depth failed; check power, USB, index and other camera applications')
                depth = d[0].copy()
                v = freenect.sync_get_video(index=i)
                if v is None:
                    raise RuntimeError(f'Kinect {i}: RGB failed')
                rgb = v[0].copy()
        finally:
            freenect.sync_stop()
        rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(
            o3d.geometry.Image(rgb.astype(np.uint8)),
            o3d.geometry.Image(depth.astype(np.uint16)),
            depth_scale=1000., depth_trunc=5., convert_rgb_to_intensity=False)
        cloud = o3d.geometry.PointCloud.create_from_rgbd_image(rgbd,intrinsic)
        cloud.transform(orientation)
        if args.voxel > 0:
            cloud = cloud.voxel_down_sample(args.voxel)
        if cloud.is_empty():
            raise RuntimeError(f'Kinect {i}: empty cloud')
        clouds.append(cloud)
    # Save only after all requested cameras have been captured successfully.
    for i, cloud in enumerate(clouds):
        path = out / f'kinect{i}.ply'
        if not o3d.io.write_point_cloud(str(path),cloud):
            raise RuntimeError(f'Failed to save {path}')
        print(f'Saved {path}: {len(cloud.points):,} points')
    if args.capture_only:
        print('Capture complete. No merged file or viewer generated.')
        return
    palette = [[0,.5,1],[1,.2,0],[.1,.85,.25],[.85,.25,1],[1,.8,.1],[0,.8,.8]]
    combined = o3d.geometry.PointCloud()
    for i, cloud in enumerate(clouds):
        cloud.transform(poses[i])
        if not args.rgb:
            cloud.paint_uniform_color(palette[i % len(palette)])
        combined += cloud
    if not args.calibrated and args.count > 1:
        print('WARNING: merge uses manual or identity poses, not verified calibration.')
    path = out / 'merged.ply'
    if not o3d.io.write_point_cloud(str(path),combined):
        raise RuntimeError(f'Failed to save {path}')
    print(f'Saved {path}: {len(combined.points):,} points')
    axis = o3d.geometry.TriangleMesh.create_coordinate_frame(size=.3)
    o3d.visualization.draw_geometries([combined,axis],window_name='Multi Kinect Capture',width=1280,height=720)


if __name__ == '__main__':
    main()
