#!/usr/bin/env python3
"""ORB-SLAM3 settings (v1.0 format) for a EuRoC/ASL folder with Kalibr files.

Reads camchain.yaml and imu0.yaml (Kalibr format) from the export and writes
the settings for stereo-inertial (two cameras) or monocular-inertial (one
camera). Tracking parameters are those of the stock examples closest to each
camera: EuRoC for the pinhole stereo pair, TUM-VI for the fisheye. Loop
closure is disabled, so the result is odometry, and IMU.fastInit is set.

Usage: make_orbslam3_config.py <euroc_dir> <out.yaml> --cams cam0,cam1|cam2
"""
import argparse

import numpy as np
import yaml


def matrix(name, T):
    rows = ',\n         '.join(', '.join(f'{v + 0.0:.12g}' for v in row) for row in T)
    return f'{name}: !!opencv-matrix\n  rows: 4\n  cols: 4\n  dt: f\n  data: [{rows}]\n'


def camera(idx, c):
    fx, fy, cx, cy = c['intrinsics']
    k = [float(v) for v in c['distortion_coeffs']]
    lines = [f'Camera{idx}.fx: {fx}', f'Camera{idx}.fy: {fy}', f'Camera{idx}.cx: {cx}', f'Camera{idx}.cy: {cy}']
    if c['distortion_model'] == 'equidistant':
        lines += [f'Camera{idx}.k{i + 1}: {v}' for i, v in enumerate(k[:4])]
    else:
        lines += [f'Camera{idx}.k1: {k[0]}', f'Camera{idx}.k2: {k[1]}', f'Camera{idx}.p1: {k[2]}',
                  f'Camera{idx}.p2: {k[3]}']
    return '\n'.join(lines) + '\n'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('euroc')
    ap.add_argument('out')
    ap.add_argument('--cams', default='cam0,cam1')
    a = ap.parse_args()
    chain = yaml.safe_load(open(f'{a.euroc}/camchain.yaml'))
    imu = yaml.safe_load(open(f'{a.euroc}/imu0.yaml'))
    cams = [chain[n] for n in a.cams.split(',')]
    fisheye = cams[0]['distortion_model'] == 'equidistant'
    t = np.loadtxt(f'{a.euroc}/mav0/{a.cams.split(",")[0]}/data.csv', delimiter=',', usecols=0, ndmin=1)
    fps = round(1e9 / np.median(np.diff(t)))
    T_c1_imu = np.array(cams[0]['T_cam_imu'], dtype=float)
    w, h = cams[0]['resolution']
    s = '%YAML:1.0\nFile.version: "1.0"\n'
    s += f'Camera.type: "{"KannalaBrandt8" if fisheye else "PinHole"}"\n'
    for i, c in enumerate(cams):
        s += camera(i + 1, c)
    s += f'Camera.width: {w}\nCamera.height: {h}\nCamera.fps: {fps}\nCamera.RGB: 1\n'
    if len(cams) == 2:
        T_c2_imu = np.array(cams[1]['T_cam_imu'], dtype=float)
        s += 'Stereo.ThDepth: 60.0\n' + matrix('Stereo.T_c1_c2', T_c1_imu @ np.linalg.inv(T_c2_imu))
    s += matrix('IMU.T_b_c1', np.linalg.inv(T_c1_imu))
    s += (f'IMU.NoiseGyro: {imu["gyroscope_noise_density"]}\n'
          f'IMU.NoiseAcc: {imu["accelerometer_noise_density"]}\n'
          f'IMU.GyroWalk: {imu["gyroscope_random_walk"]}\n'
          f'IMU.AccWalk: {imu["accelerometer_random_walk"]}\n'
          f'IMU.Frequency: {float(imu["update_rate"])}\n'
          # Smooth motion (vehicles) never passes the stereo-inertial check of acceleration
          'IMU.fastInit: 1\n')
    n = 1500 if fisheye else (1200 if len(cams) == 2 else 1000)
    s += (f'ORBextractor.nFeatures: {n}\nORBextractor.scaleFactor: 1.2\nORBextractor.nLevels: 8\n'
          'ORBextractor.iniThFAST: 20\nORBextractor.minThFAST: 7\nloopClosing: 0\n')
    s += ('Viewer.KeyFrameSize: 0.05\nViewer.KeyFrameLineWidth: 1.0\nViewer.GraphLineWidth: 0.9\n'
          'Viewer.PointSize: 2.0\nViewer.CameraSize: 0.08\nViewer.CameraLineWidth: 3.0\n'
          'Viewer.ViewpointX: 0.0\nViewer.ViewpointY: -0.7\nViewer.ViewpointZ: -1.8\n'
          'Viewer.ViewpointF: 500.0\nViewer.imageViewScale: 1.0\n')
    open(a.out, 'w').write(s)


if __name__ == '__main__':
    main()
