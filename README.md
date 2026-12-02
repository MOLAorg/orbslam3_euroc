# orbslam3_euroc

Runs [ORB-SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3) as inertial odometry (loop closure
off) on a EuRoC / ASL folder with Kalibr calibration files: stereo-inertial on a pinhole pair,
or monocular-inertial on one camera, e.g. a fisheye. It is the ORB-SLAM3 baseline of the camera
sequences of [MVSim-SLAM-Bench](https://github.com/MOLAorg/mvsim_lio_benchmark), whose
`rawlog-to-euroc` tool exports a sequence to this layout. Any EuRoC-style folder with Kalibr
files works.

This repository is GPL-3.0-or-later because it patches ORB-SLAM3 and its settings derive from
the ORB-SLAM3 example settings. The dataset tools stay BSD-3-Clause in their own repository.
The OpenVINS baseline is in [ov_euroc](https://github.com/MOLAorg/ov_euroc).

## Build

```bash
git clone https://github.com/UZ-SLAMLab/ORB_SLAM3.git ~/ORB_SLAM3
cd ~/ORB_SLAM3
git checkout 4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4
git apply /path/to/orbslam3_euroc/orb_slam3.patch
./build.sh   # needs OpenCV 4, Eigen 3 and Pangolin, as upstream
```

`orb_slam3.patch` changes:

- **C++17:** needed by current compilers and dependencies.
- **`mnFullBAIdx`:** an `int` instead of a `bool`, since it is incremented (compile error with
  C++17).
- **Loop closure off:** with `loopClosing: 0`, the loop-closing thread never took keyframes out
  of its queue and dereferenced an uninitialized keyframe pointer (a crash, by chance). The
  keyframe is now popped and the pointer initialized.
- **`IMU.fastInit`:** read again from v1.0 settings files, whose loader ignored it. It skips the
  check of enough acceleration before the IMU initialization, which smooth motion (cars,
  wheeled robots) never passes in stereo-inertial mode.
- **Monocular-inertial example:** runs without the viewer, as the stereo-inertial one.

## Use

```bash
ORB_SLAM3_DIR=~/ORB_SLAM3 scripts/orbslam3.sh EXPORT_DIR OUT_DIR cam0,cam1   # stereo-inertial
ORB_SLAM3_DIR=~/ORB_SLAM3 scripts/orbslam3.sh EXPORT_DIR OUT_DIR cam2        # monocular-inertial
```

- **Settings:** `scripts/make_orbslam3_config.py` writes the v1.0 settings file from the export's
  `camchain.yaml` and `imu0.yaml`:
  - cameras: pinhole with radial-tangential distortion, or Kannala-Brandt (Kalibr
    `equidistant`);
  - extrinsics `T_b_c1` (and `T_c1_c2` for a pair) and IMU noise from the Kalibr files;
  - tracking parameters from the closest stock example: EuRoC for a pinhole pair, TUM-VI for a
    fisheye;
  - `loopClosing: 0` and `IMU.fastInit: 1`.
- **Playback:** real time, as in the EuRoC examples. Runs are not exactly repeatable, since
  ORB-SLAM3 is multi-threaded.
- **Output:** `OUT_DIR/est.tum`, the IMU pose of every frame in TUM format (time in seconds, in
  the IMU clock), and `run.log`.
