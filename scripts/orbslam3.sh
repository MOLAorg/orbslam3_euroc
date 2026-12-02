#!/bin/bash
# ORB-SLAM3 inertial odometry on a EuRoC/ASL folder with Kalibr files, loop
# closure off: stereo-inertial (two cameras) or monocular-inertial (one
# camera), with real-time playback as in the EuRoC examples.
# Writes settings.yaml, run.log and est.tum (IMU pose, time in seconds) in
# out_dir.
# Usage: orbslam3.sh <euroc_dir> <out_dir> cam0,cam1|cam2
# ORB_SLAM3_DIR: the patched and built ORB-SLAM3 (default: ~/ORB_SLAM3).
set -u
E=$(realpath "$1")
OUT=$(realpath -m "$2")
CAMS=$3
ORB=${ORB_SLAM3_DIR:-$HOME/ORB_SLAM3}
HERE=$(dirname "$(realpath "$0")")
mkdir -p "$OUT" && cd "$OUT" || exit 1
python3 "$HERE/make_orbslam3_config.py" "$E" settings.yaml --cams "$CAMS" || exit 1
first=${CAMS%%,*}
grep -v '^#' "$E/mav0/$first/data.csv" | cut -d, -f1 > times.txt
if [ "$CAMS" = "${CAMS/,/}" ]; then
	# The monocular example reads mav0/cam0: a tree with the chosen camera as cam0
	mkdir -p seq/mav0
	ln -sfn "$E/mav0/$CAMS" seq/mav0/cam0
	ln -sfn "$E/mav0/imu0" seq/mav0/imu0
	bin=$ORB/Examples/Monocular-Inertial/mono_inertial_euroc
	data=$OUT/seq
else
	bin=$ORB/Examples/Stereo-Inertial/stereo_inertial_euroc
	data=$E
fi
/usr/bin/time -f "%e s wall, %M KB" "$bin" "$ORB/Vocabulary/ORBvoc.txt" settings.yaml "$data" times.txt orb \
	> run.log 2>&1
# f_orb.txt: IMU (body) poses of every frame, time in nanoseconds
if [ -s f_orb.txt ]; then
	awk '{printf "%.9f %s %s %s %s %s %s %s\n", $1 * 1e-9, $2, $3, $4, $5, $6, $7, $8}' f_orb.txt > est.tum
fi
