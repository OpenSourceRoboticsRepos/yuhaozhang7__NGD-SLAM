# CLAUDE.md

NGD-SLAM (IROS 2025): RGB-D visual SLAM for dynamic scenes that runs on a CPU only. Fork of ORB-SLAM3 (C++14).

## What is added to ORB-SLAM3

- `src/YOLO.cc`: semantic thread. YOLO-fastest-xl (`Thirdparty/YOLO`, OpenCV DNN, 320x320) finds people; each box
  is refined to a mask with the depth median and connected components. Latest input / latest output slots.
- `Tracking::GrabImageRGBD` (`src/Tracking.cc`): tracks without waiting for YOLO (only frame 1 waits).
  - `PredictCurrentMask`: mask propagation (LK flow of points in the last mask, DBSCAN with depth, new mask).
  - `TrackWithOpticalFlow`: LK flow of static points + PnP RANSAC for every frame.
  - ORB extraction and the normal ORB-SLAM3 `Track()` only on keyframes (`NeedNewKeyFrame`).
- It prints the running mean "Average processing time of GrabImageRGBD()" after each frame.

## Build and run

- Upstream: `build.sh` (DBoW2, g2o, Sophus, vocabulary, library, examples). Needs OpenCV >= 4.4, Eigen, Pangolin,
  Boost.Serialization, OpenSSL. All CMake files use `-march=native`.
- `Examples/RGB-D/rgbd_tum <ORBvoc.txt> <TUM3.yaml> <sequence> <associations>`; association files are in
  `Examples/RGB-D/associations`. Run it from a folder that contains `Thirdparty/YOLO` (relative path in
  `src/System.cc`). It writes `CameraTrajectory.txt` and `KeyFrameTrajectory.txt` to the working directory.
- The viewer is a constructor argument in `rgbd_tum.cc` (hard-coded `true`).

## Docker replication

- `Dockerfile`: Ubuntu 22.04, distribution OpenCV 4.5.4, Pangolin v0.8, evo. The viewer flag is set to false in the image.
- `docker/get_tum.sh <data>`: downloads the four fr3 walking sequences.
- `docker/run_demo.sh`: 5 runs per sequence. `docker/evaluate.py`: ATE/RPE, medians, comparison with Table I.
- `.gitignore` ignores files without a known extension: use `git add -f Dockerfile` and check `docker/`.
- `docker/robustness.patch` + `docker/Dockerfile.patched`: diagnostic variant with guards for two crash sites and a
  constant-velocity pose when optical flow fails. The default demo does not use it.
- Build g2o through the main CMake project (`--target g2o`): alone, GCC 11 compiles it as C++17 and the program aborts.
- Known state: xyz, half and static match Table I; rpy often loses tracking near frame 160 and then aborts.
