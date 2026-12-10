# CLAUDE.md

## What this is

SVN-ICP (Ma, Zhang, Toussaint, RA-L 2025): ICP-based LiDAR odometry whose registration is solved with
Stein Variational Newton (SVN) over a set of 6-DoF pose particles, so every scan alignment also yields a
pose covariance (particle spread). Optionally fused with an IMU in a loosely coupled error-state Kalman
filter (LIO). ROS 2 (Humble or newer), C++17, LibTorch used as a GPU tensor library (no network, no
training), a pytorch3d-derived CUDA KNN kernel, GTSAM for poses, robin-map voxel hash map.

## Layout

- `stein_msgs/` — ROS 2 messages (SteinParticle, SteinParticleArray, SteinParameters, Variance, Runtime).
- `svn-icp/` — the `svn-icp` package:
  - `src/core/SVNICP.cpp` — SVN-ICP (Newton-type Stein update, per-particle Hessians, covariance from particles).
  - `src/core/SVGDICP.cpp` — SVGD-ICP base class (minibatch correspondences, kernel, particle bookkeeping).
  - `src/core/knn/` — KNN (CUDA `knn.cu` + CPU fallback), from pytorch3d.
  - `src/core/OdometryPipeline.cpp` — ROS node: subscribes PointCloud2 (+ IMU), crop/voxel downsample,
    constant-velocity prediction (`estimator: ICP`) or ESKF (`estimator: KF`), local VoxelHashMap,
    publishes `/svnicp/body_state` (nav_msgs/Odometry, covariance = SVN particle variance), particles, runtime.
  - `src/estimator/` — ESKF; `src/node/SVNICPNode.cpp` — executable `svnicp_lio_node`.
  - `config/*.yaml` — parameters for SubT-MRS and GEODE (see `config/README.md`); `launch/*.launch.py`.

Important: every tensor is created with `torch::kCUDA` hard-coded, so an NVIDIA GPU is required; there is
no CPU-only path. `CMakeLists.txt` hard-codes `CMAKE_PREFIX_PATH` to the author's libtorch; pass
`-DTorch_DIR=<libtorch>/share/cmake/Torch` instead.

## Build (native)

```
mkdir -p ~/svnicp_ws/src && cd ~/svnicp_ws/src && git clone https://github.com/LIS-TU-Berlin/SVN-ICP.git
cd .. && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DTorch_DIR=/path/libtorch/share/cmake/Torch
```
Dependencies: CUDA toolkit, LibTorch (cxx11 ABI, matching CUDA), GTSAM (+ gtsam_unstable), robin-map, PCL, TBB.

## Run

`ros2 launch svn-icp subt-mrs.launch.py` (or `geodeAlpha.launch.py`) and play the converted ROS 2 bag of the
dataset. The authors' Google Drive folder with the converted bags returned HTTP 404 (Dec 2026).

## Docker (replication)

- `Dockerfile` — `nvidia/cuda:11.8.0-devel-ubuntu22.04` + ROS 2 Humble (apt, incl. `ros-humble-gtsam`),
  robin-map v1.3.0 from source, LibTorch 2.5.0+cu118, colcon build (sm_86).
- `docker/run_demo.sh` (default CMD) — starts `svnicp_lio_node` with `docker/kitti.yaml` and runs
  `docker/kitti_svnicp_demo.py`, which streams a KITTI raw drive scan-by-scan (lock-step on
  `/svnicp/body_state`), prints per-scan pose and particle std, and evaluates against OXTS ground truth
  (ATE after SE(3) alignment, frame-to-frame RPE); ends with `[demo] RESULT: PASS|FAIL`.
- `docker/fetch_kitti.sh <data>` — downloads `2011_09_26_drive_0001` (108 scans) + calibration.
- `docker/fastdds.xml` — large SHM segment so ~2 MB scans are not fragmented over UDP.

```
docker build --progress=plain -t osrr/lis-tu-berlin__svn-icp:demo .
bash docker/fetch_kitti.sh <data>
docker run --rm --gpus all -e ROS_DOMAIN_ID=54 -v <data>:/data osrr/lis-tu-berlin__svn-icp:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/lis-tu-berlin__svn-icp:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/lis-tu-berlin__svn-icp:demo osrr/lis-tu-berlin__svn-icp:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
