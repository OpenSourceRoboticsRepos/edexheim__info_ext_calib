# CLAUDE.md

## What this is

`info_ext_calib` is the code for "Information-Theoretic Online Multi-Camera Extrinsic Calibration"
(Dexheimer, Peluse, Chen, Pritts, Kaess; RA-L 2022, DOI 10.1109/LRA.2022.3145061). It runs online
extrinsic calibration of a multi-camera rig (cam-to-body poses) from a stream of images and
(simulated, noisy) odometry. It cuts the stream into motion segments of keyframes, picks keyframes
with an entropy measure, and keeps a bounded database of the most informative segments. A segment
is kept when it lowers the maximum entropy over the extrinsic parameter partitions. The database is
optimized with a customized iSAM2/Dogleg (GTSAM) and is saved between sessions, so calibration can be
continued over several sequences.

## Build

The code is plain CMake with no ROS. It needs GTSAM (README commit f6ef1d6), OpenCV 4, Eigen 3.3, TBB,
Boost and Pangolin (commit bcf41ec).

```
mkdir build && cd build && cmake .. && make -j4 calibrate
```

`CMakeLists.txt` hard-codes `-march=native` and Release. GTSAM must be built with the same
march flags, or Eigen alignment errors appear.

## Run

```
cd build
./calibrate <dataset> <path> [sim.yaml] [max_segments]     # dataset: euroc
python ../scripts/clear_database.py euroc                   # reset the multi-session database
```

- `<path>` for EuRoC is `.../V1_02_medium/mav0/`. The trailing slash is needed because paths are concatenated.
  Each `camN/` needs a `sensor_opencv.yaml`: a copy of `sensor.yaml` with the header `%YAML:1.0` and
  `T_BS: !!opencv-matrix` plus `dt: d`.
- All paths are relative to `build/`: `../params/*.yaml`, `../params/stereo/<dataset>.yaml`,
  `../database/<dataset>/` (segments `*.dat` + `extrinsics.dat`), `../logs/timing/*.txt`, and the final
  results line is appended to `../calibration/logs/<dataset>.txt`. That last path means the repository
  folder must be named `calibration`.
- Initial extrinsics are the ground truth (`T_BS`) perturbed by `params/sim.yaml` (3e-2 rad / 3e-2 m sigmas).
  The odometry is the ground-truth relative pose with 1e-3 noise.
- Playback runs in real time (`sleep_until` on image timestamps). The Pangolin GUI is mandatory. The
  program ends when the sequence ends and prints `Final absolute error: <cam> <t m> <R rad>` and
  `Final relative cam pair error: ...`.

## Architecture

- `src/calibrate.cpp`: main program. Its threads are frame feeder, Frontend, SegmentConstruction,
  DatabaseThread, plus the GUI loop.
- `src/frontend/`: KLT/ORB tracking, RANSAC outlier rejection, keyframe selection
  (`keyframe_selection/EntropyKeyframeSelecter` is the paper's method; feature and motion variants are baselines).
- `src/backend/`: segment construction (stereo matching + triangulation, `segment_size` keyframes),
  `Segment::calcInfoContent`, `SegmentDatabase::proposeSegmentMinMaxEntropy` (bounded database,
  `max_segments`), `BatchSegmentDatabase` / `IncrementalSegmentDatabase` (`use_incremental`), `ISAM2Custom`.
- `src/camera_models/`: pinhole radtan/KB models. `src/data_reader/`: EuRoC reader. `src/stereo/`: stereo matching.
- `params/`: frontend.yaml, backend.yaml, sim.yaml, stereo/euroc.yaml.

## Docker (replication)

- `Dockerfile`: Ubuntu 20.04 plus GTSAM and Pangolin at the README commits. The repo is copied to
  `/calibration` and the build is in `/calibration/build`. The default CMD is `docker/run_demo.sh`.
- `docker/fetch_euroc.sh` + `docker/remote_zip.py`: fetch EuRoC V1_02_medium in ASL format. This is a
  668 MB zip, range-extracted from the ETH Research Collection `vicon_room1.zip`.
- `docker/euroc_to_opencv.py`: writes `sensor_opencv.yaml`.
- `docker/run_demo.sh`: clears the database and runs `calibrate` under `xvfb-run` for each sequence in `$SEQS`.
  It then calls `docker/summarize.py`, which prints the init and final errors and the segment counts, followed by
  `[demo] RESULT: PASS|FAIL`.

```
docker/fetch_deps.sh /path/to/deps   # GTSAM f6ef1d6, Pangolin bcf41ec, Eigen 3.4.0 tarballs
docker build --progress=plain --build-context deps=/path/to/deps -t osrr/edexheim__info_ext_calib:demo .
docker/fetch_euroc.sh /path/to/euroc
docker run --rm --name osrr_infoextcalib -v /path/to/euroc:/data:ro -v /path/to/out:/out osrr/edexheim__info_ext_calib:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/edexheim__info_ext_calib:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/edexheim__info_ext_calib:demo osrr/edexheim__info_ext_calib:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
