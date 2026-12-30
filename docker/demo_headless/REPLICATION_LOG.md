---
venue: ICRA
year: 2023
repo: koide3__direct_visual_lidar_calibration
url: https://github.com/koide3/direct_visual_lidar_calibration
commit: 02a0dc0
paper: "General, Single-shot, Target-less, and Automatic LiDAR-Camera Extrinsic Calibration Toolbox"
languages: C++, Python
ros: ROS 2 Humble (upstream also supports ROS 1 Noetic and ROS 2 Jazzy)
upstream_docker: prebuilt image works (koide3/direct_visual_lidar_calibration:humble); upstream Dockerfiles read, not built
replication_files: docker/Dockerfile.demo, docker/run_demo.sh, docker/xvfb_entrypoint.sh, docker/evaluate.py, docker/sift_matches.py, docker/criterion.txt, docker/demo_data/
base_image: koide3/direct_visual_lidar_calibration:humble
gpu_required: "no"
data: "downloaded Zenodo 7780490 (CC BY 4.0): livox.tar.gz 2.2 GB, ouster.tar.gz 1.5 GB; one reduced bag (13 MB) bundled for the demo"
demo: "calibrate one Livox bag (every 4th point) from two starts and compare with the calibration published in docs/example.md"
run_command: docker build -f docker/Dockerfile.demo -t osrr/koide3__direct_visual_lidar_calibration:demo docker && docker run --rm --init osrr/koide3__direct_visual_lidar_calibration:demo
result: partial
result_detail: "Full automatic pipeline (SuperGlue) on the authors' 5 Livox bags: 0.3 mm / 0.001 deg from their published result; but only 6 of 10 perturbed starts (up to 0.5 m, 1 deg) converge (criterion 8), the single-bag demo prints FAIL, and the paper's tables cannot be checked (data not released)"
fixes: "Xvfb with software OpenGL for headless use; no change to upstream code"
image_size: 4.09 GB
build_minutes: 1
work_minutes: 260
date: "2026-12-29"
---

> This is the log of the first replication. File names such as `docker/Dockerfile.demo` belong to the branch
> `osrr-replication` of our fork, not to this folder. The tests made for this pull request are in the last section,
> "Test of this branch"; they correct three statements, marked with [1] to [3].

## Summary

The toolbox estimates the pose of a camera relative to a LiDAR without a target. It matches the image with a LiDAR intensity image (SuperGlue), then minimises the normalised information distance (NID) between them.

With the authors' public Livox example, the full pipeline gives the calibration printed in their documentation almost exactly. The refinement is less tolerant to a poor start than expected: 4 of 10 starts inside the paper's own limits for a good initial guess [1] end 0.18 to 0.38 m away. Tables I to V cannot be checked, because the 15 pairs per sensor combination and the target-based references are not in the public record. The result is therefore `partial`.

## Repository

- C++ programs `preprocess`, `initial_guess_manual`, `initial_guess_auto`, `calibrate`, `viewer`, and `scripts/find_matches_superglue.py`. The README says MIT; there is no LICENSE file.
- The sources in the upstream image are identical to commit 02a0dc0 (`diff -r` of `src`, `include`, `cmake`, `scripts`, `CMakeLists.txt`, `package.xml`).
- The upstream Dockerfile looks buildable: Ceres is pinned to a commit, but the base `koide3/gtsam_docker:humble` is not pinned. It was not built.
- The paper describes Nelder-Mead for the refinement. The default of the code is BFGS (`nid_bfgs`), and all runs here use the default.

## Steps

1. The pass criterion was written before any run (`docker/criterion.txt`), points C1 to C6.
2. Downloaded Livox (5 bags) and Ouster (2 bags); the MD5 sums match Zenodo. `faro.tar.gz` was downloaded but not tested.
3. `calibrate --background --auto_quit` runs without interaction. All runs used Xvfb with software OpenGL; whether it works without a display was not tested.
4. SuperGlue was first left out because of its licence. Two stand-ins with OpenCV SIFT were tried: plain matches failed on Livox (6.5 m, 23.7 deg). Matches searched only within 200 pixels of a hand-written nominal mounting gave 0.064 m, 0.29 deg. This prior is itself close to the solution, so it says nothing about the automatic guess.
5. The SuperGlue licence was accepted later. Point C7 was then added to the criterion, dated, after the C1 result was known and before any SuperGlue run. The original points were not changed.
6. SuperGlue ran on the CPU with the released outdoor weights, mounted read-only in a local image. **Its licence allows non-commercial research only. It is not in the demo image, nor in this repository, and is not redistributed.**
7. Two mistakes in `docker/evaluate.py` (own code) were fixed: a wrong array axis, and a number type that JSON could not write. The scores were computed after the fixes.

## Result

Distances between `T_lidar_camera` poses. "Published" is the 5-bag Livox result in `docs/example.md`.

| Point | Threshold | Observed | |
| --- | --- | --- | --- |
| C1 Livox, 5 bags, from the published initial guess, against published | 0.010 m, 0.132 deg | below 0.0001 m, 0.0001 deg | pass |
| C2 ten perturbed starts (up to 0.5 m, 1.0 deg) | 8 of 10 within 0.059 m, 0.579 deg of C1 | **6 of 10** | **fail** |
| C3 each Livox bag alone, mean distance to C1 | 0.059 m, 0.579 deg | 0.016 m, 0.168 deg (worst 0.031 m, 0.317 deg) | pass |
| C4 own NID code, C1 result against start and 30 poses at 0.05 m, 0.5 deg | lower than all | 4.7448; start 4.7461; others 4.765 to 4.822 | pass |
| C5 own depth-edge score against 30 poses at 0.10 m, 1.0 deg | higher than 27 | higher than 30 | pass |
| C6 Ouster, bag 1 against bag 2 | 0.061 m, 0.529 deg | 0.020 m, 0.215 deg | pass |
| C7 SuperGlue, Livox: initial guess / final, against published | 0.5 m, 1.0 deg / 0.010 m, 0.132 deg | 0.013 m, 0.097 deg / 0.0003 m, 0.0008 deg | pass |
| C7 SuperGlue, Ouster: initial guess / final, against the run from the SIFT guess | 0.5 m, 1.0 deg / 0.034 m, 0.414 deg | 0.058 m, 0.887 deg / 0.0003 m, 0.003 deg | pass |

- **C2:** the six good runs agree within 0.0008 m and 0.005 deg. Seeds 4, 5, 7 and 8 stop at 0.28, 0.38, 0.33 and 0.18 m, with a higher cost (4.800 to 4.804 against 4.744 to 4.745), so the cost shows which result is better. Local minima, or the loose stopping rule of the outer loop (0.1 m, 0.5 deg, `visual_camera_calibration.hpp:16`)? Not confirmed [2].
- **C3** starts from the published guess, already 0.013 m from the solution. It shows that one bag does not pull the result away, not that one bag is enough from a poor start.
- **C5:** the published initial guess scores slightly better than the final result on this measure (1.871 against 1.855). It separates poses 0.10 m apart, not 0.01 m. For Ouster (no threshold), the result beats 30 of 30 poses on NID and 29 of 30 on edges.
- **C7:** the SuperGlue guess for Livox is 0.0002 m from the published automatic guess. RANSAC kept 229 of 1999 matches for Livox, but only 7 of 504 for Ouster. The Ouster guess is near the 1 deg limit and has no released reference.
- **Paper, for orientation only (other data and references):** single-shot averages are 0.043 m, 0.374 deg (Table I, Ouster) and 0.059 m, 0.579 deg (Table II, Livox).
- **Overlays:** by eye, the points follow buildings, trees, poles and the bicycle shelter in one Livox and one Ouster image.

Demo (single bag, every 4th point), same numbers in two runs:

```
[demo] start published: 0.0127 m 0.0938 deg from the published result -> after calibration 0.0198 m 0.3050 deg; NID 9.213231e-01 -> 9.199772e-01; 28 s
[demo] start perturbed: 0.3074 m 0.2428 deg from the published result -> after calibration 0.2886 m 1.4040 deg; NID 9.366837e-01 -> 9.268525e-01; 52 s
[demo] RESULT: FAIL
```

The demo threshold (0.10 m, 1.0 deg for both starts) was fixed beforehand and kept [3]. With all points of the same bag, the perturbed start ends at 0.104 m, 0.321 deg: better, but still just outside.

Times with 2 CPUs on a shared machine (load 1.3 to 5.6), not comparable with Table V: preprocessing 17 s (Livox) and 74 s (Ouster); SuperGlue on CPU 258 s and 160 s; calibration of 5 Livox bags 221 to 1950 s, of 2 Ouster bags 203 to 519 s.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/koide3__direct_visual_lidar_calibration.git
cd koide3__direct_visual_lidar_calibration
docker build -f docker/Dockerfile.demo -t osrr/koide3__direct_visual_lidar_calibration:demo docker
docker run --rm --init osrr/koide3__direct_visual_lidar_calibration:demo      # about 2 minutes, prints FAIL (see above)
```

Full data: extract `livox.tar.gz` from https://zenodo.org/records/7780490 into `<data>` (writable by uid 1001), then prefix each command with
`docker run --rm --init -v <data>:/data osrr/koide3__direct_visual_lidar_calibration:demo`:

```
ros2 run direct_visual_lidar_calibration preprocess -a /data/livox /data/pre          # add -d for Ouster
python3 /opt/demo/evaluate.py setinit /data/pre refinit                               # published start; add --seed N to perturb it
ros2 run direct_visual_lidar_calibration calibrate /data/pre --background --auto_quit
python3 /opt/demo/evaluate.py compare /data/pre/calib.json ref
```

C2 perturbs the C1 result: use its `calib.json` instead of `refinit`. For the automatic guess, read the SuperGlue licence first, then follow `docs/example.md` (`--rotate_camera 90` for Livox).

## Limitations / notes

- Not tested: the paper's tables, omnidirectional and fisheye cameras, the edge-based baseline, the manual guess GUI, Nelder-Mead (tested later, see the last section), the ROS 1 version and the camera-to-map example.
- The Ouster comparison has no external reference: it only shows agreement between bags and between starts.
- The bundled demo bag is derived from the dataset of Kenji Koide (CC BY 4.0); the changes are listed in `docker/demo_data/ATTRIBUTION.txt`.

## Reviewer note (2026-12-29)

All pose distances (C1 to C3, C6, C7, SIFT) recomputed from the `calib.json` files with our own code; every value matches, including 6 of 10 for C2. The refinement did run in C1 (cost 4.7472 to 4.7448 over 7 iterations). The demo image was searched: it holds only the upstream wrapper script for SuperGlue, no SuperGlue code or weights. The NID and edge scores (C4, C5) were not recomputed. The owner of this project accepted the SuperGlue licence before that part was run.

## Test of this branch

Done on 2026-12-30 on another computer, with 2 CPU cores and no GPU, on the image `koide3/direct_visual_lidar_calibration:humble` of 2 January 2026 (its sources are identical to 02a0dc0). SuperGlue was not used.

**Files.** The demo is new: it uses the five published bags in place of the reduced bag of the first replication, and criterion C1, unchanged. The start itself does not meet this criterion (0.0127 m, limit 0.010 m), so the refinement has to work for a `PASS`. The perturbed starts are a separate script, which prints a count and no verdict.

**Without a display.** In the prebuilt image, `calibrate --background --auto_quit` stops with "The DISPLAY environment variable is missing" and a segmentation fault. With Xvfb it runs.

**C1 again:** 0.0000 m and 0.0000 deg from the published result (the translations agree to about 1e-13 m). Pass.

**C2 again, and with Nelder-Mead.** The ten starts, limits and seeds are those of the first replication. "Step 0.1" is `--nelder_mead_init_step 0.1`, the default of the class in `include/dfo/nelder_mead.hpp`; `calibrate` sets 0.001. We decided on this third run after seeing the results of the first two.

| Seed | Start | `nid_bfgs` (default) | `nid_nelder_mead` | `nid_nelder_mead`, step 0.1 |
| --- | --- | --- | --- | --- |
| 0 | 0.32 m, 0.27 deg | 0.001 m, 0.00 deg | **0.165 m, 0.22 deg** | 0.002 m, 0.06 deg |
| 1 | 0.26 m, 0.95 deg | 0.001 m, 0.00 deg | **0.179 m, 0.39 deg** | 0.002 m, 0.04 deg |
| 2 | 0.13 m, 0.30 deg | 0.001 m, 0.00 deg | 0.009 m, 0.02 deg | 0.001 m, 0.03 deg |
| 3 | 0.04 m, 0.24 deg | 0.001 m, 0.00 deg | 0.007 m, 0.03 deg | 0.005 m, 0.07 deg |
| 4 | 0.47 m, 0.51 deg | **0.275 m, 0.47 deg** | **0.473 m, 0.85 deg** | **0.182 m, 0.35 deg** |
| 5 | 0.40 m, 0.81 deg | **0.377 m, 0.89 deg** | **0.394 m, 0.72 deg** | **0.331 m, 0.56 deg** |
| 6 | 0.27 m, 0.34 deg | 0.000 m, 0.00 deg | 0.007 m, 0.07 deg | 0.001 m, 0.04 deg |
| 7 | 0.31 m, 0.90 deg | **0.330 m, 0.56 deg** | **0.305 m, 0.53 deg** | **0.341 m, 0.51 deg** |
| 8 | 0.16 m, 0.99 deg | **0.182 m, 0.24 deg** | **0.170 m, 0.30 deg** | **0.239 m, 0.46 deg** |
| 9 | 0.44 m, 0.29 deg | 0.001 m, 0.00 deg | **0.434 m, 0.86 deg** | 0.001 m, 0.03 deg |
| Came back | | **6 of 10** | **3 of 10** | **6 of 10** |

Failed starts are in bold. "Came back" is within 0.059 m and 0.579 deg of the C1 result. The limit of C2 (8 of 10) is not met by any of the three.

**Why do they stop?**

- *The stopping rule of the outer loop (0.1 m, 0.5 deg)*: not the reason with BFGS. We started `calibrate` again from the four failed results, and they moved by at most 0.0001 m and 0.008 deg. With Nelder-Mead it is the reason for two of the seven failures: seeds 0 and 1 arrive after a second or third run (0.0015 m and 0.0060 m), the other five stay.
- *The cost*: our own NID code gives the same values as the program. On the straight path from the four failed BFGS results to the solution, the cost is nearly flat (4.80 to 4.81) for more than half of the way. It rises by 0.002 to 0.005 first for seeds 5, 7 and 8, and goes down slowly for seed 4. It falls to 4.745 only near the solution. So the optimizer stops on a flat part with small local minima.
- *Recognising them*: with BFGS, the final cost is 4.744 to 4.745 for the six good runs, and 4.800 to 4.804 for the four others.

**Final test**, from a fresh clone of this branch with a new build: the demo ends with `PASS` (same numbers, `calibrate` 118 s), and `run_starts.sh nid_bfgs 3 8` gives the values of the table again (seed 3 came back, seed 8 did not). `get_data.sh` was tested with the complete archive already in place (checksum and extraction), the download itself was made with the same command by hand.

**Corrections to the log above**

- [1] The paper uses 0.5 m and 1.0 deg to decide if an *automatic initial guess* was successful. It does not say that the refinement converges from every start within these limits. The perturbed starts are our own test, not a claim of the paper.
- [2] Now examined: see "Why do they stop?".
- [3] The branch `osrr-replication` does not contain the point cloud of the reduced bag (`.ply`), so its demo stops with "failed to open ... .ply" when it is built from a clone. The numbers above came from a complete copy. This folder does not use that bag.

**Not tested here:** Ouster, SuperGlue, `initial_guess_manual`, the scores C4 and C5, ROS 1 and Jazzy. Ten starts on one data set give only a rough rate.
