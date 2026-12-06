# CLAUDE.md

## What this is

Official C++ implementation of **IPC** (Olivastri & Pretto, *IPC: Incremental Probabilistic
Consensus-based Consistent Set Maximization for SLAM Backends*, ICRA 2024). IPC is an outlier
rejection front-end for pose-graph SLAM back-ends: loop-closure candidates are processed
incrementally (sorted by the newest vertex they touch); each candidate is tested by optimizing a
local sub-problem (the odometry chain between its endpoints, plus already-accepted loops that
overlap it, which have "veto power") with g2o and accepting it if the resulting chi2 is below a
threshold. Accepted loops form the (approximate) maximum consistent set; a final global
optimization with odometry + accepted loops gives the trajectory.

## Layout

- `src/consensus.cpp`, `include/ipc/consensus.hpp` - the `IPC<EDGE,VERTEX>` class (`agreementCheck`).
- `src/consensus_utils.cpp` - voter robustification (odometry information scaled by `s_factor`),
  guess propagation, chi2 agreement test.
- `src/simulation.cpp` - `simulating_incremental_data`: feeds loops one by one, computes
  precision/recall against the ground truth labelling, final optimization, writes `<output>` (x y theta
  per vertex) and `<output minus 3 chars>PR` (precision recall / total and per-constraint time).
- `src/utils.cpp` - g2o problem loading (`dl_var` solver), odometry init, config reader.
- `examples/ipc_tester_2D.cpp`, `ipc_tester_3D.cpp` - testers; `graph_fixer.cpp` reorders 3D loops.
- `scripts/generateDataset.py` - vertigo outlier injection (appends random loop closures at the end).
- `bash/ipc_experiments_{2D,3D}.sh` - the authors' Monte Carlo experiment drivers (need `yq`).
- `cfg/2D|3D/*.yaml` - per-dataset params. **Stale**: they lack `s_factor`, `k_buddies`,
  `use_best_k_buddies`, `use_recovery`, which `readConfig` requires (yaml-cpp throws otherwise);
  the bash scripts add them (`s_factor=10`, `k_buddies=2`, `use_recovery=true`, thresholds 10.64).

## Ground-truth convention

`canonic_inliers` = number of loop closures in the clean graph. `splitProblemConstraints` iterates
`optimizer.edges()` (a pointer-ordered `std::set`) and labels the first `canonic_inliers` loops
(|id difference| > 1) as inliers; this relies on edges being allocated in file order (checked by
`docker/robust_baseline`, which prints `edgeset_vs_file_order_mismatches`). The `ground_truth`
trajectory file is read but only needed for external ATE (authors used SE-Sync + srrg2-hipe).

## Build (native)

Needs g2o tag `20201223_git`, Eigen3, yaml-cpp, glog, Boost, SuiteSparse (csparse header is
included). `CMakeLists.txt` hard-codes `G2O_ROOT` to the author's home; `cmake/FindG2O.cmake`
falls back to `/usr/local`.

```
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j3
./build/ipc_tester_2D -c params.yaml
```

## Docker (replication)

- `Dockerfile` (root): Ubuntu 20.04, g2o 20201223_git built from source into `/usr/local`,
  the authors' public Google Drive datasets (README link; fetched with `gdown`) in
  `/data/2D/{CSAIL,FR079,FRH,INTEL,M3500,MIT}/{graph.g2o,GT.txt}` (GT = SE-Sync solution;
  FR079 converted from TORO information order), IPC in `/ipc/build`.
- `docker/run_demo.sh` (default CMD, INTEL CSAIL MIT FR079 at 50/100% outliers, ~1 min): for each
  dataset, sanity-check a plain LS solve of the clean graph against GT.txt, spoil with N% outliers
  (`generateDataset.py --seed`), run `ipc_tester_2D` (s_factor=10, thresholds 10.64 as in
  `bash/ipc_experiments_2D.sh`; results are very sensitive to these), run g2o robust-kernel baselines
  (DCS, GM, Huber; inlier = final chi2 < 5.991), compute ATE/RPE (`docker/ate.py`) and print a
  summary and `[demo] RESULT: PASS|FAIL` (PASS if IPC mean F1 >= 0.8).
- `docker/robust_baseline.cpp`, `docker/ate.py` - replication helpers.

```
docker build --progress=plain -t osrr/emilioolivastri__ipc:demo .
docker run --rm --cpus=3 --name osrr_ipc osrr/emilioolivastri__ipc:demo
docker run --rm --cpus=3 -e DATASETS="INTEL MIT" -e OUTLIERS="10 50 100" -e RUNS=3 osrr/emilioolivastri__ipc:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/emilioolivastri__ipc:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/emilioolivastri__ipc:demo osrr/emilioolivastri__ipc:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
