# README-port — the CBGL ROS 2 port

Everything here is about `src/cbgl_ros2/`: what it is, what it was ported from,
what defaults it uses and why, how to build and run the offline harness, and —
at the end and in detail — **what has not been verified**.

This file is mirrored at `src/cbgl_ros2/tools/README-port.md`. Keep the two in
step.

* The deviation ledger, with `file:line` for every change to CBGL's algorithm:
  `src/cbgl_ros2/PORT-NOTES.md`.
* Licences and provenance of every vendored file: `src/cbgl_ros2/LICENSES.md`.

---

## 1. What the package contains

```
src/cbgl_ros2/
├── CMakeLists.txt                 ament_cmake; drops csm; BUILD_OFFLINE_HARNESS option
├── package.xml                    Jazzy deps: rclcpp, sensor_msgs, geometry_msgs,
│                                  nav_msgs, std_srvs, tf2/tf2_ros/tf2_geometry_msgs,
│                                  eigen, cgal, libfftw3, pkg-config. No csm.
├── LICENSES.md                    provenance and licence of every vendored file
├── PORT-NOTES.md                  every deviation from cbgl@master, with file:line
├── README.md                      package overview
├── cmake/cbgl_ros2-extras.cmake   makes PkgConfig::FFTW3 available downstream
├── config/
│   ├── params_cbgl.yaml           CBGL's names and values, plus what this port adds
│   └── params_fsm.yaml            CBGL's names and values (size_scan dropped: unread)
├── launch/cbgl.launch.xml         namespace + both parameter files, as cbgl.launch did
├── include/
│   ├── cbgl_ros2/cbgl_core.hpp    the ROS-free entry point
│   └── utils/                     vendored, verbatim (see LICENSES.md)
│       ├── fsm_core.h             the FSM scan matcher (+1 documented include)
│       ├── map/map.h
│       ├── pf/*.h
│       ├── range_libc/**          fast ray casting
│       └── occupancy_grid_utils/** vendored but NOT built (see PORT-NOTES §V3)
├── src/
│   ├── cbgl_ros2/cbgl_core.cpp    the algorithm, ROS-free, cbgl.cpp line by line
│   ├── cbgl_ros2/cbgl_node.cpp    the rclcpp node
│   ├── cbgl_ros2/offline_check.cpp the offline harness
│   └── utils/                     vendored C sources (map, pf, lodepng)
└── tools/
    ├── build_offline.sh           build + run the harness; installs nothing
    ├── check_vendored_hashes.sh   prove the vendored files are what we say
    └── README-port.md             this file
```

Two entry points, one algorithm:

* `cbgl_ros2::global_localize(grid, scan, params, plans)` — ROS-free. Takes a
  plain grid (width, height, resolution, origin, `std::vector<int8_t>` cells) and
  a plain scan (`std::vector<double>` ranges, `angle_min`, `angle_increment`) and
  returns the best pose, the ranked candidate list with CAER scores before and
  after refinement, the cluster count, and the elapsed time.
* `cbgl_node` — subscribes to a scan topic and a map topic, exposes
  `std_srvs/Trigger` `global_localization`, publishes
  `PoseWithCovarianceStamped` on a configurable topic, and — after every
  successful search — a JSON report of the candidates and clusters behind the
  answer on `candidates_topic` (§4.1).

---

## 2. The port map, in one page

CBGL's algorithm is four steps: **disperse** hypotheses over free space,
**sift** them by CAER against one panoramic cast each, **refine** the survivors
by scan matching, **select** the corrected pose with the lowest CAER. All four
are in `src/cbgl_ros2/cbgl_core.cpp`, each function naming the `cbgl.cpp` line
range it came from.

What was ROS-coupled, and what replaced it:

| ROS 1 | ROS 2 / ROS-free |
| --- | --- |
| `ros::NodeHandle`, `getParam` for ~40 parameters | `rclcpp::Node::declare_parameter`, same names |
| `ros::Subscriber` on scan and map topics | `create_subscription`; the map is subscribed transient-local because map_server latches it |
| `ros::ServiceServer`, `std_srvs::Empty` | `create_service<std_srvs::srv::Trigger>` (Trigger so a refusal carries a reason) |
| `ros::Publisher` for the pose, execution time, best particle, pose sets | `create_publisher` on the same topics; the debug-only publishers are dropped |
| `tf::TransformListener` for base←laser, `tf::TransformBroadcaster` for fixed←odom | `tf2_ros::Buffer`/`TransformListener`/`TransformBroadcaster`, same composition |
| `nav_msgs::OccupancyGrid`, `sensor_msgs::LaserScan`, `geometry_msgs::Pose` | `cbgl_ros2::Grid`, `cbgl_ros2::Scan`, `cbgl_ros2::Pose2` |
| `ros::Time`, `ros::Duration` | `std::chrono::steady_clock` |
| `sm_params`/`sm_result` from **csm** | a local `SmResult`; csm is dropped |
| `ROS_INFO/WARN/ERROR` | `RCLCPP_*` |

Five things are worth knowing without reading the ledger:

1. **The map origin is normalised.** `cbgl.cpp:1879-1881` converts a world
   position to a raster cell as `x/resolution`, and `cbgl.cpp:2265-2268` derives
   the sampling window from `±origin`, neither of which subtracts the map's own
   origin — so CBGL master is only correct for maps whose origin is (0, 0). The
   map here has origin `(-3.127, -1.755)`, i.e. 62.5 cells. The port works in an
   origin-relative frame throughout and translates the reported pose back, which
   leaves CBGL's expressions verbatim *and* correct. (`PORT-NOTES.md` §D1.)
2. **The range_libc occupancy map is built through a defined constructor.**
   `ranges::OMap(unsigned char*, float)` (`RangeLib.h:168-208`), which
   `cbgl.cpp:1388` uses, never assigns its own `width`/`height` and tests an
   uninitialised `error`; the port builds `ranges::OMap(w, h)` and fills the grid
   with the identical predicate. (§D2.)
3. **The sift's window start comes from the scan's angle** rather than being
   centred in the panorama. Identical to CBGL for a full, centred turn (both give
   0 for the recorded data); required for sub-ranges. (§D3.)
4. **csm is gone**, so `do_icp` must stay false and the FSM path is the one that
   runs — which is what CBGL's own YAML selects for a panoramic sensor anyway.
   (§V5.)
5. **A scan whose declared coverage is not centred on the sensor heading is
   refused**, by the node and by the core, instead of being answered wrongly.
   (§C1.)

---

## 3. Parameter defaults, and where they came from

Names are CBGL's own. "params_cbgl.yaml" and "params_fsm.yaml" mean
`third_party/cbgl/cbgl/configuration_files/`.

| Parameter | Default here | Source of the default |
| --- | --- | --- |
| `dl` | **30** | **CHANGED** from params_cbgl.yaml:23 (CBGL's code fallback is 40, cbgl.cpp:735). Measured on this robot's real map and a real scan: `dl 15 / da 32` gave 0.71 m position error but a **39° spread in yaw across three repeat calls on the same node**, while `dl 30 / da 64` gave **0.059 m**, at ~3.2 s instead of ~1.1 s. Global relocalisation is a rare, deliberate operation where accuracy matters more than two seconds |
| `da` | **64** | **CHANGED** from params_cbgl.yaml:26 (code fallback 32, cbgl.cpp:740); same measurement as `dl` above |
| `top_k_caers` | 10 | params_cbgl.yaml:30 (code fallback 10, cbgl.cpp:745) |
| `map_scan_method` | `ray_marching` | params_cbgl.yaml:36 (code fallback `vanilla`, cbgl.cpp:750 — not offered here) |
| `laser_z_orientation` | `upwards` | params_cbgl.yaml:39; **validated against the recorded data**, see §5 |
| `do_undersample_scan` | true | params_cbgl.yaml:43 (code fallback false, cbgl.cpp:771) |
| `undersample_rate` | 1 | params_cbgl.yaml:46 — a no-op, 1 ray in 1 is kept |
| `do_icp` | false | forced: csm is dropped. params_cbgl.yaml:53 sets it true |
| `do_fsm` | **false** | **CHANGED** from params_cbgl.yaml:54 (which sets true). Measured on the target robot 2026-10-15: sift alone gives 0.059 m position error in 3.20 s, while sift + FSM gives 1.3-7.2 m with yaw off by ~150 deg — every refined candidate 3-4x worse in CAER than before refinement. The FSM ray model is hard-coded to a full turn (`fsm_core.h:138,297`) and this lidar leaves ~131 deg of its declared 360 deg without returns. See `log_entry_2026-10-15_backend_evaluation.md` |
| `publish_pose_sets` | true | params_cbgl.yaml:33 |
| `fixed_frame_id` / `base_frame_id` / `odom_frame_id` | `map` / `base_footprint` / `odom` | params_cbgl.yaml:2-4 |
| `tf_broadcast` | **false** | **CHANGED** from params_cbgl.yaml:6 (which sets true). AMCL owns map -> odom on this robot; two publishers of one transform fight. CBGL's result is handed to AMCL through `output_pose_topic` instead |
| `map_topic` / `scan_topic` | `/map` / `/scan` | params_cbgl.yaml:9-10 (the code fallback for the scan is `/front_laser/scan`, cbgl.cpp:720) |
| `output_pose_topic` | `/initialpose` | params_cbgl.yaml:13 |
| `candidates_topic` | `~/candidates` | new (§4.1). A private name, so it follows the node. **In ROS 2 `~` expands to the node's fully qualified name**, so with this node in no namespace the default resolves to `/cbgl_node/candidates`, not `/candidates` — the same expansion `~/execution_time` and `~/best_particle` already get. Set an absolute name to publish it somewhere fixed |
| `global_localisation_service_name` | `global_localization` (relative) | params_cbgl.yaml:16. CBGL's was `<node>/global_localization`; a relative name resolves inside the node's namespace |
| `initial_cov_xx` / `yy` / `aa` | 0.05 / 0.05 / 0.06854 | cbgl.cpp:1020-1025 (not in any YAML) |
| `num_iterations` | 3 | params_fsm.yaml:5 (code fallback 2, cbgl.cpp:1044) |
| `xy_bound` | 1.2 | params_fsm.yaml:6 (code fallback 0.2, cbgl.cpp:1053) |
| `t_bound` | 0.786 | params_fsm.yaml:7 (code fallback π/4, cbgl.cpp:1060) |
| `max_counter` | 200 | params_fsm.yaml:8 |
| `min_magnification_size` / `max_magnification_size` | 0 / 3 | params_fsm.yaml:3-4 |
| `max_recoveries` | 10 | params_fsm.yaml:9 |
| `size_scan` | **not carried over** | params_fsm.yaml:2 — `cbgl.cpp` never reads it; the seven FSM parameters it does read are cbgl.cpp:1038-1099 |
| `rng_seed` | 0 | new. 0 = CBGL's behaviour (`drand48` as seeded by the C library); anything else calls `srand48` first |
| `require_centred_coverage` | true | new (§C1) |
| `fov_centre_tolerance_rad` | 0.01 | new |
| `panoramic_tolerance_rad` | 0.01 | new |
| `cluster_radius_m` / `cluster_yaw_rad` | 0.5 / 30° | new; reporting only |
| `scan_qos_reliability` / `scan_qos_depth` | `best_effort` / 1 | new. A best-effort subscriber also matches a reliable publisher, which a reliable subscriber does not |
| FFTW plan flag | `FFTW_MEASURE` | cbgl.cpp:226, 235. `-DCBGL_ROS2_FFTW_ESTIMATE=ON` switches to `FFTW_ESTIMATE`, which is deterministic run to run |
| `-Ofast` | `-Ofast -fno-finite-math-only` | cbgl/CMakeLists.txt:7 sets plain `-Ofast`, which implies `-ffinite-math-only` and would make every `std::isfinite()` test in this algorithm constant-true (§D8) |

---

## 4. How to build and run

### The offline harness (the thing to run first)

On the Pi, with CGAL and FFTW3 installed and ROS 2 Jazzy present or not:

```sh
cd <workspace>
bash src/cbgl_ros2/tools/build_offline.sh
```

That script installs nothing. It checks for Eigen3, CGAL and FFTW3 headers,
configures with `-DBUILD_ROS_NODE=OFF -DCMAKE_DISABLE_FIND_PACKAGE_ament_cmake=ON`
so that nothing ROS is pulled in, builds only `offline_check`, and runs it
against `real_data/`. Extra arguments go to `offline_check`:

```sh
bash src/cbgl_ros2/tools/build_offline.sh --help
bash src/cbgl_ros2/tools/build_offline.sh --all-frames
bash src/cbgl_ros2/tools/build_offline.sh --free-thresh 0.196
```

By hand, if you prefer:

```sh
cd <workspace>/src/cbgl_ros2
cmake -S . -B build_offline -DCMAKE_BUILD_TYPE=Release \
      -DBUILD_ROS_NODE=OFF -DCMAKE_DISABLE_FIND_PACKAGE_ament_cmake=ON
cmake --build build_offline --target offline_check --parallel "$(nproc)"
./build_offline/offline_check --help
./build_offline/offline_check \
  --map ../../real_data/my_map_20260922.pgm \
  --yaml ../../real_data/my_map_20260922.yaml \
  --scan ../../real_data/realscan.json \
  --frame 0 --truth 11.574 7.048 -29.0
```

What it prints, per frame: the map's class histogram and free area, the scan's
declared coverage and whether it is centred and panoramic, the number of
positions × orientations = hypotheses, the sift/refine/select/total times, the
best pose with its CAER and whether it was refined, the error against
`--truth` when given, the number of clusters, and a table of the ranked
candidates with `caer_sift`, `caer_final`, the FSM correction `(dx, dy, dt)` and
the cluster each belongs to.

### The ROS 2 node

```sh
cd <workspace>
colcon build --packages-select cbgl_ros2
source install/setup.bash
ros2 launch cbgl_ros2 cbgl.launch.xml            # namespace "robot" by default
ros2 service call /robot/global_localization std_srvs/srv/Trigger
```

It sits in stand-by until the service is called, then runs the search on the
latest scan and map and publishes the result on `output_pose_topic`
(`/initialpose` by default), plus `~/execution_time`, `~/best_particle`,
`~/particlecloud_top_k_caers`, and `candidates_topic` (§4.1). It refuses a scan
whose declared coverage is not centred on the sensor heading, and says so.

### 4.1 The candidates topic (new in this port)

After **every successful search, and only then**, the node publishes exactly one
`std_msgs/msg/String` on `candidates_topic` (`~/candidates` by default; see the
defaults table in §3 for how that name resolves). Its `data` is a JSON object:

```json
{
  "ok": true,
  "x": 11.5463, "y": 6.9955, "yaw": -17.687,
  "caer": 269.342,
  "refined": false,
  "elapsed_ms": 3200,
  "hypotheses": 776704,
  "candidates": [
    {"rank": 0, "cluster": 0, "x": 11.5463, "y": 6.9955, "yaw": -17.687, "caer": 269.342}
  ],
  "clusters": [
    {"id": 0, "size": 4, "x": 11.5463, "y": 6.9955, "yaw": -17.687, "best_caer": 269.342}
  ]
}
```

| Key | Type | Meaning |
| --- | --- | --- |
| `ok` | bool | always `true`: the message is only published on success. It is there so a consumer can tell a real report from a hand-made one |
| `x`, `y` | number, metres | the winning pose, in `fixed_frame_id` |
| `yaw` | number, **degrees** | the winning orientation — the unit the node's log line and its Trigger response already use |
| `caer` | number | the winner's final CAER |
| `refined` | bool | whether the scan matcher corrected the winner, or it was left where the sift found it |
| `elapsed_ms` | integer | whole milliseconds for the search |
| `hypotheses` | integer | `dl x free area x da`: how many poses were considered |
| `candidates` | array | every candidate the core returns, in the core's final ranking order, `rank` being the 0-based index in that order, so `rank 0` is the winner. `cluster` is the cluster it belongs to; `caer` is its final CAER |
| `clusters` | array | one entry per cluster the core reports: `id`, `size`, and the pose and `best_caer` of its **best member** |

Measured on the target robot on 2026-10-15 (`my_map_20260922` + `realscan.json`
frame 0, the shipped `dl 30 / da 64`), the payload had exactly this shape:
`x 11.5463, y 6.99555, yaw -17.6871, caer 269.342, refined false,
elapsed_ms 3048, hypotheses 776704`, 10 candidates in 4 clusters, with the
winner's cluster holding 6 of them and `best_caer` 269.342 against **1345.98**
for the next cluster — a 5.0× margin, which is exactly the separation this topic
exists to expose.

Two things about the payload are deliberate and worth knowing:

* **`clusters[].best_caer` is the real per-cluster minimum**, not a copy of the
  winner: it is taken as the minimum `caer_final` among that cluster's members,
  and the pose next to it is that member's. Comparing the best cluster's
  `best_caer` against the next cluster's is the whole point of the topic, so a
  payload in which every cluster repeated the winner would be worse than
  useless. The cluster radius and yaw are `cluster_radius_m` /
  `cluster_yaw_rad` (§3).
* **A candidate's pose is its final (refined) pose** — the pose its `caer` was
  measured at, and the same pose `~/particlecloud_top_k_caers` publishes. With
  `do_fsm false`, which is what this port ships, refinement is the identity, so
  those poses are the sift's and `rank 0` is exactly the published pose.

Numbers are finite and unquoted, and there are no trailing commas. There is no
JSON writer anywhere in this tree (`offline_check.cpp` carries a parser only), so
the payload is written by hand in `cbgl_node.cpp` — a few `snprintf("%.6g")`
calls — rather than by adding a dependency for it. A non-finite double, which the
core does not produce (its worst case is `DBL_MAX`, which is finite), is written
as `null` rather than as `nan`/`inf`, so that the payload always parses.

Reading it on the robot, with the node already up:

```sh
ros2 topic list | grep candidates                    # the resolved name
ros2 topic echo --once /cbgl_node/candidates         # or wherever it resolved to
ros2 service call /global_localization std_srvs/srv/Trigger
```

Subscribe **before** calling the service: the message is published once, during
the call, and a subscriber that appears afterwards has missed it.

---

## 5. What was checked offline, before any compilation

These are checks that need no compiler, run against the real data. They are
evidence about the *data and the conventions*, not about the C++.

`tools/verify_data_conventions.py` (plain Python, no dependencies beyond the
standard library):

* **The map.** `my_map_20260922.pgm` is 484×343, P5, three distinct pixel values:
  205 (115560 cells), 254 (46258), 0 (4194).
* **The classification trap.** map_server's trinary rule is
  `occ = (255 - pixel)/255`, then `occ > occupied_thresh → 100`,
  `occ < free_thresh → 0`, else `-1`. With the map's own `free_thresh: 0.25`,
  `(255-205)/255 = 0.196` is *less* than 0.25, so **all 115560 "unknown" pixels
  classify as FREE**: 404.55 m² of free space, and `dl * area = 6068` drawn
  positions, i.e. 194176 hypotheses at `da = 32`. With `free_thresh: 0.196` —
  the value gmapping writes for exactly this reason — they classify as unknown,
  leaving 46258 free cells = 115.65 m² and 1734 positions, **3.5× fewer
  hypotheses and 3.5× less time**. Both are available: `--free-thresh 0.196`.
  The node gets whatever map_server publishes, so if the robot's map yaml keeps
  `free_thresh: 0.25`, the node will spend that 3.5×.
* **The ground truth.** Patrol point 3, `(11.574, 7.048, -29.0°)`, falls in a
  free cell at image column/row (294.0, 165.9), inside the map bounds.
* **The beam-angle sign.** A ray cast from the ground-truth pose against the map
  was compared with the recorded scan under both sign conventions. Reading the
  scan's beam `i` as `angle_min + i * angle_increment`, counter-clockwise —
  which is `laser_z_orientation: "upwards"`, `sgn = -1` — gives a mean absolute
  range error of **0.688 m** at the ground-truth pose; the mirrored reading gives
  **2.725 m**. So "upwards" is right for this robot, and the map origin, the
  y-flip between image rows and occupancy-grid rows, and the counter-clockwise
  beam order are all confirmed at once. A local search around the ground truth
  finds its best pose at `(11.37, 7.05, -19°)` with 0.554 m, i.e. the recording
  and the map agree to within a few tens of centimetres and about ten degrees —
  which is the accuracy the harness's output should be judged against, not
  centimetres.
* **The usable arc.** In this recording's beam indexing, 0° is beam 500
  (0.36°/beam, `angle_min = -180°`). The dense returns are beams 194–830
  (−110.16° to +118.80°), 637 beams = 228.96°; the remaining ~131° is blind. The
  scans nevertheless *declare* `angle_min = -180°`, `angle_max = +180°`, so they
  pass the centred and panoramic checks — and that is correct, because `caer()`
  (`cbgl.cpp:199-211`) only accumulates over rays where both scans carry a
  positive range, and the port has already replaced every non-finite range with
  0 (`cbgl.cpp:1794-1798`).
* **The ray-count arithmetic.** `numRaysFromAngleRange` with the declared
  `[-π, +π]`, 1000 beams and a 2π target returns 1000, so the panoramic map scan
  has exactly as many rays as the measurement and the sift's window starts at 0 —
  CBGL's own centring expression and this port's angle-derived one agree here.
  For the 229° sub-range above, the same function returns 1002 and CBGL's
  centring would start the window at map ray 182 — 12 rays, 4.3°, from where the
  measurement actually begins. The port's expression gives 194, which is the map
  ray whose angle (−110.16°) is the measurement's first beam's angle exactly.
  That is the whole of deviation D3, and it is why a sub-range needs it.

---

## 6. What is NOT verified

Read this before trusting anything above.

> **Dated note.** Items 1–3 below were written before this package had ever been
> compiled, and they are no longer true of it: it has since been built on the
> robot with `colcon build --packages-select cbgl_ros2` (ROS 2 Jazzy, aarch64)
> and run there. They are left in place because they are what the port's author
> knew at the time. The rest of this section is kept up to date.

1. **Nothing here has been compiled or run.** No C++ compiler was available on
   the machine this port was written on (no `g++`, no `cmake`; only Python,
   Node and Git). No target binary has ever been produced from this source. The
   only compiled-and-verified fact carried into this port is the parent
   session's probe on the Pi: `fsm_core.h` compiles with GCC 13.3 once
   `<random>` is included, and `pf.c`, `pf_kdtree.c`, `pf_pdf.c`, `pf_vector.c`,
   `eig3.c`, `map.c` and `RangeLib.h` compile clean there with plain gcc/g++,
   linking `-lfftw3 -lgmp -lmpfr`.
2. **The C++ has not been reviewed by a compiler**, so expect the ordinary
   first-build failures: a missing include, a sign-compare warning treated as an
   error by your own flags (this package does not use `-Werror`), an
   `rclcpp`/`tf2` API detail that has moved. Nothing in the port is known to be
   wrong, but nothing is known to be right either.
3. **The algorithm has never been executed.** Every claim about CBGL's
   behaviour here is a claim about what the source *says*, read line by line,
   not about what it *does*. In particular the four steps have never produced a
   pose on this machine.
4. **The map-origin normalisation (§D1) is a fix, and a fix changes results.**
   The reasoning is set out in `PORT-NOTES.md` §D1 and the convention chain was
   confirmed independently by the Python ray-cast check (§5), but the port's
   output has not been compared against CBGL master's output on a map with a
   zero origin, which is the case where the two must agree exactly. That
   comparison is the first thing to do once it builds.
5. **The sift's window arithmetic for sub-ranges (§D3) is untested.** It is
   arithmetic, not measurement: for the full-turn case it reduces to CBGL's own
   value, and for a sub-range there is no CBGL behaviour to compare against.
6. **The FSM refinement is unverified and unverifiable from this data as
   measured.** FSM's ray model is hard-coded to a full turn (`fsm_core.h:138`,
   `297`), so a 229° sub-range cannot be refined at all; the harness refuses it
   unless you pass `--no-fsm`. The recorded scans declare a full turn, so they do
   go through FSM — but roughly 130° of each scan is zero, and what FSM does with
   those zeros is a real question. CBGL's own mechanism for it is
   `interpolateRanges` (`cbgl.cpp:1149-1252`), which only triggers when the
   minimum range is at or below `range_min`; in this recording the minimum is
   0.151 m against `range_min` 0.15 m, so it does **not** trigger and the zeros
   are passed to the matcher as they are. That may be fine, or it may be why the
   sift's survivors refine poorly. Look at the `caer_sift` → `caer_final` columns
   in the harness output: if they do not improve, this is where to look.
7. **The default `dl = 30`, `da = 64` on this map is 12136 positions × 64
   orientations = 776704 hypotheses, each with one panoramic ray cast of 1000
   rays.** (With CBGL's own 15/32 it was 6068 × 32 = 194176.) CBGL's README
   estimates `10 · area · Ns` microseconds; a Raspberry Pi is not that machine.
   Measured on this robot with the defaults: **~3.2 s** for the full search at
   30/64, against ~1.1 s at 15/32 — the accuracy measurement that chose those
   defaults is in §3. Use `--dl`/`--da`/`--free-thresh` to bring it down. The
   harness prints the sift/refine/select split so you can see where the time
   goes.
8. **`--fill-360` and `--merge-frames` produce synthetic input.** There is no
   360° recording in `real_data/`; all 30 frames are the same parked pose. The
   harness labels both modes as synthetic in its own output. A pose produced
   under `--fill-360` means the pipeline ran end to end, nothing more.
9. **The node's behaviour on a live robot is partly observed, and the rest is
   still reasoned.** Observed on 2026-10-15 on the target robot (map_server with
   `my_map_20260922.yaml`, one frame of `realscan.json` replayed on `/scan`, a
   static `base_footprint -> laser` transform): the node came up, received the
   map, ran two searches from two service calls **on the same node** (~3.0 s
   each, `dl 30 / da 64`, 776704 hypotheses, 404.5 m² of free space), published
   the pose, and published one candidates message per call. **Still not
   observed:** TF handling (with `tf_broadcast false` the node never looks up a
   transform, so the static publisher above was not exercised by it), the
   `tf_broadcast true` path, the QoS choice against a real lidar driver, and
   behaviour under concurrent calls. The single-threaded executor blocking scan
   callbacks during a search is a consequence of `rclcpp::spin` and was not
   measured.
10. **`std_srvs/Trigger` rather than CBGL's `Empty`**, and a service name that is
    relative by default, are interface changes: a client written against CBGL's
    ROS 1 node will need adjusting.
11. **The `best_particle` topic changed meaning** (see `PORT-NOTES.md` §C): it
    publishes 0 or `UINT64_MAX`, not CBGL's index-or-minus-one.
12. **`map_scan_method: "vanilla"` is not available**, and
    `occupancy_grid_utils` is vendored but not built, so `vanilla` cannot be
    restored without porting tf1 → tf2 and the message types in that directory.
13. **`verify_data_conventions.py`'s ray cast is a 0.01 m march against the
    occupancy grid**, not CBGL's ray caster. It is good to a cell or so and is
    meant to identify conventions, not to score accuracy.
14. **The candidates topic was verified at `/cbgl_node/candidates` — its
    *resolved* name — not at `/candidates`.** ROS 2 expands `~` to the node's
    fully qualified name, not to the namespace root (§3, §4.1); pass an absolute
    name in `candidates_topic` to publish it somewhere fixed. The verification
    ran with `do_fsm false`, the shipped default, where the reported candidate
    poses are the sift's; the payload with `do_fsm true` (refined poses, and the
    `refined: true` flag) has never been produced on this robot.
15. **Licensing.** `fsm_core.h` pulls in FFTW3 (GPL) and CGAL's default kernel
    (GPL/LGPL) — see `LICENSES.md`. The ROS 1 original had the same property, but
    it is worth knowing before this goes into a product.

---

## 7. If the first build fails, in the order worth checking

1. `include/utils/fsm_core.h` and `<random>` — already patched here; if you
   re-vendor, it will bite again.
2. `#include <eigen3/Eigen/Geometry>` (`fsm_core.h:43`) needs the *parent* of
   `eigen3/` on the include path; on Ubuntu that is `/usr/include`, which is
   there by default. Linking `Eigen3::Eigen` alone is not enough.
3. CGAL needs GMP and MPFR at link time: `-lgmp -lmpfr`.
4. `pkg-config --exists fftw3` must succeed for `PkgConfig::FFTW3`; if the
   headers are present but the `.pc` file is not, install `libfftw3-dev` (or
   hand-write the target).
5. The `-Ofast -fno-finite-math-only` pair is deliberate: plain `-Ofast` breaks
   every `std::isfinite()` test in this algorithm.
