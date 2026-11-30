# PORT-NOTES — every deviation from cbgl@master, with file:line

This file is the ledger. `tools/README-port.md` is the narrative: what the port
map is, what the defaults are, and what is unverified.

Line numbers of the form `cbgl.cpp:NNN` refer to
`third_party/cbgl/cbgl/src/cbgl_node/cbgl.cpp` at branch `master` as cloned in
this workspace (2319 lines). `fsm_core.h:NNN` and `RangeLib.h:NNN` likewise refer
to the **original** files; the vendored copies under `include/utils/` are
byte-identical except where noted below, and `include/utils/fsm_core.h` is
shifted by +12 lines after its line 29 (deviation V1).

---

## A. Vendored sources: what was copied, what was patched, what was left out

### V1. `include/utils/fsm_core.h` — twelve lines added

* Source: `cbgl/include/utils/fsm_core.h` (114875 bytes), copied verbatim, then a
  twelve-line block inserted after `#include <assert.h>` (original line 29):
  a comment naming this deviation, and `#include <random>`.
* Verified: the vendored copy differs from the original by that insertion and
  nothing else — 29 identical lines, the 12 inserted lines, then 3753 identical
  lines (`tools/check_vendored_hashes.sh`, and the same check was run against the
  workspace's `third_party/cbgl` when this file was written).
* Note on line endings: the clone in `third_party/cbgl` was checked out with
  `core.autocrlf=true`, so it and the vendored copies here are CRLF; the inserted
  lines are CRLF as well. See `LICENSES.md`.
* Why: the header uses `std::random_device`, `std::mt19937` and
  `std::uniform_real_distribution` at lines 586–590, 592–594, 618–627, 693–696
  and 722–728 but never includes `<random>`. The author's toolchain pulled it in
  transitively; GCC 13.3 on Ubuntu 24.04 does not, and the header fails to
  compile. Verified on the target machine: with `<random>` present it compiles
  clean and links against `-lfftw3 -lgmp -lmpfr`.
* Nothing else in that file was touched.

### V2. `include/utils/range_libc/**` — copied verbatim, never patched

Copied: `includes/*` (RangeLib.h, RangeUtils.h, lru_cache.h, CudaRangeLib.h,
kernels.cu), `vendor/distance_transform.h`, `vendor/lodepng/*`, `license.txt`,
`README.md`.

Not copied, and why:

| Left out | Why |
| --- | --- |
| `vendor/gflags/**` (~40 files) | Vendored by range_libc for its own standalone build; CBGL never compiles it (`cbgl/src/cbgl_node/CMakeLists.txt:4-7` compiles `lodepng.cpp` only), and nothing in the ray casters includes it. |
| `docs/RangeLibcUsageandInformation.pdf` | Documentation, not source. |
| `main.cpp`, `make_plots.py`, `visualize.py`, `generate_serialized.sh`, `CMakeLists.txt` | range_libc's own demo/benchmark/serialisation scaffolding. |

`includes/kernels.cu` and `includes/CudaRangeLib.h` are copied for completeness
but never compiled: `USE_CUDA` is 0 (RangeLib.h:110-118).

### V3. `include/utils/occupancy_grid_utils/**`, `src/utils/occupancy_grid_utils/*.cpp` — copied verbatim, NOT built

Both files are vendored exactly as CBGL has them, licence headers intact
(BSD, Willow Garage, 2008). They are **not** in any target.

Why not built: this directory is ROS-coupled in its *public API*, not only in
its asserts — `nav_msgs::MapMetaData`, `geometry_msgs::Point/Polygon/Pose` and
`tf::Transform` appear in the declarations and in inline function bodies
(`coordinate_conversions.h:46-49, 83-121, 144-197`, `ray_tracer.h:7-9, 50-71`,
`ray_tracer.cpp:6-7`). Making it ROS-free therefore needs more than
`<ros/assert.h>` → `<cassert>`, `ROS_ASSERT_MSG` → `assert` and the debug macros
dropped: it needs tf1 replaced by tf2 and the message types replaced or
re-supplied. It exists in CBGL for one thing only, the `vanilla`
`map_scan_method` (`cbgl.cpp:1869-1873, 1941-1945, 1983-1987, 2056-2060`), and
this port uses `ray_marching`, so porting it would be work with no caller.

`global_localize()` therefore refuses `map_scan_method: "vanilla"` with an
explicit message (`cbgl_core.cpp`, `global_localize`) instead of falling back to
something else.

### V4. `include/cbgl_node/egsl.h`, `egsl_macros.h` — not vendored

They exist to bridge csm's `egsl` types (`cbgl.h:49`, `cbgl/CMakeLists.txt:19`).
csm is dropped (V5), so they have no user.

### V5. csm is dropped

`cbgl/CMakeLists.txt:17-19` requires `csm` through pkg-config. CBGL uses it for
`sm_icp` when the sensor's field of view is less than a full turn
(`CBGL::doICP`, `cbgl.cpp:504-542`), and for the `sm_params`/`sm_result` types
(`cbgl.h:176-177`). This port always feeds a full turn and runs the FSM path, so
the dependency is gone from `CMakeLists.txt` and `package.xml`, and
`do_icp: true` is refused rather than ignored.

### V6. `cbgl.cpp` and `cbgl.h` are not vendored

They are the *source* of the port: `src/cbgl_ros2/cbgl_core.cpp` is the port.
Every function there names the `cbgl.cpp` line range it came from. The ROS 1
node plumbing is gone (see section C).

---

## B. The algorithm: what changed, and why

Everything in this section is a change to code that `cbgl.cpp` executes, as
opposed to plumbing around it.

### D1. The map origin is normalised to (0, 0) — this is a real bug fix

* CBGL: `cbgl.cpp:259-260` sets `map->origin_x = origin.position.x + size_x/2*scale`.
* Port: `convert_map()` sets the same expression with the map's origin taken to
  be (0, 0); the pipeline works in that frame for its whole life, and `run()`
  translates only what it returns (`result.x += grid_.origin_x`, and the same for
  every reported candidate).
* Why: two places in `cbgl.cpp` convert a world position into a raster cell
  without subtracting the map origin:
  * `cbgl.cpp:1879-1881` and `:1993-1995`: `x = pose.x / resolution`,
    `y = height - 1 - pose.y / resolution`;
  * `cbgl.cpp:2265-2268`: the sampling window is
    `(size*scale)/2 ± origin`.

  Both are only consistent with `MAP_GXWX`/`MAP_GYWY` (`map.h:157-158`, which do
  subtract it) when the origin is (0, 0). For
  `real_data/my_map_20260922.yaml` the origin is `(-3.127, -1.755)`, i.e. 62.5
  cells: CBGL master as written would ray-cast from a raster position 62.5 cells
  (3.1 m) away from where the hypothesis actually is, and would never draw a
  hypothesis from the 6.25 m-wide strip at the map's low-x end.
* Effect on the result: none. A pose is reported in the map's own frame either
  way. Effect on behaviour: the ray casting becomes correct.
* Verified offline: with the origin subtracted, a ray cast from the recorded
  ground-truth pose reproduces the recorded scan (see `tools/README-port.md`).

### D2. The range_libc occupancy map is built through a defined constructor

* CBGL: `cbgl.cpp:1388` `omap_ = ranges::OMap(converted);`
* Port: `build_omap()` constructs `ranges::OMap(width, height)`
  (`RangeLib.h:143-156`) and fills `grid[x][y]` itself.
* Why: `ranges::OMap(unsigned char*, float)` (`RangeLib.h:168-208`) never assigns
  its own `width` and `height` members — it loops over them, uninitialised — and
  tests an uninitialised `error`. The extent it ends up with is the extent every
  ray cast is clamped to (`RayLib.h:976`), so this is not cosmetic.
* Fidelity: the replacement uses the identical predicate (`gray < threshold`,
  threshold 128), the identical `utils::rgb2gray(r,g,b)` (`RangeUtils.h:30-32`,
  `0.229r + 0.587g + 0.114b`), and the identical channel mapping
  (`r = image[idx+2]`, `g = image[idx+1]`, `b = image[idx+0]`, `RangeLib.h:200-204`).
  The RGBA array and its y flip are `cbgl.cpp:286-336` verbatim.
* `raw_grid` is not filled: it is written by RangeLib (`RangeLib.h:127, 186, 205`)
  and read by nothing.

### D3. The sift's window start is derived from the scan's angle, not centred

* CBGL: `cbgl.cpp:2097`
  `const unsigned int prefix = round((static_cast<double>(num_rays-nrays_))/2);`
* Port: `prefix = round((angle_min + pi) / angle_increment)`, reduced modulo
  `num_rays`, with CBGL's centring as a fallback if the window does not fit.
* Why: the panoramic map scan's ray `i` points at `heading + pi + i*inc`
  (`cbgl.cpp:2005` `min_a = M_PI`, `:2040`, with `sgn = -1` for
  `laser_z_orientation: "upwards"`), and the measurement's ray 0 points at
  `angle_min`. The measurement's window therefore starts `(angle_min + pi)/inc`
  rays into the panorama.
* Fidelity: for a measurement whose declared coverage is a full turn centred on
  the sensor heading — CBGL's own case — the two expressions agree. For the
  recorded data: `angle_min = -pi`, declared `angle_max = +pi`, 1000 beams, so
  `numRaysFromAngleRange` (`cbgl.cpp:1444-1459`) returns 1000, `num_rays == nrays_`,
  and both expressions give 0.
* Needed for: sub-range scans. CBGL's expression centres the window, which for a
  229°-wide measurement puts it 65° away from where it belongs, so a sub-range
  would be matched against the wrong part of the panorama.

### D4. `nth_element` is only called when it has a valid nth

* CBGL: `cbgl.cpp:2172-2176` passes `idx.begin() + top_k_caers_`.
* Port: the call is skipped when `top_k_caers >= caers.size()` (then the whole
  set is kept).
* Why: with `nth == end()` the call is undefined behaviour. It is reachable:
  `top_k_caers` is a parameter and the number of candidates is `dl * area * da`,
  which a small map or a small `dl` can put below it.

### D5. `interpolate_ranges` guards the empty case

* CBGL: `cbgl.cpp:1206` reads `regions[0][0]` and `regions[num_regions-1]`
  unconditionally.
* Port: `if (regions.empty()) return ranges;` first.
* Why: unreachable from the port's own call site, which checks the minimum range
  against `range_min` before calling (`cbgl.cpp:1803-1806`), but the expression
  would dereference an empty vector if it were ever reached another way.

### D6. `sm_result`/`sm_params` become a local POD

* CBGL: `cbgl.h:176-177` holds csm's `sm_params`/`sm_result`; `cbgl.cpp:480-483`
  fills `x[0..2]`, `valid`; `:1607` and `:1643` read `valid`.
* Port: `SmResult` in `cbgl_core.cpp`, zero-initialised, holding `x[3]`,
  `valid`, `nvalid`, `error`.
* Why: csm is dropped (V5). This also closes a latent uninitialised read: with
  `do_icp` and `do_fsm` both false, `handleInputPose()` (`cbgl.cpp:656-689`)
  returns without touching `output`, and `cbgl.cpp:1607` then reads
  `outputs[score_idx].valid`.

### D7. The FFTW plans are cached across calls

* CBGL: `cbgl.cpp:217-244` creates the two plans once, when the first scan
  arrives (`cbgl.cpp:1822-1823`), and the node keeps them.
* Port: `FftwPlans`, passed into `global_localize()`. `nullptr` (the default)
  means the call plans and tears down its own.
* Why: a node that is called repeatedly, and a harness that runs 30 frames,
  would otherwise pay FFTW's planning cost per call. With `FFTW_MEASURE` (CBGL's
  choice, `cbgl.cpp:226, 235`) that cost is a timing search.
* `CBGL_ROS2_FFTW_ESTIMATE` selects `FFTW_ESTIMATE` instead, mirroring
  `FSM_LIDAR_ODOMETRY_FFTW_ESTIMATE` in the author's ROS 2 package.
* Not a deviation in behaviour: the plans are the same shape, and `fsm_core.h`
  executes them through `fftw_execute_r2r`/`fftw_execute_dft_c2r`
  (`fsm_core.h:2114, 2423`) on arrays it allocates itself, so creating them on
  temporary buffers and freeing those buffers — which is what `cbgl.cpp:237-241`
  does — is sound.

### D8. `-Ofast` is `-Ofast -fno-finite-math-only`

* CBGL: `cbgl/CMakeLists.txt:7` `add_compile_options(-Ofast)`.
* Port: `-Ofast -fno-finite-math-only`.
* Why: `-Ofast` implies `-ffast-math`, which implies `-ffinite-math-only`,
  under which `std::isfinite()` is assumed to be true. This algorithm tests
  exactly that on every range it receives (`cbgl.cpp:1277`, `:1762`, `:1796`).
  The author's own ROS 2 package disables that part of `-Ofast`
  (`fsm_lidar_odometry/CMakeLists.txt:18`).

### D9. `numRaysFromAngleRange`'s quirk is kept

`cbgl.cpp:1455-1458` returns `v` (a `double`) where the function returns `int`,
for an even `v`, which truncates rather than rounding; `v_int` is computed and
then unused in that branch. Kept verbatim, because the ray count it returns
feeds the window arithmetic and changing it would change results.

### D10. Smaller things, all deliberate

| Where | CBGL | Port |
| --- | --- | --- |
| `cbgl.cpp:2265-2268` | sampling window from `(size*scale)/2 ± origin` | same expression, evaluated in the normalised frame (D1) |
| `cbgl.cpp:1301-1305` | `if (r == 0.0)` re-zeroes a range that the preceding block already zeroed | kept verbatim |
| `cbgl.cpp:1903-1912`, `:2017-2026` | `sgn` recomputed locally in each `scanMap*`, duplicating the `sgn_` member set at `:785-793` | kept verbatim |
| `cbgl.cpp:1364-1375` | `map_hyp_`/`pf_hyp_` allocated per map message and never freed | freed in the pipeline destructor |
| `cbgl.cpp:2216-2234` | hypotheses published as a `PoseArray` and then read back | the same poses, without the message round trip |

### D11. The premature-scan guard is widened from the first range to the whole scan

`cbgl.cpp:1762-1763` drops a scan when `!std::isfinite(scan_msg->ranges[0])`,
which assumes a **panoramic** sensor whose first beam is valid. The target
robot's lidar has a blind rear sector that begins exactly at `angle_min`, so
`ranges[0]` is `inf` on every frame it ever produces and CBGL's test discards
**every** measurement — the service then answers `success=false, "no usable scan
received yet"` forever, with no other symptom. Found on the robot on
2026-10-15, the first time this node was run against a live scan.

The port keeps the intent ("this is not a real measurement yet") but decides it
from the whole scan: a frame is premature when it carries fewer than
`kMinFiniteRanges` (16) finite returns. A real frame here carries ~483 of 1000.

`cbgl_node.cpp:scan_callback`.

---

## C. The ROS 1 plumbing, and what replaced it

`cbgl.cpp` is 2319 lines, of which 135 contain a ROS reference (5%). Every one
of them is node plumbing; none is inside the algorithm. The mapping:

| ROS 1 (`cbgl.cpp`, `cbgl.h`) | ROS 2 (`cbgl_node.cpp`, `cbgl_core.cpp`) |
| --- | --- |
| `ros::NodeHandle nh_, nh_private_` (`cbgl.h:70-71`) | `rclcpp::Node`, parameters read in `read_params()` |
| `nh_private_.param/getParam` (`cbgl.cpp:695-1120`) | `declare_parameter` with CBGL's names and YAML defaults |
| `ros::Subscriber scan_subscriber_` (`cbgl.h:80`, `cbgl.cpp:97-98`) | `create_subscription<sensor_msgs::msg::LaserScan>` |
| `ros::Subscriber map_subscriber_` (`cbgl.h:81`, `cbgl.cpp:93-94`) | `create_subscription<nav_msgs::msg::OccupancyGrid>`, transient-local (map_server latches) |
| `ros::ServiceServer global_localisation_service_`, `std_srvs::Empty` (`cbgl.h:84`, `cbgl.cpp:101-104`, `:2190-2252`) | `create_service<std_srvs::srv::Trigger>` on `global_localisation_service_name`; Trigger rather than Empty so a refusal carries a reason |
| `global_pose_publisher_` (`cbgl.h:96`, `cbgl.cpp:53-55`) | `create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(output_pose_topic_)` |
| `execution_time_publisher_`, `std_msgs::Duration` (`cbgl.h:97`, `cbgl.cpp:58-60`, `:1401-1410`) | `~/execution_time`, `std_msgs::msg::Duration` |
| `best_particle_publisher_`, `std_msgs::UInt64` (`cbgl.h:98`, `cbgl.cpp:63-65`, `:1641-1647`) | `~/best_particle`. CBGL published the winner's index in the sifted set, or −1; this port re-sorts the survivors by final CAER, so it publishes 0, or `UINT64_MAX` where CBGL published −1 |
| `top_caer_hypotheses_publisher_`, `geometry_msgs::PoseArray` (`cbgl.h:101`, `cbgl.cpp:76-78`) | `~/particlecloud_top_k_caers`, gated on `publish_pose_sets` |
| `all_hypotheses_publisher_`, `all_hypotheses_caer_publisher_` (`cbgl.h:99-100`), `world_scan_publisher_`, `map_scan_publisher_` (`cbgl.h:102-103`), `convertMapToPNG` to file (`cbgl.cpp:346-363`) | dropped: debug-only, and the PNG dump was a debugging aid |
| — (no ROS 1 counterpart) | `candidates_publisher_`, `std_msgs/String` on `candidates_topic`, after every successful search (§C3) |
| `tf::TransformListener tf_listener_`, `getBaseToLaserTf` (`cbgl.h:86`, `cbgl.cpp:594-623`) | `tf2_ros::Buffer::lookupTransform`, filling `Params::base_to_laser_*` |
| `tf::TransformBroadcaster`, `broadcast_global_pose_tf` (`cbgl.h:87`, `cbgl.cpp:143-178`) | `tf2_ros::TransformBroadcaster`, same composition `(odom→fixed) = (odom→base)·(base→fixed)` |
| `tf::Transform base_to_laser_`, `laser_to_base_` (`cbgl.h:90-93`) | `Params::base_to_laser_x/y/yaw`, composed in the core |
| `ros::Time`/`ros::Duration`, `measureExecutionTime` (`cbgl.cpp:1401-1410`) | `std::chrono::steady_clock` inside the core; `rclcpp::Clock` for message stamps |
| `ROS_INFO/WARN/ERROR` | `RCLCPP_INFO/WARN/ERROR[_THROTTLE]` |
| `nav_msgs::OccupancyGrid map_` (`cbgl.h:163`) | `cbgl_ros2::Grid` |
| `sensor_msgs::LaserScan::Ptr latest_world_scan_` (`cbgl.h:174`) | `cbgl_ros2::Scan`, plus `world_scan_` in the pipeline holding CBGL's processed form (non-finite → 0, then possibly interpolated) |
| `ROS_ASSERT` in `convertMap` (`cbgl.cpp:254, 264`) | `assert` |
| `ros::this_node::getName() + "/" + ...` for the service (`cbgl.cpp:103`) | the service name is a parameter, relative by default |
| `global_pose_wcs.header.frame_id = "/map"` (`cbgl.cpp:1634`) | `fixed_frame_id` |
| `while (received_start_signal_) ros::Duration(1).sleep();` (`cbgl.cpp:2195-2196`), `running_` (`cbgl.h:155`, `cbgl.cpp:668-688`) | a `std::mutex` and a `running_` flag; the node spins on a single-threaded executor, so a second call cannot start while the first runs |

### C1. New in the node: refusing a scan whose declared coverage is not centred

CBGL's rule is in prose, not in code: `configuration_files/params_cbgl.yaml:48-52`
says *"fsm works only with panoramic sensors"*, and the sift rotates a panoramic
map scan about the sensor heading. The port makes both checkable
(`check_scan()` in `cbgl_core.cpp`) and enforces them:

* `centred` — `|0.5 * (angle_min + declared angle_max)| <= fov_centre_tolerance_rad`.
  The node refuses a scan that fails this (`scan_callback`), and the core refuses
  it too unless `require_centred_coverage` is false.
* `panoramic` — `|coverage - 2pi| <= panoramic_tolerance_rad`. The core refuses
  `do_fsm` with a non-panoramic scan, because `FSM::Match::fmtdbh` hard-codes a
  full turn in its ray model (`fsm_core.h:138, 297`) and `FSM::Utils::scan2points`
  defaults `angle_span` to `2*pi` (`fsm_core.h:987-991`).

The recorded scans declare `angle_min = -pi` and `angle_max = +pi` over 1000
beams, so they pass both checks even though roughly 130° of the rear is blind:
`caer()` (`cbgl.cpp:199-211`) only accumulates where *both* scans carry a
positive range, and `cbgl.cpp:1794-1798` has already turned every non-finite
range into 0.

### C2. New: the cluster report

Nothing in `cbgl.cpp` clusters anything. `Result::clusters` groups the sifted
survivors by position (within `cluster_radius_m`) and orientation (within
`cluster_yaw_rad`), single linkage, and reports how many distinct places the
search ended up with. It is reporting only: no step of the algorithm reads it.

### C3. New: the candidates topic

CBGL publishes nothing that lets a caller judge *how well separated* its answer
was: `best_particle` is an index, the pose sets are a `PoseArray` with no scores
attached, and the Trigger response is one human-readable string. After every
successful search this port therefore publishes one `std_msgs/String` on
`candidates_topic` whose `data` is JSON: the winning pose and CAER, whether it
was refined, the elapsed time, the hypothesis count, every candidate the core
returns in its final ranking order, and the clusters with the pose and CAER of
their best member. The schema, key by key, is in `tools/README-port.md` §4.1.

Three notes on it:

* **It is additive.** The published pose, the `Trigger` response and every other
  topic are unchanged; this is a fourth thing to listen to, and it is published
  only on success, so a failure changes nothing about it.
* **`clusters[].best_caer` is the real per-cluster minimum**, taken as the
  minimum `caer_final` among the cluster's members, with that member's pose
  beside it — not a copy of the winner. Comparing the best cluster's score
  against the next cluster's is what the topic is for, so repeating the winner
  would defeat it. `cbgl_ros2::Cluster` already carries `best_rank`/`caer` from
  the core; the node takes the minimum explicitly rather than relying on the
  core's rank ordering.
* **`~` is the node's fully qualified name, not the namespace root.** ROS 2
  expands `~` to `<namespace>/<node name>`, so the default `~/candidates`
  resolves to `/cbgl_node/candidates` for this node, exactly as
  `~/execution_time` and `~/best_particle` already do. An absolute value in
  `candidates_topic` publishes it somewhere fixed.

There is no JSON writer in this tree (`offline_check.cpp` carries a parser
only), so the payload is hand-written in `cbgl_node.cpp` — a few
`snprintf("%.6g")` calls — rather than taking on a dependency for it.

---

## D. New API, not present in CBGL in any form

| Name | What it is |
| --- | --- |
| `cbgl_ros2::Grid`, `cbgl_ros2::Scan` | plain-data stand-ins for `nav_msgs::OccupancyGrid` and `sensor_msgs::LaserScan` |
| `cbgl_ros2::Params` | every tunable, CBGL's YAML names kept |
| `cbgl_ros2::Result`, `Candidate`, `Cluster` | the best pose, the ranked survivors with their CAER before and after refinement, the clusters, and per-stage timings |
| `cbgl_ros2::FftwPlans` | the plan cache (D7) |
| `cbgl_ros2::check_scan()` | the verdict of C1 |
| `cbgl_ros2::disperse_hypotheses()` | the dispersal alone, for the harness's `--dry-run` |
| `offline_check` | the harness: PGM+YAML map, JSON scan, no ROS |

The harness also has two modes that produce data that was never measured, and
says so in its own output: `--merge-frames` (element-wise mean over several
recorded frames; they are all from one parked pose, so this reduces noise and
does not widen the field of view) and `--fill-360` (mirrors the measured arc into
the blind sector so that the FSM path can be exercised from a recording that
only saw 230°).

---

## E. What was read but is not used

* `configuration_files/params_csm.yaml` — csm parameters. Dropped with csm.
* `configuration_files/params_fsm.yaml`'s `size_scan: 360` — **never read by
  `cbgl.cpp`**. `CBGL::initParams` reads `num_iterations`, `xy_bound`,
  `t_bound`, `max_counter`, `min_magnification_size`, `max_magnification_size`
  and `max_recoveries` (`cbgl.cpp:1038-1099`) and nothing else. Not carried over.
* `configuration_files/params_cbgl.yaml`'s `publish_pose_sets` — accepted, and
  gates `~/particlecloud_top_k_caers`.
* `do_undersample_scan: true` with `undersample_rate: 1` — a no-op, as in CBGL.
* `cbgl/docker/**`, `INSTALLATION_DEPRECATED.md`, `cbgl/package.xml` (catkin
  format 1) — build plumbing for a different ROS.
