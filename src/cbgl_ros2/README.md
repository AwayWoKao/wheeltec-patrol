# cbgl_ros2

[CBGL](https://github.com/li9i/cbgl) — *Fast Monte Carlo Passive Global
Localisation of 2D LIDAR Sensor*, IROS 2024 — ported to ROS 2 Jazzy, with a
ROS-free core and an offline harness for recorded data.

CBGL answers one question: given a 2D occupancy grid and a single 2D range scan,
where is the sensor? It needs no motion and no initial guess. It does it in four
steps:

1. **disperse** — draw hypothesis poses over the map's free space, `dl` positions
   per square metre, each with a uniformly drawn orientation;
2. **sift** — for each position cast one panoramic scan from the map, rotate that
   single range vector to `da` orientations, score every candidate by the
   cumulative absolute error per ray (CAER), keep the `top_k_caers` cheapest;
3. **refine** — scan-match each survivor against the map (FSM, Fourier-domain
   scan matching);
4. **select** — score each corrected pose by CAER again and take the best.

## What this package adds to CBGL

CBGL is a ROS 1 (catkin) package. This is the same algorithm with the ROS 1
plumbing replaced, plus two things CBGL does not have: a ROS-free core and an
offline harness that runs against a PGM+YAML map and a JSON scan with no ROS at
all.

* `cbgl_ros2::global_localize()` — the whole search behind one call, taking a
  plain grid and a plain scan and returning the best pose, the ranked candidates
  with their CAER scores, the cluster count and the timings.
* `cbgl_node` — scan and map subscriptions, a `std_srvs/Trigger`
  `global_localization` service, and a `PoseWithCovarianceStamped` result on a
  configurable topic. It refuses a scan whose declared coverage is not centred on
  the sensor heading rather than answering wrongly.
* `offline_check` — the harness. Run this first.

## Read these before using it

| File | What |
| --- | --- |
| `tools/README-port.md` | the port map, every parameter default and where it came from, how to build and run, what was checked offline, and **what is unverified** |
| `PORT-NOTES.md` | every deviation from `cbgl@master`, with `file:line` |
| `LICENSES.md` | provenance and licence of every vendored file |

## Quick start

```sh
# offline, no ROS needed: builds and runs against real_data/
bash src/cbgl_ros2/tools/build_offline.sh

# the node
colcon build --packages-select cbgl_ros2 && source install/setup.bash
ros2 launch cbgl_ros2 cbgl.launch.xml
ros2 service call /robot/global_localization std_srvs/srv/Trigger
```

## Status

The port is written and statically reviewed; **it has not been compiled or run**.
CGAL, FFTW3 and a C++ compiler were not available where it was written. See
section 6 of `tools/README-port.md` for the explicit list of what is unverified,
and section 7 for what to check when the first build fails.

## Upstream

```bibtex
@INPROCEEDINGS{10802235,
  author={Filotheou, Alexandros},
  booktitle={2024 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)},
  title={CBGL: Fast Monte Carlo Passive Global Localisation of 2D LIDAR Sensor},
  year={2024},
  pages={3268-3275},
  doi={10.1109/IROS58592.2024.10802235}}
```

CBGL is MIT, Copyright (c) 2024 Alexandros PHILOTHEOU. The scan matcher it uses
is the same author's FSM, and the ray casting is Corey H. Walsh's `range_libc`;
both are vendored here with their licences. See `LICENSES.md`.
