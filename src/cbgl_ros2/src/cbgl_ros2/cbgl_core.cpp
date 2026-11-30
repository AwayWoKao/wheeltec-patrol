/*
 * cbgl_ros2 - CBGL (IROS'24) global localisation for ROS 2 / Jazzy
 *
 * Copyright (c) 2026 <the port's authors>
 *
 * The algorithm implemented here is Alexandros Philotheou's CBGL, MIT licensed
 * (see LICENSES.md). It was taken from cbgl@master, cbgl/src/cbgl_node/cbgl.cpp
 * and cbgl/include/cbgl_node/cbgl.h, with the ROS 1 plumbing replaced by plain
 * C++ types. Every function below names the cbgl.cpp line range it came from;
 * PORT-NOTES.md lists every deviation from that source.
 *
 * The four steps, per CBGL's README:
 *   1. disperse  dl positions per square metre of free space, each with a
 *                uniformly drawn orientation;
 *   2. sift      one panoramic cast per position, rotated to da orientations,
 *                scored by CAER, top_k_caers kept;
 *   3. refine    each survivor scan-matched against the map by FSM;
 *   4. select    the corrected pose with the lowest CAER.
 */

#include "cbgl_ros2/cbgl_core.hpp"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#include <utils/fsm_core.h>
#include "utils/map/map.h"
#include "utils/pf/pf.h"
#include "utils/range_libc/includes/RangeLib.h"

#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <limits>
#include <numeric>
#include <tuple>
#include <vector>

namespace cbgl_ros2
{
namespace
{

/*******************************************************************************
 * FFTW plan selection.
 *
 * cbgl.cpp:226 and :235 ask for FFTW_MEASURE. Measuring is a one-off cost per
 * plan, but it runs a timing search and it is not reproducible run to run. With
 * CBGL_ROS2_FFTW_ESTIMATE defined, FFTW_ESTIMATE is used instead; this mirrors
 * FSM_LIDAR_ODOMETRY_FFTW_ESTIMATE in the author's ROS 2 package.
 */
#ifdef CBGL_ROS2_FFTW_ESTIMATE
  #define CBGL_ROS2_FFTW_PLAN_FLAG FFTW_ESTIMATE
#else
  #define CBGL_ROS2_FFTW_PLAN_FLAG FFTW_MEASURE
#endif

using Clock = std::chrono::steady_clock;

double elapsed_ms(const Clock::time_point & a, const Clock::time_point & b)
{
  return std::chrono::duration<double, std::milli>(b - a).count();
}

/*******************************************************************************
 * A planar pose, standing in for tf::Transform and geometry_msgs::Pose.
 */
struct Pose2
{
  double x = 0.0;
  double y = 0.0;
  double t = 0.0;
};

/*******************************************************************************
 * @brief Wraps an angle in the [-pi, pi] interval.
 * cbgl.cpp:2294-2297 (CBGL::wrapAngle)
 */
double wrap_angle(double angle)
{
  return std::fmod(angle + 5 * M_PI, 2 * M_PI) - M_PI;
}

/*******************************************************************************
 * @brief Composition of two planar transforms.
 *
 * Equivalent to tf::Transform::operator* as used at cbgl.cpp:174, :384 and
 * :1722: origin = o1 + R1 * o2, yaw = yaw1 + yaw2.
 */
Pose2 compose(const Pose2 & a, const Pose2 & b)
{
  const double c = std::cos(a.t);
  const double s = std::sin(a.t);
  Pose2 r;
  r.x = a.x + c * b.x - s * b.y;
  r.y = a.y + s * b.x + c * b.y;
  r.t = wrap_angle(a.t + b.t);
  return r;
}

Pose2 inverse(const Pose2 & a)
{
  const double c = std::cos(a.t);
  const double s = std::sin(a.t);
  Pose2 r;
  r.x = -(c * a.x + s * a.y);
  r.y = -(-s * a.x + c * a.y);
  r.t = wrap_angle(-a.t);
  return r;
}

/*******************************************************************************
 * The part of csm's sm_result that CBGL reads (cbgl.cpp:480-483, :1607, :1643).
 * csm is not part of this port, so the fields it would have filled are kept
 * here, zero-initialised, and only `valid`, `x` and `nvalid` are ever set.
 */
struct SmResult
{
  double x[3] = {0.0, 0.0, 0.0};
  int valid = 0;
  int nvalid = 0;
  double error = 0.0;
};

/*******************************************************************************
 * @brief The number of rays that correspond to an angle range.
 * cbgl.cpp:1444-1459 (CBGL::numRaysFromAngleRange)
 *
 * Copied verbatim, including its `return v;` for an even v (an implicit
 * double-to-int conversion, i.e. truncation, rather than v_int).
 */
int num_rays_from_angle_range(
  const double & angle_min, const double & angle_max,
  const int & num_rays, const double & new_range)
{
  double v = num_rays * new_range / (angle_max - angle_min);
  int v_int = static_cast<int>(v);

  /* We shall return an even number of rays either way */
  if (v_int % 2 == 0)
    return v;
  else
    return ceil(v);
}

/*******************************************************************************
 * @brief The area of the free space of a map.
 * cbgl.cpp:572-587 (CBGL::freeArea)
 */
double free_area(map_t * map)
{
  double area = 0.0;
  for (unsigned int c = 0; c < static_cast<unsigned int>(map->size_x * map->size_y); c++)
  {
    map_cell_t * cell = map->cells + c;

    if (cell->occ_state == -1)
      area -= cell->occ_state;
  }

  area *= map->scale * map->scale;

  return area;
}

/*******************************************************************************
 * @brief Builds CBGL's internal map_t from a plain grid.
 * cbgl.cpp:250-276 (CBGL::convertMap), with two changes:
 *
 *  - the occupancy conversion is verbatim (0 -> free, 100 -> occupied,
 *    anything else -> unknown);
 *  - `origin_x`/`origin_y` are computed from a *normalised* frame, i.e. as if
 *    the map's own origin were (0, 0), because CBGL assumes exactly that
 *    everywhere else: scanMap() converts a world position to a raster cell with
 *    `x / resolution` and `height - 1 - y / resolution` (cbgl.cpp:1879-1881),
 *    and uniformPoseGenerator() derives its sampling window from
 *    `(size * scale) / 2 +/- origin` (cbgl.cpp:2265-2268). Both are only
 *    consistent with MAP_GXWX/MAP_GYWY when the map origin is (0, 0). The
 *    caller therefore works in map-origin-relative coordinates throughout and
 *    translates the result back. See PORT-NOTES.md, deviation 2.
 */
map_t * convert_map(const Grid & grid)
{
  map_t * map = map_alloc();
  assert(map);

  map->size_x = static_cast<int>(grid.width);
  map->size_y = static_cast<int>(grid.height);
  map->scale = grid.resolution;
  map->origin_x = (map->size_x / 2) * map->scale;
  map->origin_y = (map->size_y / 2) * map->scale;

  /* Convert to player format */
  map->cells = static_cast<map_cell_t *>(
    malloc(sizeof(map_cell_t) * map->size_x * map->size_y));
  assert(map->cells);
  for (int i = 0; i < map->size_x * map->size_y; i++)
  {
    if (grid.cells[i] == 0)
      map->cells[i].occ_state = -1;
    else if (grid.cells[i] == 100)
      map->cells[i].occ_state = +1;
    else
      map->cells[i].occ_state = 0;
  }

  return map;
}

/*******************************************************************************
 * @brief Builds the range_libc occupancy map the ray casters read.
 *
 * This is cbgl.cpp:286-336 (CBGL::convertMapToPNG) followed by cbgl.cpp:1388
 * (`omap_ = ranges::OMap(converted)`), with one change.
 *
 * The change: ranges::OMap(unsigned char*, float) (RangeLib.h:168-208) never
 * assigns its own `width` and `height` members, and tests an uninitialised
 * `error`, so constructing an OMap that way reads indeterminate memory for the
 * extent of its grid -- and therefore for the extent of the map every ray cast
 * is clamped to. The port builds the OMap with RangeLib's defined (width,
 * height) constructor (RangeLib.h:143-156) and fills `grid` with the identical
 * predicate and the identical rgb2gray() call, so the result is what the
 * uninitialised constructor was evidently meant to produce. See PORT-NOTES.md,
 * deviation 3.
 *
 * The RGBA array and its y flip are verbatim: occupied is black, free is
 * 254/254/254, unknown is 205/205/205, and the rows are flipped so that image
 * row 0 is the map's topmost row. `raw_grid` is not filled: it is written by
 * RangeLib and never read (RangeLib.h:127, :186, :205).
 */
ranges::OMap build_omap(const Grid & grid)
{
  const unsigned int width = grid.width;
  const unsigned int height = grid.height;

  std::vector<unsigned char> converted(4 * grid.cells.size(), 0);

  unsigned int ic = 0;
  for (std::size_t i = 0; i < grid.cells.size(); i++)
  {
    /* black */
    if (grid.cells[i] == 100)
    {
      converted[ic + 0] = 0;
      converted[ic + 1] = 0;
      converted[ic + 2] = 0;
      converted[ic + 3] = 255;
    }

    /* white */
    if (grid.cells[i] == 0)
    {
      converted[ic + 0] = 254;
      converted[ic + 1] = 254;
      converted[ic + 2] = 254;
      converted[ic + 3] = 255;
    }

    /* gray */
    if (grid.cells[i] == -1)
    {
      converted[ic + 0] = 205;
      converted[ic + 1] = 205;
      converted[ic + 2] = 205;
      converted[ic + 3] = 255;
    }
    ic += 4;
  }

  /* Flip y axis */
  unsigned row_size = width * 4;  /* 4 bytes per pixel (RGBA) */
  std::vector<uint8_t> temp_row(row_size);
  for (unsigned y = 0; y < height / 2; ++y)
  {
    uint8_t * top_row = &converted[y * row_size];
    uint8_t * bottom_row = &converted[(height - 1 - y) * row_size];
    std::copy(bottom_row, bottom_row + row_size, temp_row.begin());
    std::copy(top_row, top_row + row_size, bottom_row);
    std::copy(temp_row.begin(), temp_row.end(), top_row);
  }

  ranges::OMap omap(static_cast<int>(width), static_cast<int>(height));
  const float threshold = 128;
  for (unsigned int y = 0; y < height; ++y)
  {
    for (unsigned int x = 0; x < width; ++x)
    {
      unsigned idx = 4 * y * width + 4 * x;
      int r = converted[idx + 2];
      int g = converted[idx + 1];
      int b = converted[idx + 0];
      int gray = static_cast<int>(utils::rgb2gray(r, g, b));
      if (gray < threshold)
        omap.grid[x][y] = true;
    }
  }

  return omap;
}

/*******************************************************************************
 * @brief Pose disperser: uniformly random poses over the map's free space.
 * cbgl.cpp:2258-2286 (CBGL::uniformPoseGenerator)
 *
 * The map's origin is normalised to (0, 0), so min_x is 0 and max_x is the
 * map's width in metres, exactly as CBGL's expression evaluates to when its
 * map origin is (0, 0).
 */
pf_vector_t uniform_pose_generator(void * arg)
{
  map_t * map = static_cast<map_t *>(arg);

  double min_x, max_x, min_y, max_y;

  min_x = (map->size_x * map->scale) / 2.0 - map->origin_x;
  max_x = (map->size_x * map->scale) / 2.0 + map->origin_x;
  min_y = (map->size_y * map->scale) / 2.0 - map->origin_y;
  max_y = (map->size_y * map->scale) / 2.0 + map->origin_y;

  pf_vector_t p;

  for (;;)
  {
    p.v[0] = min_x + drand48() * (max_x - min_x);
    p.v[1] = min_y + drand48() * (max_y - min_y);
    p.v[2] = drand48() * 2 * M_PI - M_PI;

    /* Check that it's a free cell */
    int i, j;
    i = MAP_GXWX(map, p.v[0]);
    j = MAP_GYWY(map, p.v[1]);
    if (MAP_VALID(map, i, j) && (map->cells[MAP_INDEX(map, i, j)].occ_state == -1))
      break;
  }
  return p;
}

/*******************************************************************************
 * @brief Cumulative absolute error per ray.
 * cbgl.cpp:199-211 (CBGL::caer, the std::vector<float> overload)
 *
 * Only rays where both scans carry a positive range contribute, which is what
 * lets a scan whose rear half is not measured take part: cbgl.cpp:1794-1798
 * has already replaced every non-finite range with 0.
 */
double caer(const std::vector<float> & sr, const std::vector<float> & sv, unsigned int nrays)
{
  double c = 0;
  for (unsigned int i = 0; i < nrays; i++)
  {
    if (sr[i] > 0.0 && sv[i] > 0.0)
      c += fabs(sr[i] - sv[i]);
  }

  return c;
}

}  // namespace

/*******************************************************************************
 * The pipeline. Members mirror CBGL's own; the names are kept where CBGL has
 * them so that the two can be read side by side.
 */
class CbglPipeline
{
public:
  CbglPipeline(const Grid & grid, const Scan & scan, const Params & params,
    FftwPlans * plans);
  ~CbglPipeline();

  Result run();

private:
  /* cbgl.cpp:1130-1144 (CBGL::initRangeLibRayCasters) */
  void init_range_lib_ray_casters();

  /* cbgl.cpp:1149-1252 (CBGL::interpolateRanges) */
  std::vector<float> interpolate_ranges(const std::vector<float> & ranges, const float & idd);

  /* cbgl.cpp:1846-1954 (CBGL::scanMap) */
  std::vector<float> scan_map(const Pose2 & robot_pose, const std::string & scan_method);

  /* cbgl.cpp:1970-2065 (CBGL::scanMapPanoramic) */
  std::vector<float> scan_map_panoramic(const Pose2 & robot_pose, const std::string & scan_method);

  /* cbgl.cpp:217-244 (CBGL::cacheFFTW3Plans) */
  void cache_fftw3_plans(const unsigned int & sz);
  /* cbgl.cpp:431-492 (CBGL::doFSM) */
  void do_fsm(const Pose2 & amcl_pose, SmResult * output, Pose2 * f2b);

  /* cbgl.cpp:2072-2185 (CBGL::siftThroughCAERPanoramic) */
  std::vector<Candidate> sift_through_caer_panoramic(const std::vector<Pose2> & init_hypotheses);

  /* cbgl.cpp:2191-2252 (CBGL::startSignalService) */
  bool disperse(std::vector<Pose2> * hypotheses);

  /* Report only; not part of CBGL. */
  void cluster(std::vector<Candidate> * candidates) const;

  const Grid grid_;
  const Scan scan_;
  const Params params_;

  ScanCheck scan_check_;

  /* cache a scan's number of rays (cbgl.cpp:122-128) */
  unsigned int nrays_ = 0;
  int sgn_ = 0;
  double angle_min_ = 0.0;
  double angle_max_ = 0.0;
  double angle_inc_ = 0.0;
  double map_res_ = 0.0;
  unsigned int map_hgt_ = 0;

  /* For generating the hypothesis set H (cbgl.cpp:130-131) */
  pf_t * pf_hyp_ = nullptr;
  map_t * map_hyp_ = nullptr;

  /* The map converted to a suitable structure for 3rd-party ray casting */
  ranges::OMap omap_;

  /* 3rd-party ray-casters (range_libc) (cbgl.cpp:168-171) */
  ranges::RayMarching rm_;
  ranges::CDDTCast cddt_;
  ranges::BresenhamsLine br_;

  /* The world scan received latest, as CBGL stores it: non-finite ranges
   * replaced by 0 (cbgl.cpp:1794-1798), possibly interpolated over
   * (cbgl.cpp:1803-1806). */
  std::vector<float> world_scan_;

  /* FSM params (cbgl.cpp:140) */
  FSM::input_params ip_;

  /* Forward plan (DFT) and backward plan (IDFT) (cbgl.cpp:142-146).
   *
   * When the caller supplies an FftwPlans, that object owns them and outlives
   * this pipeline; otherwise owned_plans_ does. */
  FftwPlans owned_plans_;
  FftwPlans * plans_ = nullptr;

  fftw_plan r2rp() const { return static_cast<fftw_plan>(plans_->r2r_plan()); }
  fftw_plan c2rp() const { return static_cast<fftw_plan>(plans_->c2r_plan()); }

  /* The static base <-- laser transform, as tf used to give it */
  Pose2 base_to_laser_;
  Pose2 laser_to_base_;

  double free_area_m2_ = 0.0;
};

/*******************************************************************************
 * @brief Constructor: everything cbgl.cpp did in mapCallback() and
 * scanCallback() that does not need ROS, in the same order.
 */
CbglPipeline::CbglPipeline(const Grid & grid, const Scan & scan, const Params & params,
  FftwPlans * plans)
: grid_(grid),
  scan_(scan),
  params_(params),
  omap_(ranges::OMap(1, 1)),
  rm_(ranges::RayMarching(omap_, 1)),
  cddt_(ranges::CDDTCast(omap_, 1, 1)),
  br_(ranges::BresenhamsLine(omap_, 1)),
  plans_(plans != nullptr ? plans : &owned_plans_)
{
  scan_check_ = check_scan(scan_, params_);

  /* ---- what mapCallback() did (cbgl.cpp:1361-1393) --------------------- */

  /* Map used in dispersal of hypotheses */
  map_hyp_ = convert_map(grid_);

  /* Find area */
  free_area_m2_ = free_area(map_hyp_);

  /* The set of hypotheses */
  const unsigned int min_particles_ =
    static_cast<unsigned int>(params_.dl * free_area_m2_);
  const unsigned int max_particles_ = min_particles_;

  if (min_particles_ == 0)
    return;  /* run() reports this; the constructor stays total */

  pf_hyp_ = pf_alloc(min_particles_, max_particles_, 0.001, 0.1,
    reinterpret_cast<pf_init_model_fn_t>(uniform_pose_generator),
    static_cast<void *>(map_hyp_));
  pf_hyp_->pop_err = 0.01;
  pf_hyp_->pop_z = 0.99;

  pf_init(pf_hyp_, pf_vector_zero(), pf_matrix_zero());

  map_res_ = grid_.resolution;
  map_hgt_ = grid_.height;

  /* Re-set the map png file (cbgl.cpp:1386-1388) */
  omap_ = build_omap(grid_);

  /* ---- what scanCallback() did (cbgl.cpp:1759-1830) -------------------- */

  /* Undersample range scan if desirable. cbgl.cpp:1765-1780 keeps only every
   * undersample_rate-th ray and multiplies the increment accordingly. */
  std::vector<float> s_ranges;
  double s_angle_min = scan_.angle_min;
  double s_angle_inc = scan_.angle_increment;
  double s_angle_max = scan_.declared_angle_max();
  if (params_.do_undersample_scan)
  {
    for (std::size_t i = 0; i < scan_.ranges.size(); i++)
    {
      if (fmod(i, params_.undersample_rate) == 0)
        s_ranges.push_back(static_cast<float>(scan_.ranges[i]));
    }
    s_angle_inc = params_.undersample_rate * scan_.angle_increment;
  }
  else
  {
    s_ranges.reserve(scan_.ranges.size());
    for (std::size_t i = 0; i < scan_.ranges.size(); i++)
      s_ranges.push_back(static_cast<float>(scan_.ranges[i]));
  }

  /* Store scan properties (cbgl.cpp:1782-1787) */
  nrays_ = static_cast<unsigned int>(s_ranges.size());
  angle_inc_ = s_angle_inc;
  angle_min_ = s_angle_min;
  angle_max_ = s_angle_max;

  /* Store the latest scan, with non-finite ranges replaced by 0
   * (cbgl.cpp:1790-1798) */
  world_scan_ = s_ranges;
  for (unsigned int i = 0; i < nrays_; i++)
  {
    if (!std::isfinite(world_scan_[i]))
      world_scan_[i] = 0;
  }

  /* What's the lowest range? (cbgl.cpp:1799-1806) */
  double latest_world_scan_min_range_now = std::numeric_limits<double>::infinity();
  if (!s_ranges.empty())
    latest_world_scan_min_range_now = *min_element(s_ranges.begin(), s_ranges.end());

  if (latest_world_scan_min_range_now <= scan_.range_min)
    world_scan_ = interpolate_ranges(world_scan_, static_cast<float>(scan_.range_min));

  /* The angular progression of scanning depends on how the laser is mounted
   * (cbgl.cpp:779-793 and :1903-1912). */
  if (params_.laser_z_orientation.compare("upwards") == 0)
    sgn_ = -1;
  else if (params_.laser_z_orientation.compare("downwards") == 0)
    sgn_ = 1;
  else
    sgn_ = 0;

  /* The static base <-- laser transform, which tf used to supply
   * (cbgl.cpp:594-623). */
  base_to_laser_.x = params_.base_to_laser_x;
  base_to_laser_.y = params_.base_to_laser_y;
  base_to_laser_.t = wrap_angle(params_.base_to_laser_yaw);
  laser_to_base_ = inverse(base_to_laser_);

  /* FSM parameters (cbgl.cpp:1038-1099) */
  ip_.num_iterations = params_.num_iterations;
  ip_.xy_bound = params_.xy_bound;
  ip_.t_bound = params_.t_bound;
  ip_.max_counter = params_.max_counter;
  ip_.min_magnification_size = params_.min_magnification_size;
  ip_.max_magnification_size = params_.max_magnification_size;
  ip_.max_recoveries = params_.max_recoveries;

  /* cbgl.cpp:1112-1119 */
  assert(ip_.num_iterations > 0);
  assert(ip_.xy_bound >= 0.0);
  assert(ip_.t_bound >= 0.0);
  assert(ip_.max_counter > 0);
  assert(ip_.max_magnification_size >= ip_.min_magnification_size);

  /* if first scan cache needed stuff (cbgl.cpp:1809-1824) */
  if (params_.do_fsm && nrays_ > 0)
    cache_fftw3_plans(nrays_);
}

CbglPipeline::~CbglPipeline()
{
  if (pf_hyp_)
    pf_free(pf_hyp_);

  if (map_hyp_)
    map_free(map_hyp_);
}

/*******************************************************************************
 * @brief The cached FFTW plans.
 * cbgl.cpp:217-244 (CBGL::cacheFFTW3Plans), with the plans held across calls
 * rather than for the lifetime of one node.
 */
FftwPlans::~FftwPlans()
{
  destroy();
}

void FftwPlans::destroy()
{
  if (r2rp_)
  {
    fftw_destroy_plan(static_cast<fftw_plan>(r2rp_));
    r2rp_ = nullptr;
  }

  if (c2rp_)
  {
    fftw_destroy_plan(static_cast<fftw_plan>(c2rp_));
    c2rp_ = nullptr;
  }

  size_ = 0;
}

bool FftwPlans::ensure(unsigned int size)
{
  if (size == 0)
    return false;

  if (size_ == size && r2rp_ != nullptr && c2rp_ != nullptr)
    return true;

  destroy();

  /* Create forward plan */
  double * r2r_in;
  double * r2r_out;

  r2r_in = (double *) fftw_malloc(size * sizeof(double));
  r2r_out = (double *) fftw_malloc(size * sizeof(double));

  r2rp_ = fftw_plan_r2r_1d(size, r2r_in, r2r_out, FFTW_R2HC, CBGL_ROS2_FFTW_PLAN_FLAG);

  /* Create backward plan */
  fftw_complex * c2r_in;
  double * c2r_out;

  c2r_in = (fftw_complex *) fftw_malloc(size * sizeof(fftw_complex));
  c2r_out = (double *) fftw_malloc(size * sizeof(double));

  c2rp_ = fftw_plan_dft_c2r_1d(size, c2r_in, c2r_out, CBGL_ROS2_FFTW_PLAN_FLAG);

  /* Free the temporary arrays. This is sound because fsm_core.h executes the
   * plans through the new-array execute functions, fftw_execute_r2r() and
   * fftw_execute_dft_c2r() (fsm_core.h:2114, :2423), on arrays it allocates
   * with fftw_malloc() itself, so the alignment matches. */
  fftw_free(r2r_in);
  fftw_free(r2r_out);
  fftw_free(c2r_in);
  fftw_free(c2r_out);

  if (r2rp_ == nullptr || c2rp_ == nullptr)
  {
    destroy();
    return false;
  }

  size_ = size;
  return true;
}

/*******************************************************************************
 * @brief Initialises the ray-casters from the RangeLib library.
 * cbgl.cpp:1130-1144 (CBGL::initRangeLibRayCasters)
 */
void CbglPipeline::init_range_lib_ray_casters()
{
  /* Max laser range in pixels */
  float max_range_rc = scan_.range_max / map_res_;

  /* Init ray-casters */
  if (params_.map_scan_method.compare("bresenham") == 0)
    br_ = ranges::BresenhamsLine(omap_, max_range_rc);

  if (params_.map_scan_method.compare("ray_marching") == 0)
    rm_ = ranges::RayMarching(omap_, max_range_rc);

  if (params_.map_scan_method.compare("cddt") == 0)
    cddt_ = ranges::CDDTCast(omap_, max_range_rc, 720);
}

/*******************************************************************************
 * @brief Identify contiguous regions of false measurements.
 * cbgl.cpp:1149-1252 (CBGL::interpolateRanges)
 *
 * Verbatim, with nrays_ passed in place of the member.
 */
std::vector<float> CbglPipeline::interpolate_ranges(
  const std::vector<float> & ranges, const float & idd)
{
  std::vector<std::vector<int>> regions;
  int i = 0;
  int j;
  while (i < static_cast<int>(nrays_))
  {
    if (ranges[i] <= idd)
    {
      int region_begin = i;
      int region_end = 0;
      bool broke = false;
      for (j = region_begin + 1; j < static_cast<int>(nrays_); j++)
      {
        if (ranges[j] <= idd)
          continue;
        if (ranges[j] > idd)
        {
          region_end = j - 1;
          {
            broke = true;
            break;
          }
        }
      }

      if (j == static_cast<int>(nrays_) && !broke)
        region_end = j - 1;

      std::vector<int> region;
      region.push_back(region_begin);
      region.push_back(region_end);
      regions.push_back(region);

      i = j + 1;
    }
    else
      i++;
  }

  if (regions.empty())
    return ranges;

  /* Inflate to consecutive indices */
  for (unsigned int k = 0; k < regions.size(); k++)
  {
    int begin = regions[k][0];
    int end = regions[k][regions[k].size() - 1];

    regions[k].clear();

    for (int m = begin; m <= end; m++)
      regions[k].push_back(m);
  }

  /* Is the first index 0 and the last equal to the size-1? */
  int num_regions = static_cast<int>(regions.size());
  int numel_last_region = static_cast<int>(regions[num_regions - 1].size());

  if (regions[0][0] == 0 &&
    regions[num_regions - 1][numel_last_region - 1] == static_cast<int>(ranges.size()) - 1)
  {
    for (unsigned int k = 0; k < regions[0].size(); k++)
      regions[num_regions - 1].push_back(regions[0][k]);

    regions.erase(regions.begin(), regions.begin() + 1);
  }

  std::vector<float> ranges_interp = ranges;

  for (unsigned int k = 0; k < regions.size(); k++)
  {
    int interp_begin = regions[k][0] - 1;
    int interp_end = regions[k][regions[k].size() - 1] + 1;

    if (interp_begin < 0)
      interp_begin = static_cast<int>(ranges.size()) - 1;

    if (interp_end >= static_cast<int>(ranges.size()))
      interp_end = 0;

    float range_a = ranges[interp_begin];
    float range_b = ranges[interp_end];
    float interp = (range_a + range_b) / 2;

    for (unsigned int m = 0; m < regions[k].size(); m++)
      ranges_interp[regions[k][m]] = interp;
  }

  return ranges_interp;
}

/*******************************************************************************
 * @brief Simulates a range scan that has the physical world substituted for the
 * map, over the scan's own angular extent.
 * cbgl.cpp:1846-1954 (CBGL::scanMap)
 *
 * The LaserScan that CBGL builds and returns is replaced by its `ranges`.
 * Everything else is as written: the laser's pose (not the robot's), the grid
 * coordinates, the angular progression and the sgn that goes with it.
 */
std::vector<float> CbglPipeline::scan_map(
  const Pose2 & robot_pose, const std::string & scan_method)
{
  /* Get the laser's pose: the map scan needs that one, not the pose of the
   * robot! (cbgl.cpp:1855-1860) */
  const Pose2 current_laser_pose = compose(robot_pose, base_to_laser_);

  std::vector<float> map_scan;

  if (scan_method.compare("ray_marching") == 0 ||
    scan_method.compare("bresenham") == 0 ||
    scan_method.compare("cddt") == 0)
  {
    /* Convert laser position to grid coordinates (cbgl.cpp:1878-1882) */
    float x = current_laser_pose.x / map_res_;
    float y = map_hgt_ - 1 - current_laser_pose.y / map_res_;
    float a = wrap_angle(current_laser_pose.t);

    double min_a = angle_min_;
    double inc_a = angle_inc_;

    map_scan.reserve(nrays_);

    int sgn = 0;
    if (params_.laser_z_orientation.compare("upwards") == 0)
      sgn = -1;
    else if (params_.laser_z_orientation.compare("downwards") == 0)
      sgn = 1;

    if (scan_method.compare("ray_marching") == 0)
    {
      for (unsigned int i = 0; i < nrays_; i++)
        map_scan.push_back(map_res_ * rm_.calc_range(x, y, -a + sgn * (min_a + i * inc_a)));
    }
    else if (scan_method.compare("cddt") == 0)
    {
      for (unsigned int i = 0; i < nrays_; i++)
        map_scan.push_back(map_res_ * cddt_.calc_range(x, y, -a + sgn * (min_a + i * inc_a)));
    }
    else if (scan_method.compare("bresenham") == 0)
    {
      for (unsigned int i = 0; i < nrays_; i++)
        map_scan.push_back(map_res_ * br_.calc_range(x, y, -a + sgn * (min_a + i * inc_a)));
    }
  }

  return map_scan;
}

/*******************************************************************************
 * @brief Simulates a range scan over a whole turn, from the given pose.
 * cbgl.cpp:1970-2065 (CBGL::scanMapPanoramic)
 *
 * Note that this one treats the pose it is given as the laser's pose already
 * (cbgl.cpp:1974), unlike scanMap().
 */
std::vector<float> CbglPipeline::scan_map_panoramic(
  const Pose2 & robot_pose, const std::string & scan_method)
{
  const Pose2 current_laser_pose = robot_pose;

  std::vector<float> map_scan;

  if (scan_method.compare("ray_marching") == 0 ||
    scan_method.compare("bresenham") == 0 ||
    scan_method.compare("cddt") == 0)
  {
    /* Convert laser position to grid coordinates */
    float x = current_laser_pose.x / map_res_;
    float y = map_hgt_ - 1 - current_laser_pose.y / map_res_;
    float a = wrap_angle(current_laser_pose.t);

    /* How many rays? (cbgl.cpp:1998-2000) */
    int num_rays = num_rays_from_angle_range(angle_min_, angle_max_,
      static_cast<int>(nrays_), 2 * M_PI);

    if (num_rays <= 0)
      return map_scan;

    /* The sift can only form a window as long as the measurement inside the
     * panorama; a panorama shorter than the measurement means the declared
     * coverage exceeds a full turn, which nothing downstream can use. */
    if (static_cast<unsigned int>(num_rays) < nrays_)
      return map_scan;

    double min_a = M_PI;
    double inc_a = angle_inc_;

    map_scan.reserve(num_rays);

    int sgn = 0;
    if (params_.laser_z_orientation.compare("upwards") == 0)
      sgn = -1;
    else if (params_.laser_z_orientation.compare("downwards") == 0)
      sgn = 1;

    if (scan_method.compare("ray_marching") == 0)
    {
      for (int i = 0; i < num_rays; i++)
        map_scan.push_back(map_res_ * rm_.calc_range(x, y, -a + sgn * (min_a + i * inc_a)));
    }
    else if (scan_method.compare("cddt") == 0)
    {
      for (int i = 0; i < num_rays; i++)
        map_scan.push_back(map_res_ * cddt_.calc_range(x, y, -a + sgn * (min_a + i * inc_a)));
    }
    else if (scan_method.compare("bresenham") == 0)
    {
      for (int i = 0; i < num_rays; i++)
        map_scan.push_back(map_res_ * br_.calc_range(x, y, -a + sgn * (min_a + i * inc_a)));
    }
  }

  return map_scan;
}

/*******************************************************************************
 * @brief Caches the FFTW plans the scan matcher runs on.
 * cbgl.cpp:217-244 (CBGL::cacheFFTW3Plans)
 *
 * The work is in FftwPlans::ensure(); this stays as the pipeline's own step so
 * that the port can be read against CBGL's constructor, which caches the plans
 * once the first scan's ray count is known (cbgl.cpp:1822-1823).
 */
void CbglPipeline::cache_fftw3_plans(const unsigned int & sz)
{
  plans_->ensure(sz);
}

/*******************************************************************************
 * @brief Scan-to-map-scan matching of one hypothesis, by FSM.
 * cbgl.cpp:431-492 (CBGL::doFSM)
 *
 * The csm-free port keeps the shape exactly: a map scan from the hypothesis,
 * the world scan, the map scan's points about a zero pose, one call to
 * FSM::Match::fmtdbh, and the correction expressed in the base frame.
 */
void CbglPipeline::do_fsm(const Pose2 & amcl_pose, SmResult * output, Pose2 * f2b)
{
  Pose2 icp_corrected_pose = amcl_pose;

  /* Obtain the map scan ... */
  std::vector<float> map_scan = scan_map(icp_corrected_pose, params_.map_scan_method);

  std::tuple<double, double, double> origin;
  std::get<0>(origin) = 0.0;
  std::get<1>(origin) = 0.0;
  std::get<2>(origin) = 0.0;

  /* cbgl.cpp:1752-1750 (CBGL::retypeScan) */
  std::vector<double> sr(world_scan_.begin(), world_scan_.end());
  std::vector<double> sv(map_scan.begin(), map_scan.end());

  if (sr.size() != sv.size() || sr.empty())
  {
    output->valid = 0;
    *f2b = Pose2();
    return;
  }

  /* The reference scan in 2d points (cbgl.cpp:457-459). FSM::Utils::scan2points
   * defaults angle_span to a full turn (fsm_core.h:987-991); the map scan
   * covers exactly the world scan's angular extent, so a full turn is right
   * only when the world scan itself is panoramic, which check_scan() enforces
   * whenever do_fsm is set. */
  std::vector<std::pair<double, double>> vp;
  FSM::Utils::scan2points(sv, origin, &vp);

  FSM::output_params op;
  std::tuple<double, double, double> diff;

  /*
   * Do your magic thing
   */
  FSM::Match::fmtdbh(sr, origin, vp, r2rp(), c2rp(), ip_, &op, &diff);

  double dx = std::get<0>(diff);
  double dy = std::get<1>(diff);
  double dt = std::get<2>(diff);

  /* the correction of the laser's position, in the laser frame
   * (cbgl.cpp:473-479) */
  Pose2 corr_ch_l;
  corr_ch_l.x = dx;
  corr_ch_l.y = dy;
  corr_ch_l.t = dt;

  /* the correction of the base's position, in the base frame */
  Pose2 f2b_local = compose(compose(base_to_laser_, corr_ch_l), laser_to_base_);
  *f2b = f2b_local;
  output->x[0] = dx;
  output->x[1] = dy;
  output->x[2] = dt;
  output->valid = 1;
}

/*******************************************************************************
 * @brief Takes all pose hypotheses, computes their caer against the real scan,
 * and ranks them.
 * cbgl.cpp:2072-2185 (CBGL::siftThroughCAERPanoramic)
 *
 * One deviation, and it is confined to how the window of the rotated panoramic
 * map scan is chosen. See PORT-NOTES.md, deviation 4, and the comment below.
 */
std::vector<Candidate> CbglPipeline::sift_through_caer_panoramic(
  const std::vector<Pose2> & init_hypotheses)
{
  std::vector<Candidate> all_hypotheses;
  std::vector<double> caers;

  all_hypotheses.reserve(init_hypotheses.size() * params_.da);
  caers.reserve(init_hypotheses.size() * params_.da);

  for (unsigned int i = 0; i < init_hypotheses.size(); i++)
  {
    /* Compute the virtual scan from pose hypothesis i */
    std::vector<float> r_i = scan_map_panoramic(init_hypotheses[i], params_.map_scan_method);

    if (r_i.empty())
      continue;

    /* This hypothesis' orientation */
    const double yaw_i = wrap_angle(init_hypotheses[i].t);
    double new_yaw_i = 0.0;

    /* Extract only ranges */
    const size_t num_rays = r_i.size();

    /* scan_map_panoramic() already refuses to build a panorama shorter than the
     * measurement; this makes the arithmetic below independent of that. */
    if (num_rays < nrays_)
      continue;

    const unsigned int shifter = round(static_cast<double>(num_rays) / params_.da);

    /*
     * Where in the panoramic map scan does the measurement begin?
     *
     * cbgl.cpp:2097 has
     *   const unsigned int prefix = round((num_rays - nrays_) / 2);
     * which centres the measurement's window in the map scan. That is right
     * only for a measurement whose declared coverage is a full turn centred on
     * the sensor heading, which is exactly the case CBGL is written for: there
     * num_rays == nrays_ and the expression is 0.
     *
     * The map scan's ray i points at the laser's heading + pi + i * inc
     * (cbgl.cpp:2005, :2040, with sgn = -1 for laser_z_orientation:
     * "upwards"), and the measurement's ray 0 points at angle_min. The window
     * therefore starts at (angle_min + pi) / inc rays into the panorama. For a
     * full, centred turn this is 0, i.e. the same as CBGL; for a sub-range it
     * is the only value that puts the measurement's rays on the map rays that
     * share their angle.
     */
    long prefix_l = std::lround((angle_min_ + M_PI) / angle_inc_);
    const long num_rays_l = static_cast<long>(num_rays);
    prefix_l = ((prefix_l % num_rays_l) + num_rays_l) % num_rays_l;
    if (prefix_l + static_cast<long>(nrays_) > num_rays_l)
    {
      /* The window does not fit; fall back to CBGL's centring. */
      prefix_l = std::lround((static_cast<double>(num_rays) -
        static_cast<double>(nrays_)) / 2.0);
      prefix_l = std::max<long>(0, std::min<long>(prefix_l, num_rays_l - static_cast<long>(nrays_)));
    }
    const unsigned int prefix = static_cast<unsigned int>(prefix_l);

    std::vector<float> r_ik;
    for (unsigned int k = 0; k < static_cast<unsigned int>(params_.da); k++)
    {
      r_ik = r_i;
      /* cbgl.cpp:2104 rotates about k * shifter. shifter rounds num_rays / da,
       * so for a da close to num_rays the product can exceed the vector; the
       * clamp keeps that from being an out-of-range iterator. It never binds
       * for the da and num_rays this port is configured with. */
      const std::size_t middle =
        std::min<std::size_t>(static_cast<std::size_t>(k) * shifter, num_rays);
      std::rotate(r_ik.begin(), r_ik.begin() + middle, r_ik.end());
      std::vector<float>::const_iterator a = r_ik.begin() + prefix;
      std::vector<float>::const_iterator b = a + nrays_;

      /* deez ranges */
      std::vector<float> r_ikf(a, b);

      /* This is the pose from which r_ikf was captured */
      Candidate cand;
      cand.x = init_hypotheses[i].x;
      cand.y = init_hypotheses[i].y;

      /* Orientation (cbgl.cpp:2116-2119) */
      new_yaw_i = yaw_i - 2 * M_PI * static_cast<double>(k) / params_.da;
      new_yaw_i = wrap_angle(new_yaw_i);
      cand.yaw = new_yaw_i;

      /* Compute CAER (cbgl.cpp:2126-2130) */
      double c = caer(world_scan_, r_ikf, nrays_);
      cand.caer_sift = (c > 0.0) ? c : std::numeric_limits<double>::max();

      all_hypotheses.push_back(cand);
      caers.push_back(cand.caer_sift);
    }
  }

  if (all_hypotheses.empty())
    return all_hypotheses;

  /* Partially sort caer indices: move the top_k_caers_ smallest to the front
   * (cbgl.cpp:2168-2176) */
  std::vector<size_t> idx(caers.size());
  std::iota(idx.begin(), idx.end(), 0);

  const size_t k = std::min<size_t>(static_cast<size_t>(params_.top_k_caers), caers.size());

  /* cbgl.cpp:2172-2176 passes idx.begin() + top_k_caers_ as the nth element; that
   * is only a valid iterator when fewer than all elements are wanted, so the
   * call is skipped when every hypothesis is to be kept. */
  if (k < caers.size())
  {
    std::nth_element(
      idx.begin(),
      idx.begin() + k,
      idx.end(),
      [&caers](size_t i1, size_t i2) {return caers[i1] < caers[i2];});
  }

  /* The top p% of lowest caers in hypotheses (cbgl.cpp:2179-2184) */
  std::vector<Candidate> caer_best_particles;
  for (size_t i = 0; i < k; i++)
    caer_best_particles.push_back(all_hypotheses[idx[i]]);

  return caer_best_particles;
}

/*******************************************************************************
 * @brief Draws the hypothesis set.
 * cbgl.cpp:2191-2252 (CBGL::startSignalService) up to and including the pose
 * cloud it hands to poseCloudCallback() (cbgl.cpp:2212-2234).
 */
bool CbglPipeline::disperse(std::vector<Pose2> * hypotheses)
{
  if (!pf_hyp_)
    return false;

  pf_init_model(pf_hyp_,
    reinterpret_cast<pf_init_model_fn_t>(uniform_pose_generator),
    static_cast<void *>(map_hyp_));

  /* The set of all newly-distributed hypotheses */
  pf_sample_set_t * set = pf_hyp_->sets + pf_hyp_->current_set;

  hypotheses->clear();
  hypotheses->reserve(set->sample_count);

  for (int i = 0; i < set->sample_count; i++)
  {
    Pose2 p;
    p.x = set->samples[i].pose.v[0];
    p.y = set->samples[i].pose.v[1];
    p.t = wrap_angle(set->samples[i].pose.v[2]);
    hypotheses->push_back(p);
  }

  return true;
}

/*******************************************************************************
 * @brief Groups candidates that landed in the same place.
 *
 * This is a report, not part of CBGL: cbgl.cpp clusters nothing. Two
 * candidates are in the same cluster when their positions are within
 * params_.cluster_radius_m and their orientations within
 * params_.cluster_yaw_rad; grouping is by single linkage.
 */
void CbglPipeline::cluster(std::vector<Candidate> * candidates) const
{
  const std::size_t n = candidates->size();
  std::vector<int> parent(n);
  for (std::size_t i = 0; i < n; i++)
    parent[i] = static_cast<int>(i);

  std::function<int(int)> uf_find = [&parent, &uf_find](int a) -> int
    {
      while (parent[a] != a)
      {
        parent[a] = parent[parent[a]];
        a = parent[a];
      }
      return a;
    };

  for (std::size_t i = 0; i < n; i++)
  {
    for (std::size_t j = i + 1; j < n; j++)
    {
      const Candidate & a = (*candidates)[i];
      const Candidate & b = (*candidates)[j];
      const double dx = a.x_refined - b.x_refined;
      const double dy = a.y_refined - b.y_refined;
      if (std::sqrt(dx * dx + dy * dy) > params_.cluster_radius_m)
        continue;
      if (std::fabs(wrap_angle(a.yaw_refined - b.yaw_refined)) > params_.cluster_yaw_rad)
        continue;
      const int ra = uf_find(static_cast<int>(i));
      const int rb = uf_find(static_cast<int>(j));
      if (ra != rb)
        parent[ra] = rb;
    }
  }

  std::vector<int> cluster_ids(n, -1);
  int next_id = 0;
  for (std::size_t i = 0; i < n; i++)
  {
    const int r = uf_find(static_cast<int>(i));
    if (cluster_ids[r] < 0)
      cluster_ids[r] = next_id++;
    (*candidates)[i].cluster = cluster_ids[r];
  }
}

/*******************************************************************************
 * @brief The four steps.
 * cbgl.cpp:1496-1651 (CBGL::processPoseCloud), which is what
 * startSignalService() ends up calling.
 */
Result CbglPipeline::run()
{
  const Clock::time_point start = Clock::now();
  Result result;
  result.scan_check = scan_check_;
  result.free_area_m2 = free_area_m2_;

  if (!grid_.valid())
  {
    result.message = "map is not a valid occupancy grid";
    result.elapsed_ms = elapsed_ms(start, Clock::now());
    return result;
  }
  if (scan_.ranges.empty() || scan_.angle_increment == 0.0)
  {
    result.message = "scan carries no rays, or no angular increment";
    result.elapsed_ms = elapsed_ms(start, Clock::now());
    return result;
  }
  if (nrays_ == 0)
  {
    result.message = "undersampling left no rays";
    result.elapsed_ms = elapsed_ms(start, Clock::now());
    return result;
  }
  if (!pf_hyp_ || map_hyp_ == nullptr)
  {
    result.message = "the map has no free space, so there is nowhere to disperse hypotheses";
    result.elapsed_ms = elapsed_ms(start, Clock::now());
    return result;
  }
  if (params_.do_icp)
  {
    result.message =
      "do_icp is set, but this port drops csm; set do_fsm instead (see PORT-NOTES.md)";
    result.elapsed_ms = elapsed_ms(start, Clock::now());
    return result;
  }
  if (params_.do_fsm && !scan_check_.panoramic)
  {
    result.message = "FSM refinement needs a panoramic scan: " + scan_check_.reason +
      " (set do_fsm false to run the sift alone)";
    result.elapsed_ms = elapsed_ms(start, Clock::now());
    return result;
  }
  if (params_.require_centred_coverage && !scan_check_.centred)
  {
    result.message = "refusing the scan: " + scan_check_.reason;
    result.elapsed_ms = elapsed_ms(start, Clock::now());
    return result;
  }
  if (params_.do_fsm && (!plans_->r2r_plan() || !plans_->c2r_plan()))
  {
    result.message = "FSM plans were not cached";
    result.elapsed_ms = elapsed_ms(start, Clock::now());
    return result;
  }

  if (params_.rng_seed != 0)
    srand48(static_cast<long>(params_.rng_seed));

  /* Init raycasters with laser details (cbgl.cpp:1513) */
  init_range_lib_ray_casters();

  /* ---- step 1: disperse ------------------------------------------------ */

  std::vector<Pose2> dispersed_particles;
  if (!disperse(&dispersed_particles))
  {
    result.message = "could not disperse hypotheses";
    result.elapsed_ms = elapsed_ms(start, Clock::now());
    return result;
  }

  result.num_positions = dispersed_particles.size();
  result.num_hypotheses = dispersed_particles.size() * static_cast<std::size_t>(params_.da);

  /* ---- step 2: sift ---------------------------------------------------- */

  const Clock::time_point sift_start = Clock::now();
  std::vector<Candidate> caer_best_particles =
    sift_through_caer_panoramic(dispersed_particles);
  result.sift_ms = elapsed_ms(sift_start, Clock::now());

  if (caer_best_particles.empty())
  {
    result.message = "the sift kept nothing: no hypothesis produced a comparable map scan";
    result.elapsed_ms = elapsed_ms(start, Clock::now());
    return result;
  }

  /* ---- step 3: refine -------------------------------------------------- */

  const Clock::time_point refine_start = Clock::now();

  std::vector<SmResult> outputs;
  std::vector<Pose2> f2bs;
  outputs.reserve(caer_best_particles.size());
  f2bs.reserve(caer_best_particles.size());

  for (unsigned int i = 0; i < caer_best_particles.size(); i++)
  {
    SmResult output;
    Pose2 f2b;

    if (params_.do_fsm)
    {
      /* cbgl.cpp:1560-1565, which is handleInputPose() with do_fsm set */
      Pose2 hypothesis;
      hypothesis.x = caer_best_particles[i].x;
      hypothesis.y = caer_best_particles[i].y;
      hypothesis.t = caer_best_particles[i].yaw;
      do_fsm(hypothesis, &output, &f2b);
    }
    else
    {
      /* Neither do_icp nor do_fsm: handleInputPose() (cbgl.cpp:656-689) does
       * nothing at all, leaving output untouched. CBGL reads
       * outputs[score_idx].valid afterwards, so this port zero-initialises
       * SmResult rather than reading indeterminate memory. */
      f2b = Pose2();
    }

    outputs.push_back(output);
    f2bs.push_back(f2b);

    /* Apply transform to this hypothesis so that we may take the CAER
     * (cbgl.cpp:1577-1585, correctICPPose() at :374-397) */
    Pose2 corrected_pose = compose(
      Pose2{caer_best_particles[i].x, caer_best_particles[i].y, caer_best_particles[i].yaw},
      f2b);

    caer_best_particles[i].fsm_valid = (output.valid == 1);
    caer_best_particles[i].dx = output.x[0];
    caer_best_particles[i].dy = output.x[1];
    caer_best_particles[i].dt = output.x[2];
    caer_best_particles[i].x_refined = corrected_pose.x;
    caer_best_particles[i].y_refined = corrected_pose.y;
    caer_best_particles[i].yaw_refined = wrap_angle(corrected_pose.t);

    /* Have CAER as score_i instead of ICP's metric (cbgl.cpp:1582-1585) */
    std::vector<float> map_scan = scan_map(corrected_pose, params_.map_scan_method);
    double c = 0.0;
    if (map_scan.size() == nrays_)
      c = caer(world_scan_, map_scan, nrays_);
    else
      c = std::numeric_limits<double>::max();
    caer_best_particles[i].caer_final = c;
  }

  result.refine_ms = elapsed_ms(refine_start, Clock::now());

  /* ---- step 4: select -------------------------------------------------- */

  const Clock::time_point select_start = Clock::now();

  /* cbgl.cpp:1588-1592 keeps the hypothesis whose 1 / (caer + 1e-10) is
   * largest, i.e. whose CAER is smallest. */
  int score_idx = 0;
  for (unsigned int i = 1; i < caer_best_particles.size(); i++)
  {
    if (caer_best_particles[i].caer_final < caer_best_particles[score_idx].caer_final)
      score_idx = static_cast<int>(i);
  }

  /* cbgl.cpp:1604-1619: the winner is the corrected pose when the scan matcher
   * said it was valid, and the uncorrected hypothesis otherwise. */
  const Candidate & winner = caer_best_particles[score_idx];
  if (outputs[score_idx].valid == 1)
  {
    result.x = winner.x_refined;
    result.y = winner.y_refined;
    result.yaw = winner.yaw_refined;
    result.refined = true;
    result.message = "pose found by the sift and corrected by FSM";
  }
  else
  {
    result.x = winner.x;
    result.y = winner.y;
    result.yaw = winner.yaw;
    result.refined = false;
    if (!params_.do_fsm)
    {
      /* The deliberate sift-only configuration: no scan matcher is in the loop,
       * so "uncorrected" is the expected outcome on every call, not a rejection.
       * Saying otherwise reads as a failure on the normal path. */
      result.message = "sift only (do_fsm false): best hypothesis by CAER";
    }
    else
    {
      result.message = "no valid pose from the scan matcher; reporting the best "
        "hypothesis by CAER, uncorrected";
    }
  }
  result.caer = winner.caer_final;
  result.success = true;

  /* Rank the survivors by final CAER, best first. */
  std::vector<size_t> order(caer_best_particles.size());
  std::iota(order.begin(), order.end(), 0);
  std::sort(order.begin(), order.end(),
    [&caer_best_particles](size_t a, size_t b)
    {
      return caer_best_particles[a].caer_final < caer_best_particles[b].caer_final;
    });

  result.candidates.reserve(order.size());
  for (size_t i = 0; i < order.size(); i++)
  {
    Candidate c = caer_best_particles[order[i]];
    c.rank = static_cast<int>(i);
    /* Translate back out of the normalised frame. See convert_map(). */
    c.x += grid_.origin_x;
    c.y += grid_.origin_y;
    c.x_refined += grid_.origin_x;
    c.y_refined += grid_.origin_y;
    result.candidates.push_back(c);
  }

  cluster(&result.candidates);

  /* Collect the clusters, best rank first. */
  std::vector<int> seen;
  for (const Candidate & c : result.candidates)
  {
    if (std::find(seen.begin(), seen.end(), c.cluster) == seen.end())
      seen.push_back(c.cluster);
  }
  for (int id : seen)
  {
    Cluster cl;
    cl.id = id;
    for (const Candidate & c : result.candidates)
    {
      if (c.cluster != id)
        continue;
      cl.size++;
      if (cl.best_rank < 0 || c.rank < cl.best_rank)
      {
        cl.best_rank = c.rank;
        cl.x = c.x_refined;
        cl.y = c.y_refined;
        cl.yaw = c.yaw_refined;
        cl.caer = c.caer_final;
      }
    }
    result.clusters.push_back(cl);
  }

  result.select_ms = elapsed_ms(select_start, Clock::now());

  /* Translate back out of the normalised frame. See convert_map(). */
  result.x += grid_.origin_x;
  result.y += grid_.origin_y;

  result.elapsed_ms = elapsed_ms(start, Clock::now());
  return result;
}

/*******************************************************************************
 * @brief The verdict on an incoming scan.
 */
ScanCheck check_scan(const Scan & scan, const Params & params)
{
  ScanCheck c;
  if (scan.ranges.empty() || scan.angle_increment == 0.0)
  {
    c.reason = "scan carries no rays, or no angular increment";
    return c;
  }

  c.coverage_rad = scan.coverage();
  c.centre_rad = 0.5 * (scan.angle_min + scan.declared_angle_max());

  c.centred = std::fabs(c.centre_rad) <= params.fov_centre_tolerance_rad;
  c.panoramic = std::fabs(c.coverage_rad - 2 * M_PI) <= params.panoramic_tolerance_rad;

  const bool centred_ok = c.centred || !params.require_centred_coverage;
  const bool panoramic_ok = c.panoramic || !params.do_fsm;

  c.ok = centred_ok && panoramic_ok;

  char buf[512];
  if (!c.centred)
  {
    std::snprintf(buf, sizeof(buf),
      "the scan's declared coverage [%.3f, %.3f] rad is centred on %.3f rad, not on the "
      "sensor heading: CBGL sifts by rotating a map scan about the sensor heading, so a "
      "measurement that is not centred there cannot be matched this way",
      scan.angle_min, scan.declared_angle_max(), c.centre_rad);
    c.reason = buf;
  }
  else if (!c.panoramic)
  {
    std::snprintf(buf, sizeof(buf),
      "the scan's declared coverage is %.1f deg, not a full turn: the FSM refinement "
      "assumes a panoramic sensor",
      c.coverage_rad * 180.0 / M_PI);
    c.reason = buf;
  }
  else
  {
    c.reason = "declared coverage is a full turn centred on the sensor heading";
  }

  return c;
}

/*******************************************************************************
 * @brief Global localisation.
 */
Result global_localize(
  const Grid & grid, const Scan & scan, const Params & params, FftwPlans * plans)
{
  Result result;

  if (params.map_scan_method.compare("vanilla") == 0)
  {
    result.scan_check = check_scan(scan, params);
    result.message =
      "map_scan_method \"vanilla\" is not available: it is the one map scanner that "
      "lives in the ROS-coupled occupancy_grid_utils, which this port vendors but does "
      "not build. Use \"ray_marching\" (CBGL's default), \"bresenham\" or \"cddt\".";
    return result;
  }

  if (params.map_scan_method.compare("ray_marching") != 0 &&
    params.map_scan_method.compare("bresenham") != 0 &&
    params.map_scan_method.compare("cddt") != 0)
  {
    result.scan_check = check_scan(scan, params);
    result.message = "unknown map_scan_method \"" + params.map_scan_method +
      "\"; use \"ray_marching\", \"bresenham\" or \"cddt\"";
    return result;
  }

  if (params.laser_z_orientation.compare("upwards") != 0 &&
    params.laser_z_orientation.compare("downwards") != 0)
  {
    result.scan_check = check_scan(scan, params);
    result.message = "laser_z_orientation must be \"upwards\" or \"downwards\", not \"" +
      params.laser_z_orientation + "\"";
    return result;
  }

  if (params.dl <= 0 || params.da <= 0 || params.top_k_caers <= 0)
  {
    result.scan_check = check_scan(scan, params);
    result.message = "dl, da and top_k_caers must all be positive";
    return result;
  }

  if (params.do_undersample_scan && params.undersample_rate <= 0)
  {
    result.scan_check = check_scan(scan, params);
    result.message = "undersample_rate must be positive when do_undersample_scan is set";
    return result;
  }

  if (params.do_icp)
  {
    result.scan_check = check_scan(scan, params);
    result.message =
      "do_icp is set, but this port drops csm; set do_fsm instead (see PORT-NOTES.md)";
    return result;
  }

  CbglPipeline pipeline(grid, scan, params, plans);
  return pipeline.run();
}

/*******************************************************************************
 * @brief The hypotheses CBGL would consider.
 */
void disperse_hypotheses(
  const Grid & grid, const Params & params,
  std::vector<double> * poses, double * free_area_m2)
{
  poses->clear();
  if (free_area_m2 != nullptr)
    *free_area_m2 = 0.0;

  if (!grid.valid() || params.dl <= 0)
    return;

  map_t * map = convert_map(grid);
  const double area = free_area(map);
  if (free_area_m2 != nullptr)
    *free_area_m2 = area;

  const unsigned int n = static_cast<unsigned int>(params.dl * area);
  if (n == 0)
  {
    map_free(map);
    return;
  }

  if (params.rng_seed != 0)
    srand48(static_cast<long>(params.rng_seed));

  /* CBGL draws these through pf_init_model() over a pf_alloc'ed filter; the
   * draw itself is uniform_pose_generator() and nothing else, so calling it
   * directly reproduces the same sequence. */
  for (unsigned int i = 0; i < n; i++)
  {
    pf_vector_t p = uniform_pose_generator(static_cast<void *>(map));
    poses->push_back(p.v[0] + grid.origin_x);
    poses->push_back(p.v[1] + grid.origin_y);
    poses->push_back(wrap_angle(p.v[2]));
  }

  map_free(map);
}

}  // namespace cbgl_ros2
