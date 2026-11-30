/*
 * cbgl_ros2 - CBGL (IROS'24) global localisation for ROS 2 / Jazzy
 *
 * ROS-free core: dispersal -> sift -> refine -> select.
 *
 * This header is new code (it is the port's boundary). The algorithm behind it
 * is Alexandros Philotheou's CBGL, MIT licensed; see LICENSES.md and
 * PORT-NOTES.md. Every function that implements the algorithm lives in
 * cbgl_core.cpp and cites the cbgl.cpp line range it was taken from.
 */
#ifndef CBGL_ROS2_CBGL_CORE_HPP
#define CBGL_ROS2_CBGL_CORE_HPP

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace cbgl_ros2
{

/*******************************************************************************
 * @brief A 2D occupancy grid, in nav_msgs/OccupancyGrid terms and nothing else.
 *
 * `cells` is that message's `data` verbatim: row-major, row 0 is the row at
 * `origin_y`, one int8_t per cell, values -1 (unknown), 0 (free) or 100
 * (occupied). This is exactly what CBGL::convertMap() (cbgl.cpp:250-276)
 * consumes, so no interpretation happens on the way in.
 */
struct Grid
{
  unsigned int width = 0;
  unsigned int height = 0;
  double resolution = 0.0;

  /* World coordinates of the centre of cell (0, 0), i.e. OccupancyGrid's
   * info.origin.position. */
  double origin_x = 0.0;
  double origin_y = 0.0;

  std::vector<int8_t> cells;

  bool valid() const
  {
    return width > 0 && height > 0 && resolution > 0.0 &&
           cells.size() == static_cast<std::size_t>(width) * height;
  }
};

/*******************************************************************************
 * @brief A range scan, in sensor_msgs/LaserScan terms and nothing else.
 */
struct Scan
{
  std::vector<double> ranges;
  double angle_min = 0.0;
  double angle_increment = 0.0;
  double range_min = 0.0;
  double range_max = 0.0;
  std::string frame_id;

  /* The scan's *declared* angular end, i.e. LaserScan's own angle_max field,
   * which is not in general angle_min + (n-1) * angle_increment: a driver that
   * declares a full turn over 1000 beams may still report angle_max = +pi.
   * CBGL uses the declared value (cbgl.cpp:1999-2000), so this port does too.
   * Leave it <= angle_min to have it derived from the beams instead. */
  double angle_max = 0.0;

  /* The angle of the last beam, as the beams themselves imply. */
  double last_beam_angle() const
  {
    return angle_min +
           (ranges.empty() ? 0.0 : static_cast<double>(ranges.size() - 1) * angle_increment);
  }

  /* The declared angular end, falling back to the last beam's angle. */
  double declared_angle_max() const
  {
    return (angle_max > angle_min) ? angle_max : last_beam_angle();
  }

  /* The declared angular coverage. */
  double coverage() const { return declared_angle_max() - angle_min; }
};

/*******************************************************************************
 * @brief Everything CBGL takes from its three YAML files, plus the two things
 * this port needs that CBGL got from ROS (the base<--laser transform) or does
 * not have at all (reproducible seeding, a cluster report).
 *
 * The comments name the YAML key each field mirrors and the file it comes from.
 */
struct Params
{
  /* ---- configuration_files/params_cbgl.yaml ------------------------------ */

  /* Locational density in poses per square metre. CBGL's own default, and the
   * one the offline harness keeps so that its output stays comparable with
   * earlier runs. The ROS 2 node ships 30 instead: measured on the target robot
   * that is what turns 0.71 m and a 39 degree spread in yaw into 0.059 m. See
   * tools/README-port.md section 3. */
  int dl = 15;

  /* Angular density in poses per cycle. CBGL's default; the node ships 64 for
   * the same measurement as dl above. */
  int da = 32;

  /* The k pose estimates with the least CAER are scan-to-map-scan matched. */
  int top_k_caers = 10;

  /* {vanilla|ray_marching|cddt|bresenham}. "vanilla" is refused: it is the one
   * map scanner that lives in the ROS-coupled occupancy_grid_utils (see
   * PORT-NOTES.md). */
  std::string map_scan_method = "ray_marching";

  /* z axis points {upwards|downwards}; picks the sign of the angular
   * progression. Validated for the target robot as "upwards". */
  std::string laser_z_orientation = "upwards";

  /* Undersample number of ranges. */
  bool do_undersample_scan = true;
  int undersample_rate = 1;

  /* Global pose retrieval method. do_icp needs csm, which this port drops, so
   * do_icp must stay false.
   *
   * do_fsm defaults to FALSE here, unlike CBGL. Measured on the target robot
   * (2026-10-15, real map + real scan): sift alone 0.059 m position error in
   * 3.20 s; sift + FSM 1.3-7.2 m with yaw off by ~150 deg, every refined
   * candidate 3-4x worse in CAER than before refinement. The FSM's ray model is
   * hard-coded to a full turn (fsm_core.h:138, 297) while this lidar leaves
   * ~131 deg of its declared 360 deg without returns. See params_cbgl.yaml and
   * log_entry_2026-10-15_backend_evaluation.md. */
  bool do_icp = false;
  bool do_fsm = false;

  /* CBGL publishes H, H_1, H_2 and the execution time on ROS topics. Accepted
   * here and reported through Result instead. */
  bool publish_pose_sets = false;

  /* ---- configuration_files/params_fsm.yaml ------------------------------- */

  unsigned int num_iterations = 3;
  double xy_bound = 1.2;
  double t_bound = 0.786;
  unsigned int max_counter = 200;
  unsigned int min_magnification_size = 0;
  unsigned int max_magnification_size = 3;
  unsigned int max_recoveries = 10;

  /* ---- what ROS used to supply, and what this port adds ------------------ */

  /* The static base_frame_id <-- laser frame transform, as CBGL obtained it
   * from tf (cbgl.cpp:594-623) and used it in doFSM (cbgl.cpp:478) and
   * scanMap (cbgl.cpp:1859-1860). Identity unless the caller fills it in. */
  double base_to_laser_x = 0.0;
  double base_to_laser_y = 0.0;
  double base_to_laser_yaw = 0.0;

  /* 0 keeps CBGL's behaviour (drand48 seeded by the C library, i.e. as if by
   * srand48(1)). Any other value calls srand48(value) first. */
  unsigned long rng_seed = 0;

  /* Refuse a scan whose declared coverage is not centred on the sensor
   * heading. CBGL documents that the FSM path only applies to panoramic
   * sensors (configuration_files/params_cbgl.yaml:48-52) and sifts by
   * rotating a panoramic map scan about the sensor heading, which is only
   * meaningful when the measurement's declared span is centred there. */
  bool require_centred_coverage = true;
  double fov_centre_tolerance_rad = 0.01;

  /* A scan is "panoramic" for FSM's purposes when its declared coverage is a
   * full turn, within this tolerance. FSM::Match::fmtdbh hard-codes a full
   * turn in its ray model (fsm_core.h:138, 297), so it cannot be handed a
   * sub-range. */
  double panoramic_tolerance_rad = 0.01;

  /* ---- reporting only; does not touch the algorithm ---------------------- */

  /* Two candidates belong to the same cluster when their positions are within
   * this radius and their orientations within cluster_yaw_rad. */
  double cluster_radius_m = 0.5;
  double cluster_yaw_rad = 0.5235987755982988;  /* 30 deg */
};

/*******************************************************************************
 * @brief The verdict on an incoming scan.
 */
struct ScanCheck
{
  bool ok = false;
  bool centred = false;
  bool panoramic = false;
  double coverage_rad = 0.0;
  double centre_rad = 0.0;
  std::string reason;
};

/*******************************************************************************
 * @brief What check_scan() decides, and the reason in words.
 *
 * The ROS 2 node refuses to search when this says no. The offline harness
 * prints it and, for deliberate sub-range experiments, can be told to carry on.
 */
ScanCheck check_scan(const Scan & scan, const Params & params);

/*******************************************************************************
 * @brief One pose hypothesis that survived the sift, and what became of it.
 */
struct Candidate
{
  /* 0 is the best by caer_final. */
  int rank = -1;

  /* The pose as the sift left it (step 2), in the map frame. */
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;

  /* CAER of this rotated hypothesis against the measurement (step 2). */
  double caer_sift = 0.0;

  /* The FSM correction (step 3), in the laser frame. */
  bool fsm_valid = false;
  double dx = 0.0;
  double dy = 0.0;
  double dt = 0.0;

  /* The corrected pose (step 3). Equals the sift pose when fsm_valid is false. */
  double x_refined = 0.0;
  double y_refined = 0.0;
  double yaw_refined = 0.0;

  /* CAER of the corrected pose against the measurement (step 4). */
  double caer_final = 0.0;

  int cluster = -1;
};

/*******************************************************************************
 * @brief A group of candidates that landed in the same place.
 *
 * This is a report, not part of CBGL: nothing in cbgl.cpp clusters anything.
 */
struct Cluster
{
  int id = -1;
  int size = 0;
  int best_rank = -1;
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  double caer = 0.0;
};

/*******************************************************************************
 * @brief The outcome of one global localisation.
 */
struct Result
{
  /* The pipeline ran to completion and produced a pose. */
  bool success = false;

  /* The winning pose was corrected by the scan matcher rather than left as the
   * sift found it (CBGL's `outputs[score_idx].valid == 1`). */
  bool refined = false;

  /* In words: why it failed, or what the winner is. */
  std::string message;

  /* The best pose, in the map frame. */
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;

  /* Its CAER (step 4). */
  double caer = 0.0;

  /* The survivors of the sift, ranked by caer_final ascending. */
  std::vector<Candidate> candidates;

  /* Clusters among those survivors, ordered by their best rank. */
  std::vector<Cluster> clusters;

  /* dl * free_area positions, each sifted at da orientations. */
  std::size_t num_positions = 0;
  std::size_t num_hypotheses = 0;
  double free_area_m2 = 0.0;

  /* Wall-clock, in milliseconds. */
  double elapsed_ms = 0.0;
  double sift_ms = 0.0;
  double refine_ms = 0.0;
  double select_ms = 0.0;

  ScanCheck scan_check;
};

/*******************************************************************************
 * @brief The FFTW plans the scan matcher runs on, cached across calls.
 *
 * cbgl.cpp:217-244 (CBGL::cacheFFTW3Plans) creates the two plans once, when the
 * first scan arrives, and reuses them for every later global localisation. The
 * plans are sized to the number of rays of that first scan, so a caller that
 * keeps one of these must keep feeding scans of that length (or accept a
 * re-plan when the length changes).
 *
 * The plan handles are held as void* so that this header does not have to drag
 * <fftw3.h> into everything that includes it; they are fftw_plan inside.
 */
class FftwPlans
{
public:
  FftwPlans() = default;
  ~FftwPlans();

  FftwPlans(const FftwPlans &) = delete;
  FftwPlans & operator=(const FftwPlans &) = delete;

  /* Creates (or re-creates, if the size changed) both plans. Returns false if
   * FFTW could not allocate them. */
  bool ensure(unsigned int size);

  /* The number of rays the current plans are for; 0 if none. */
  unsigned int size() const { return size_; }

  void * r2r_plan() const { return r2rp_; }
  void * c2r_plan() const { return c2rp_; }

private:
  void destroy();

  void * r2rp_ = nullptr;
  void * c2rp_ = nullptr;
  unsigned int size_ = 0;
};

/*******************************************************************************
 * @brief Global localisation: the four steps of CBGL, and nothing else.
 *
 * @param[in] grid The map.
 * @param[in] scan The measurement. Its rays are interpreted as
 *            angle_min + i * angle_increment, counter-clockwise, in the laser
 *            frame, as a LaserScan's are.
 * @param[in] params Everything tunable.
 * @param[in,out] plans Optional cache of the scan matcher's FFTW plans. Pass the
 *            same object across calls to avoid re-planning; pass nullptr (the
 *            default) and the call plans and tears down its own.
 * @return The best pose, the ranked survivors, the clusters, and timings.
 *
 * A malformed grid or scan, or a scan that check_scan() rejects while the
 * params ask for the FSM path, comes back with success == false and the reason
 * in `message`; it does not throw.
 */
Result global_localize(
  const Grid & grid, const Scan & scan, const Params & params,
  FftwPlans * plans = nullptr);

/*******************************************************************************
 * @brief The dl * free_area * da pose hypotheses CBGL would consider, for tests
 * and for the harness's dry-run mode. Positions are drawn exactly as
 * CBGL::uniformPoseGenerator() draws them (cbgl.cpp:2258-2286).
 *
 * @param[out] poses x, y, yaw triples in the map frame, in draw order.
 */
void disperse_hypotheses(
  const Grid & grid, const Params & params,
  std::vector<double> * poses, double * free_area_m2);

}  // namespace cbgl_ros2

#endif  /* CBGL_ROS2_CBGL_CORE_HPP */
