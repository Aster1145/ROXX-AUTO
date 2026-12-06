-- roxx_cartographer — Cartographer 2D configuration for the RPLIDAR A1 in the
-- NIDAR AirMouse indoor arena.
--
-- Every number here is justified by an arena dimension or a sensor spec, because
-- Cartographer's defaults are tuned for a robot vacuum in a living room and are
-- wrong in a 15 m arena with 1 m corridors.
--
-- Sensor: RPLIDAR A1M8, 360 deg, 5.5 Hz, ~1 deg angular resolution,
--         0.15-12 m range, ~1 % range noise at 2 m.
-- Arena : 15 m x 15 m envelope, 1 m corridors, 2 m rooms, 8 ft ceiling (Rule 8.22).

include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "base_link",
  -- Publishes in the lidar frame, which the driver already rotates to REP-103 body
  -- convention. If this ever becomes the raw sensor frame, every scan is 90 deg off.
  published_frame = "base_link",
  odom_frame = "odom",
  provide_odom_frame = false,   -- roxx_gtsam_align owns map->odom
  publish_frame_projected_to_2d = true,
  use_odometry = true,          -- VIO + EKF, not wheel odometry
  use_nav_sat = false,          -- GPS-denied, by definition of the problem statement
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_submaps = 0,
  num_point_clouds = 0,
  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 30e-3,
  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}

MAP_BUILDER.use_trajectory_builder_2d = true
MAP_BUILDER.num_background_threads = 2   -- Pi 5 has 4 cores; leave 2 for perception

-- 5 cm submap: the arena's smallest feature is a 1 m doorway, so 5 cm resolves it
-- with 20 cells across. Going finer costs CPU without buying a single grid cell.
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 90
TRAJECTORY_BUILDER_2D.min_range = 0.15          -- A1M8 blind zone
TRAJECTORY_BUILDER_2D.max_range = 8.0           -- 15 m arena diagonal is 21 m, but a
                                                -- return beyond 8 m only arrives
                                                -- through a doorway; trusting it
                                                -- smears the map.
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 6.0

TRAJECTORY_BUILDER_2D.use_imu_data = true
TRAJECTORY_BUILDER_2D.imu_minimum_period = 0.02

-- Real-time correlative scan matching. In a corridor this is the difference between
-- a sharp map and a smeared one: the scan matcher must be allowed to slide the scan
-- a full cell to stay aligned with walls it can see.
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.15
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window =
    math.radians(10.)
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.translation_delta_cost_weight = 1e-1
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.rotation_delta_cost_weight = 1e-1

-- Ceres scan matcher
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 1.
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 10.
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 40.

-- Motion filter: at 0.45 m/s, 0.02 m of translation is 44 ms. Denser than this and
-- the Pi 5 spends its budget on scan matching instead of the depth projection that
-- finds survivors.
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 0.2
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.02
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.radians(0.5)

-- Submap resolution: 5 cm, as above.
TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.resolution = 0.05
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.range_data_inserter_type =
    "PROBABILITY_GRID_INSERTER_2D"
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.hit_probability = 0.55
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.miss_probability = 0.49

-- Fast-correlative matching for loop closure. In a symmetric maze there WILL be
-- false loop closures between identical corridors; a tight window and a high score
-- threshold keeps them out.
TRAJECTORY_BUILDER_2D.loop_closure_adaptive_variance = true
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 90

POSE_GRAPH.optimize_every_n_nodes = 30
POSE_GRAPH.constraint_builder.min_score = 0.62
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.68
-- A false loop closure in a rotationally-symmetric maze collapses the whole map.
-- 0.68 global score is deliberately strict: we would rather drift 15 cm than
-- teleport the map.
POSE_GRAPH.optimization_problem.huber_scale = 5e1
POSE_GRAPH.max_num_final_iterations = 8

return options
