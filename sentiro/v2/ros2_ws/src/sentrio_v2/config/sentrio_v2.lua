-- ─────────────────────────────────────────────────────────────────────────
-- SENTRIO V2 — Cartographer config
--   Tek odali iclerde 25 mm/cell hassasiyetle 2D SLAM.
--   Onemli: voxel filter min_num_points 180-nokta scan'lerimizi rejekte
--   etmesin diye dusuk tutuldu (50). Aksi halde Cartographer hicbir scan
--   isleyemez ve TF map->base_footprint hic yayinlanmaz!
-- ─────────────────────────────────────────────────────────────────────────
include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder                   = MAP_BUILDER,
  trajectory_builder            = TRAJECTORY_BUILDER,
  map_frame                     = "map",
  tracking_frame                = "imu_link",
  published_frame               = "base_footprint",
  odom_frame                    = "odom",
  provide_odom_frame            = true,
  publish_frame_projected_to_2d = true,
  use_odometry                  = false,
  use_nav_sat                   = false,
  use_landmarks                 = false,
  num_laser_scans               = 1,
  num_multi_echo_laser_scans    = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds              = 0,
  lookup_transform_timeout_sec  = 0.5,
  submap_publish_period_sec     = 0.2,
  pose_publish_period_sec       = 0.05,
  trajectory_publish_period_sec = 0.2,
  rangefinder_sampling_ratio    = 1.0,
  odometry_sampling_ratio       = 1.0,
  fixed_frame_pose_sampling_ratio = 1.0,
  imu_sampling_ratio            = 1.0,
  landmarks_sampling_ratio      = 1.0,
}

MAP_BUILDER.use_trajectory_builder_2d = true
MAP_BUILDER.num_background_threads    = 4

-- ─── TRAJECTORY (her scan nasil islenir) ─────────────────────────────────
TRAJECTORY_BUILDER_2D.num_accumulated_range_data = 1

-- LiDAR menzili: TFMini Plus 8m, ama ic mekanlarda 3m sonrasi yansima.
-- min_range firmware'in scan_msg.range_min'inden DUSUK olmali (0.25 vs 0.15).
TRAJECTORY_BUILDER_2D.min_range                  = 0.15
TRAJECTORY_BUILDER_2D.max_range                  = 5.0
TRAJECTORY_BUILDER_2D.missing_data_ray_length    = 3.0

-- ! KRITIK: 180-nokta scan'imiz icin min_num_points 50 olmali. V1'de 150 idi
-- ve scan'leri rejekte ediyordu (firmware INFINITY ile no-return isaretledigi
-- icin gecerli nokta sayisi 100'un altina dusebiliyor).
TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.max_length      = 0.5
TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.min_num_points  = 50
TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.max_range       = 8.0

-- IMU ile birlikte (firmware 20 Hz IMU yayinliyor)
TRAJECTORY_BUILDER_2D.use_imu_data            = true
TRAJECTORY_BUILDER_2D.imu_gravity_time_constant = 10.0

-- Ceres yerel scan match — yumusatildi (TFMini noktasal scan icin)
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 10.0
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight    = 40.0
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.ceres_solver_options.use_nonmonotonic_steps = true
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.ceres_solver_options.max_num_iterations     = 20
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.ceres_solver_options.num_threads            = 2

-- Real-time correlative scan matcher (kaba yerel match)
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window  = 0.3
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(45.0)
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.translation_delta_cost_weight = 0.5
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.rotation_delta_cost_weight    = 0.1

-- Submap (mm hassasiyet hedefli, 25 mm/cell)
TRAJECTORY_BUILDER_2D.submaps.num_range_data                                   = 30
TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.resolution                       = 0.025
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.hit_probability  = 0.65
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.miss_probability = 0.40
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.insert_free_space = true

-- Motion filter (kucuk titremeleri sus)
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds   = 0.2
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.05
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians   = math.rad(2.0)

-- ─── POSE GRAPH (loop closure) ───────────────────────────────────────────
POSE_GRAPH.optimize_every_n_nodes                 = 5
POSE_GRAPH.constraint_builder.sampling_ratio      = 0.5
POSE_GRAPH.constraint_builder.max_constraint_distance = 8.0
POSE_GRAPH.constraint_builder.min_score           = 0.55
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.6

POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.linear_search_window  = 7.0
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.angular_search_window = math.rad(30.0)
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.branch_and_bound_depth = 7

POSE_GRAPH.global_sampling_ratio = 0.003
POSE_GRAPH.global_constraint_search_after_n_seconds = 10.0

POSE_GRAPH.constraint_builder.ceres_scan_matcher.translation_weight = 10.0
POSE_GRAPH.constraint_builder.ceres_scan_matcher.rotation_weight    = 1.0
POSE_GRAPH.constraint_builder.ceres_scan_matcher.ceres_solver_options.max_num_iterations = 20

POSE_GRAPH.matcher_translation_weight                                  = 5e2
POSE_GRAPH.matcher_rotation_weight                                     = 1.6e3
POSE_GRAPH.optimization_problem.huber_scale                            = 1e1
POSE_GRAPH.optimization_problem.acceleration_weight                    = 1e3
POSE_GRAPH.optimization_problem.rotation_weight                        = 3e5
POSE_GRAPH.optimization_problem.local_slam_pose_translation_weight     = 1e5
POSE_GRAPH.optimization_problem.local_slam_pose_rotation_weight        = 1e5
POSE_GRAPH.optimization_problem.odometry_translation_weight            = 1e5
POSE_GRAPH.optimization_problem.odometry_rotation_weight               = 1e5
POSE_GRAPH.optimization_problem.ceres_solver_options.max_num_iterations = 50

POSE_GRAPH.max_num_final_iterations = 200

return options
