-- ════════════════════════════════════════════════════════════════════════
-- SENTRIO Cartographer config — ONLINE (PC bagli) yuksek hassasiyet modu
-- Hedef: en dogru kroki, agresif loop closure, mm seviyesinde tekrarlanabilirlik
-- ════════════════════════════════════════════════════════════════════════
include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "imu_link",
  -- base_footprint URDF kokunun ust frame'i; bu sayede map->odom->base_footprint
  -- ->base_link->lidar tam zincir kurulur, navigator TF lookup ile robot
  -- pozunu MAP frame'de okuyabilir.
  published_frame = "base_footprint",
  odom_frame = "odom",
  provide_odom_frame = true,
  publish_frame_projected_to_2d = true,
  use_odometry = false,                -- Sim'de odom var ama Cartographer kendi tahmin etsin (loop closure icin)
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,
  lookup_transform_timeout_sec = 0.5,
  submap_publish_period_sec = 0.2,
  pose_publish_period_sec = 0.05,      -- 20 Hz pose yayini (eski 10Hz)
  trajectory_publish_period_sec = 0.2,
  rangefinder_sampling_ratio = 1.0,
  odometry_sampling_ratio = 1.0,
  fixed_frame_pose_sampling_ratio = 1.0,
  imu_sampling_ratio = 1.0,
  landmarks_sampling_ratio = 1.0,
}

MAP_BUILDER.use_trajectory_builder_2d = true
MAP_BUILDER.num_background_threads = 4   -- PC'nin gucunu kullan (4 thread)

-- ─── TRAJECTORY BUILDER (her tarama nasil islenir) ──────────────────────
TRAJECTORY_BUILDER_2D.num_accumulated_range_data = 1

-- LiDAR ayarlari — TFMini Plus 8m menzilli ama gercek odalarda 3m
-- sonrasi yansima/parazit. 3.0m sinir hem gerceklik hem kesif zorunlulugu.
TRAJECTORY_BUILDER_2D.min_range = 0.15
TRAJECTORY_BUILDER_2D.max_range = 3.0
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 2.5

-- Adaptive voxel filter: yuksek yogunluklu nokta dagilim, daha tutarli match
TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.max_length = 0.3
TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.min_num_points = 150
TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.max_range = 8.0

-- IMU agirligi
TRAJECTORY_BUILDER_2D.use_imu_data = true
TRAJECTORY_BUILDER_2D.imu_gravity_time_constant = 10.0

-- Ceres scan matcher (hassas yerel match)
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 20.0
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 40.0
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.ceres_solver_options.use_nonmonotonic_steps = true
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.ceres_solver_options.max_num_iterations = 30   -- 20 -> 30 (daha cok iter, daha kesin)
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.ceres_solver_options.num_threads = 2

-- Real-time correlative scan matcher (kaba match)
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.3
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(60.0)
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.translation_delta_cost_weight = 5e-1
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.rotation_delta_cost_weight = 1e-1

-- Submap (yuksek cozunurluk + cok tarama = dogru harita)
-- 0.05m -> 0.025m: 4x bellek ama 25mm hassasiyet (proje gereksinimi mm seviyesi)
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 35
TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.resolution = 0.025
-- KRITIK: hit/miss probability'ler "engel ile duvar arasi gri" sorununu cozer
-- Eski: hit=0.55, miss=0.49 (default) -> miss ne dushuruyor ne yukselltiyordu,
-- isin yolundaki hucreler "unknown" kaldi, A* unknown traversable yapinca
-- robot engele girdi.
-- Yeni: miss=0.40 (agresif free-marking) -> isin yolu net free, sadece
-- gercek engel hucresi blocked. Engel kenarlari ve duvar yuzu net.
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.hit_probability = 0.65
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.miss_probability = 0.40
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.insert_free_space = true

-- Motion filter — kucuk degisiklikleri sussum (gurultu engellesin)
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 0.2
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.05
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(2.0)

-- ─── POSE GRAPH (loop closure + global optimizasyon) ────────────────────
-- Her node'da global optimizasyon — pahali ama dogru
POSE_GRAPH.optimize_every_n_nodes = 5

-- Loop closure constraint search — agresif, sik ara
POSE_GRAPH.constraint_builder.sampling_ratio = 0.5             -- 0.3 -> 0.5 (her node'un %50'sinde aday ara)
POSE_GRAPH.constraint_builder.max_constraint_distance = 8.0    -- 15m -> 8m (oda kucuk)
POSE_GRAPH.constraint_builder.min_score = 0.6                  -- 0.55 -> 0.6 (yanlis loop'lara karsi sert)
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.65

-- Fast correlative scan matcher (loop closure aday tarama)
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.linear_search_window = 7.0
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.angular_search_window = math.rad(30.0)
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.branch_and_bound_depth = 7

-- Global SLAM (oda dolasildiginda eski yerleri tekrar tani)
POSE_GRAPH.global_sampling_ratio = 0.003
POSE_GRAPH.global_constraint_search_after_n_seconds = 10.0    -- 10 sn'de bir global ara

-- Loop closure ceres optimizasyonu
POSE_GRAPH.constraint_builder.ceres_scan_matcher.translation_weight = 10.0
POSE_GRAPH.constraint_builder.ceres_scan_matcher.rotation_weight = 1.0
POSE_GRAPH.constraint_builder.ceres_scan_matcher.ceres_solver_options.max_num_iterations = 20

-- Pose graph optimizasyonu agirliklari
POSE_GRAPH.matcher_translation_weight = 5e2
POSE_GRAPH.matcher_rotation_weight = 1.6e3
POSE_GRAPH.optimization_problem.huber_scale = 1e1
POSE_GRAPH.optimization_problem.acceleration_weight = 1e3
POSE_GRAPH.optimization_problem.rotation_weight = 3e5
POSE_GRAPH.optimization_problem.local_slam_pose_translation_weight = 1e5
POSE_GRAPH.optimization_problem.local_slam_pose_rotation_weight = 1e5
POSE_GRAPH.optimization_problem.odometry_translation_weight = 1e5
POSE_GRAPH.optimization_problem.odometry_rotation_weight = 1e5
POSE_GRAPH.optimization_problem.ceres_solver_options.max_num_iterations = 50

-- Final optimizasyon — finish_trajectory cagirildiginda
POSE_GRAPH.max_num_final_iterations = 200

return options
