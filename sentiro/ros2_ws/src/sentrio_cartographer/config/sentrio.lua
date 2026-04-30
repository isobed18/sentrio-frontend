include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "imu_link",
  published_frame = "base_link",
  odom_frame = "odom",
  provide_odom_frame = true,
  publish_frame_projected_to_2d = true,
  use_odometry = false,
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,
  lookup_transform_timeout_sec = 0.5,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 0.1,
  trajectory_publish_period_sec = 0.3,
  rangefinder_sampling_ratio = 1.0,
  odometry_sampling_ratio = 1.0,
  fixed_frame_pose_sampling_ratio = 1.0,
  imu_sampling_ratio = 1.0,
  landmarks_sampling_ratio = 1.0,
}

-- Stop-and-Go Mapping: her seferinde tam bir tarama biriktir
MAP_BUILDER.use_trajectory_builder_2d = true
MAP_BUILDER.num_background_threads = 2

TRAJECTORY_BUILDER_2D.num_accumulated_range_data = 1

-- LiDAR sensör ayarları (TFMini Plus: 0.15-8m)
TRAJECTORY_BUILDER_2D.min_range = 0.15
TRAJECTORY_BUILDER_2D.max_range = 8.0
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 5.0
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true

-- IMU ağırlıklandırma (Fiziksel eksenleri koda uyarlandı)
TRAJECTORY_BUILDER_2D.use_imu_data = true
TRAJECTORY_BUILDER_2D.imu_gravity_time_constant = 10.0
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 40.0
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 10.0

-- Correlative scan matcher (geniş arama penceresi)
-- Step motor 1-3 step kaçırırsa açısal hata ~3-5° olabiliyor; pencereyi 60°'ye çıkardık.
-- Translation cost ağırlığını biraz artırarak match'in robotu yanlış yere "kaydırmasını" frenliyoruz.
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.3
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(60.)
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.translation_delta_cost_weight = 5e-1
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.rotation_delta_cost_weight = 1e-1

-- Submap boyutu (Stop-and-go için ÇOK düşük olmalı, yoksa haritayı yayınlamak için 35 tarama yani 6 dakika bekler!)
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 2
TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.resolution = 0.05

-- Motion filter (stop-and-go: küçük hareketleri filtrele)
-- SIFIRLADIK: Çünkü robot hareket etmiyor, tüm taramaların haritaya ZORUNLU olarak eklenmesini istiyoruz!
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 0.0
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.0
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = 0.0

-- Pose graph optimizasyonu (Her 2 node'da bir optimize et)
POSE_GRAPH.optimization_problem.huber_scale = 1e1
POSE_GRAPH.optimize_every_n_nodes = 2
POSE_GRAPH.constraint_builder.min_score = 0.55
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.6

return options
