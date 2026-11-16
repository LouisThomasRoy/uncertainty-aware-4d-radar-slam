# Parameters of the evaluated configuration

Generated from the launch files `radar_online_{hercules,snail,rover}.launch` of this repository (`roslaunch --dump-params`, launch defaults). Columns: HeRCULES, SNAIL Radar, Outdoors (`radar_online_rover.launch`). ″ = same value as the first column. – = not set on that platform. The only per-sequence value is `T_init`, the gyroscope calibration window at start-up (the start-up standstill minus 0.5 s; it has no default).

## Per-sequence `T_init` [s]

| Platform | Sequence | `T_init` |
|---|---|---|
| HeRCULES | Bridge01 | 0.0 |
| HeRCULES | Library01 | 0.0 |
| HeRCULES | Parking03 | 1.1 |
| HeRCULES | Sports01 | 1.6 |
| HeRCULES | Street01 | 0.5 |
| SNAIL | 20240113_3 | 11.0 |
| SNAIL | 20240115_2 | 16.9 |
| SNAIL | 20240113_1 | 14.4 |
| SNAIL | 20240123_2 | 18.8 |
| SNAIL | 20240123_3 | 12.2 |
| Outdoors | ditches | 1.9 |
| Outdoors | featuresAndGps | 2.0 |
| Outdoors | field | 2.5 |
| Outdoors | insideGarage | 3.0 |
| Outdoors | mixOfNicefeaturesAndOpenSpace | 11.0 |
| Outdoors | niceFeatures | 8.7 |
| Outdoors | twigs | 14.8 |

## Launch arguments (defaults)

| Parameter | HeRCULES | SNAIL | Outdoors |
|---|---|---|---|
| `T_init` | – | ″ | ″ |
| `accum_distance_thresh` | `200.0` | ″ | ″ |
| `accumulation_window` | `2.0` | ″ | ″ |
| `b_0_w_z_deg` | `0` | ″ | ″ |
| `bag_rate` | `1` | ″ | ″ |
| `bag_skip` | `0` | ″ | ″ |
| `calib_gyro` | `true` | ″ | ″ |
| `calibration_0` | `$(arg data_path)radar0_config` | ″ | ″ |
| `calibration_1` | `$(arg data_path)radar1_config` | ″ | ″ |
| `calibration_2` | `$(arg data_path)radar2_config` | ″ | ″ |
| `cov_aware_downsample` | `true` | ″ | ″ |
| `data_path` | `/path_to_data/` | ″ | ″ |
| `drift_cov_carry_bias` | `true` | ″ | ″ |
| `enable_floor_detection` | `true` | ″ | ″ |
| `enable_ground_truth` | `true` | ″ | ″ |
| `enable_imu_filter` | `false` | `true` | `true` |
| `enable_localizability_gate` | `false` | ″ | ″ |
| `enable_localizability_info` | `true` | ″ | ″ |
| `enable_loop_closure` | `true` | ″ | ″ |
| `enable_map_generation` | `false` | ″ | ″ |
| `enable_planar_prior` | `true` | ″ | ″ |
| `enable_rviz` | `true` | ″ | ″ |
| `enable_sm_edge` | `true` | ″ | ″ |
| `enable_xrio_edge` | `true` | ″ | ″ |
| `enable_xrio_thresholding` | `true` | ″ | ″ |
| `estimate_extrinsics` | – | – | `true` |
| `floor_height_clip_range` | `0.7` | ″ | ″ |
| `floor_normal_filter_thresh` | `25.0` | ″ | ″ |
| `floor_normal_thresh` | `15.0` | ″ | ″ |
| `floor_pts_thresh` | `30` | ″ | ″ |
| `floor_sensor_height` | `0.5` | ″ | ″ |
| `floor_tolerance` | `0.15` | ″ | ″ |
| `floor_use_normal_filtering` | `true` | ″ | ″ |
| `full_solve_interval` | `60.0` | ″ | ″ |
| `full_solve_keyframe_interval` | `0` | ″ | ″ |
| `graph_edge_log` | `''` | ″ | ″ |
| `graph_update_interval` | `0.1` | ″ | ″ |
| `ground_truth_frame_id` | `radar_map` | ″ | ″ |
| `ground_truth_topic` | `/ground_truth_path` | ″ | ″ |
| `ground_truth_tum_file` | `$(arg data_path)ground_truth.tum` | ″ | ″ |
| `gtsam_first_node_stddev_rot` | `1.0` | ″ | ″ |
| `gtsam_first_node_stddev_trans` | `1.0` | ″ | ″ |
| `gtsam_relinearize_skip` | `1` | ″ | ″ |
| `gtsam_relinearize_threshold` | `0.01` | ″ | ″ |
| `gtsam_smoother_lag` | `50.0` | ″ | ″ |
| `historyKeyframeFitnessScore` | `5` | ″ | ″ |
| `imu_filter_cutoff_hz` | `10.0` | `15.0` | `15.0` |
| `imu_filter_gyro` | `false` | `true` | `true` |
| `imu_filter_imu_rate_hz` | `100.0` | ″ | ″ |
| `keyframe_delta_angle` | `0.2` | `0.3` | `0.2` |
| `keyframe_delta_trans` | `0.75` | `1.0` | `1.0` |
| `localizability_min_eigenvalue` | `0.02` | `0.02` | `0.2` |
| `localizability_mode` | `full` | ″ | ″ |
| `localizability_noise_sigma` | `0.1` | ″ | ″ |
| `localizability_reg` | `1e-4` | `1e-4` | `1e-3` |
| `localizability_strength` | `1.0` | ″ | ″ |
| `log_nis` | `false` | ″ | ″ |
| `loop_candidate_radius_base` | `5` | ″ | ″ |
| `loop_candidate_radius_base_z` | `4.0` | ″ | ″ |
| `loop_closure_edge_robust_kernel` | `NONE` | ″ | ″ |
| `loop_closure_edge_robust_kernel_size` | `1.0` | ″ | ″ |
| `loop_closure_info_scale` | `0.1` | ″ | ″ |
| `loop_closure_initial_guess` | `identity_and_graph` | ″ | ″ |
| `loop_last_edge_radius_base` | `3.0` | ″ | ″ |
| `max_keyframes_per_update` | `50` | ″ | ″ |
| `max_r_cond` | `1e4` | `1.0e3` | `1.0e3` |
| `max_xrio_diff_angle` | `0.05` | ″ | ″ |
| `max_xrio_diff_trans` | `0.2` | ″ | ″ |
| `max_yaw_difference` | `360` | ″ | ″ |
| `n_radar` | – | – | `3` |
| `nhc_enabled` | `false` | ″ | ″ |
| `nhc_rate_divider` | `20` | `5` | `5` |
| `nhc_sigma_lateral` | `0.1` | `0.2` | `0.2` |
| `nhc_sigma_vertical` | `0.5` | `3.0` | `3.0` |
| `noise_psd_b_w_deg` | `0.000005` | ″ | ″ |
| `odometry_drift_scale_xy` | `0.12` | ″ | ″ |
| `odometry_drift_scale_z` | `1.0` | ″ | ″ |
| `odometry_drift_xy` | `0.1` | ″ | ″ |
| `odometry_drift_z` | `0.20` | ″ | ″ |
| `odometry_edge_fusion` | `independent` | ″ | ″ |
| `odometry_fusion_mode` | `xrio_only` | ″ | ″ |
| `physical_surface_cov` | `false` | ″ | ″ |
| `planar_prior_z_stddev` | `0.01` | ″ | ″ |
| `pub_delay` | `5` | ″ | ″ |
| `radar_bag` | `accumulated_bags/radar_4dradarslam_cov_125s.bag` | ″ | ″ |
| `radar_correct_yaw` | `false` | ″ | ″ |
| `radar_outlier_percentil` | `0.05` | ″ | ″ |
| `radar_topics` | – | – | `["/radar0", "/radar1", "/radar2"]` |
| `raw_bag` | `data_ros1_radaronly.bag` | ″ | ″ |
| `record` | `true` | ″ | ″ |
| `record_bag` | `$(arg data_path)result.bag` | ″ | ″ |
| `recovery_correct_attitude` | `false` | ″ | ″ |
| `reg_num_threads_loop` | `3` | ″ | ″ |
| `reg_num_threads_sm` | `3` | ″ | ″ |
| `registration_method` | – | – | `FAST_APDGICP` |
| `sc_azimuth_range` | – | – | `135` |
| `sigma_b_w_deg` | `0.0003` | ″ | ″ |
| `sigma_offset_radar_z` | `0.05` | – | – |
| `sliding_window_include_loop_edges` | `true` | ″ | ″ |
| `sm_edge_max_stddev_q` | `1.0` | ″ | ″ |
| `sm_edge_max_stddev_x` | `5.0` | ″ | ″ |
| `sm_edge_max_stddev_z` | `2.0` | ″ | ″ |
| `sm_fitness_cov_scale` | `0.0023` | `0.0016` | `0.0052` |
| `sm_registration_log` | `''` | ″ | ″ |
| `sm_yaw_aiding_enabled` | `false` | ″ | ″ |
| `sm_yaw_aiding_min_speed` | `0` | `1.0` | `1.0` |
| `sm_yaw_aiding_sigma_deg` | `1.0` | `1` | `1.0` |
| `surface_cov_scale` | `1.0` | ″ | ″ |
| `suv_no_inplace_rotation` | `false` | ″ | ″ |
| `times_file` | `$(arg data_path)PCD/times.txt` | ″ | ″ |
| `traj_cov_scale` | `1.0` | ″ | ″ |
| `trigger_mode` | `self` | ″ | ″ |
| `use_gtsam` | `false` | ″ | ″ |
| `use_online_accumulation` | `true` | ″ | ″ |
| `use_raw_cloud_for_map` | `false` | ″ | ″ |
| `use_traj_cov` | `true` | ″ | ″ |
| `vehicle_model` | `suv` | `suv` | – |
| `vertex_trigger_source` | `xrio_only` | ″ | ″ |
| `xrio_edge_rot_stddev` | `0.1` | `0.1` | `0.07` |
| `xrio_edge_trans_stddev` | `0.1` | ″ | ″ |
| `yaw_hold_enabled` | `false` | `true` | `true` |
| `yaw_hold_sigma_deg` | `0.5` | ″ | ″ |
| `zaru_max_speed` | `0.3` | `0.5` | `0.5` |
| `zaru_sigma_yaw_rate` | `0.01` | `0.02` | `0.02` |

## Replay and recording commands

| Command | HeRCULES | SNAIL | Outdoors |
|---|---|---|---|
| `rosbag play` | `/opt/ros/noetic/lib/rosbag/play -s 0 -d 5 --clock --rate 1 <data_path>/data_ros1_radaronly.bag --topics /radar0 /imu_filtered __name:=player_raw` | `/opt/ros/noetic/lib/rosbag/play -s 0 -d 5 --clock --rate 1 <data_path>/data_ros1_radaronly.bag --topics /radar0 /imu_filtered __name:=player_raw` | `/opt/ros/noetic/lib/rosbag/play -s 0 -d 5 --clock --rate 1 <data_path>/data_ros1_radaronly.bag --topics /radar0 /radar1 /radar2 /imu_filtered __name:=player_raw` |
| `rosbag record` | `/opt/ros/noetic/lib/rosbag/record -O <data_path>/result.bag /radar_graph_slam/optimized_path /radar_graph_slam/aftmapped_odom /odom /rio/odom /rio/odom_drift /rio/state __name:=rosbag_recorder` | ″ | ″ |

## Node `(global)`

| Parameter | HeRCULES | SNAIL | Outdoors |
|---|---|---|---|
| `use_sim_time` | `true` | ″ | ″ |

## Node `floor_detection_nodelet`

| Parameter | HeRCULES | SNAIL | Outdoors |
|---|---|---|---|
| `floor_normal_thresh` | `15.0` | ″ | ″ |
| `floor_pts_thresh` | `30` | ″ | ″ |
| `floor_tolerance` | `0.15` | ″ | ″ |
| `height_clip_range` | `0.7` | ″ | ″ |
| `normal_filter_thresh` | `25.0` | ″ | ″ |
| `sensor_height` | `0.5` | ″ | ″ |
| `use_normal_filtering` | `true` | ″ | ″ |

## Node `ground_truth_tum_publisher`

| Parameter | HeRCULES | SNAIL | Outdoors |
|---|---|---|---|
| `frame_id` | `radar_map` | ″ | ″ |
| `publish_rate` | `1.0` | ″ | ″ |
| `topic` | `/ground_truth_path` | ″ | ″ |
| `tum_file` | `<data_path>/ground_truth.tum` | ″ | ″ |

## Node `online_radar_accumulator`

| Parameter | HeRCULES | SNAIL | Outdoors |
|---|---|---|---|
| `accumulation_window` | `2.0` | ″ | ″ |
| `azimuth_var_deg` | `1.4` | `1.4` | `1.0` |
| `dist_var` | `0.88` | `0.88` | `0.86` |
| `elevation_var_deg` | `2.3` | `2.3` | `2.0` |
| `include_covariance` | `true` | ″ | ″ |
| `min_cov_eigenvalue` | `1e-12` | ″ | ″ |
| `odom_topic_scanmatch` | `/odom` | ″ | ″ |
| `odom_topic_xrio` | `/rio/odom_drift` | ″ | ″ |
| `odometry_fusion_mode` | `xrio_only` | ″ | ″ |
| `output_topic` | `/radar/accumulated` | ″ | ″ |
| `radar_0_azimuth_var_deg` | `1.4` | `1.4` | `1.0` |
| `radar_0_dist_var` | `0.88` | `0.88` | `0.8` |
| `radar_0_elevation_var_deg` | `2.3` | `2.3` | `2.0` |
| `radar_0_pos` | `[2.64891938, 0.02998762, -1.10991602]` | `[-0.01717985, 0.00129091, 0.25430644]` | `[0.76, 1.22, 0.1275]` |
| `radar_0_rpy` | `[0.00740583, 0.01323904, 0.01721191]` | `[-0.043187, -0.091856, 0.05263]` | `[0.0, 0.0, -1.047198]` |
| `radar_1_azimuth_var_deg` | – | – | `1.0` |
| `radar_1_dist_var` | – | – | `0.8` |
| `radar_1_elevation_var_deg` | – | – | `2.0` |
| `radar_1_pos` | – | – | `[-0.76, 1.22, 0.1275]` |
| `radar_1_rpy` | – | – | `[0.0, 0.0, 1.047198]` |
| `radar_2_azimuth_var_deg` | – | – | `0.5` |
| `radar_2_dist_var` | – | – | `1.0` |
| `radar_2_elevation_var_deg` | – | – | `0.5` |
| `radar_2_pos` | – | – | `[0.0, 1.63, 0.1375]` |
| `radar_2_rpy` | – | – | `[0.0, 0.0, 0.0]` |
| `radar_topics` | `[/radar0]` | `[/radar0]` | `[/radar0, /radar1, /radar2]` |
| `raw_output_topic` | `/radar/accumulated_raw` | ″ | ″ |
| `traj_cov_scale` | `1.0` | ″ | ″ |
| `traj_cov_vertical_density` | `0.105` | `0.104` | `0.034` |
| `traj_cov_yaw_rate_sigma_deg` | `0.0644` | `0.0406` | `0.0` |
| `use_estimated_extrinsics` | `true` | ″ | ″ |
| `vehicle_imu_pos` | `[0.0, 0.0, 0.0]` | ″ | ″ |
| `vehicle_imu_rpy` | `[0.0, 0.0, 0.0]` | ″ | ″ |

## Node `pc2_to_pc_nodelet`

| Parameter | HeRCULES | SNAIL | Outdoors |
|---|---|---|---|
| `input_topic` | `/radar/accumulated` | ″ | ″ |
| `output_topic` | `/radar_converted` | ″ | ″ |

## Node `radar_format_converter`

| Parameter | HeRCULES | SNAIL | Outdoors |
|---|---|---|---|
| `fixed_noise_db` | `-1.0` | ″ | ″ |
| `noise_floor_offset` | `30.0` | ″ | ″ |
| `radar_topics` | `[/radar0]` | `[/radar0]` | `[/radar0, /radar1, /radar2]` |

## Node `radar_graph_slam_nodelet`

| Parameter | HeRCULES | SNAIL | Outdoors |
|---|---|---|---|
| `accum_distance_thresh` | `200.0` | ″ | ″ |
| `azimuth_var` | `1.4` | `1.4` | `0.7` |
| `barometer_edge_robust_kernel` | `Huber` | ″ | ″ |
| `barometer_edge_robust_kernel_size` | `1.0` | ″ | ″ |
| `barometer_edge_stddev` | `0.47` | ″ | ″ |
| `barometer_edge_type` | `1` | ″ | ″ |
| `const_stddev_q` | `0.1` | ″ | ″ |
| `const_stddev_x` | `0.5` | ″ | ″ |
| `dist_var` | `0.88` | `0.88` | `0.86` |
| `distance_thresh` | `0.7` | `0.7` | `0.4` |
| `elevation_var` | `2.3` | `2.3` | `1.0` |
| `enable_barometer` | `false` | ″ | ″ |
| `enable_gps` | `false` | ″ | ″ |
| `enable_localizability_gate` | `false` | ″ | ″ |
| `enable_loop_closure` | `true` | ″ | ″ |
| `enable_map_generation` | `false` | ″ | ″ |
| `enable_odom_check` | `true` | ″ | ″ |
| `enable_pf` | `true` | ″ | ″ |
| `enable_planar_prior` | `true` | ″ | ″ |
| `enable_preintegration` | `false` | ″ | ″ |
| `enable_sm_edge` | `true` | ″ | ″ |
| `enable_xrio_edge` | `true` | ″ | ″ |
| `fix_first_node` | `true` | ″ | ″ |
| `fix_first_node_adaptive` | `true` | ″ | ″ |
| `fix_first_node_stddev` | `10 10 10 1 1 1` | ″ | ″ |
| `full_solve_interval` | `60.0` | ″ | ″ |
| `full_solve_keyframe_interval` | `0` | ″ | ″ |
| `g2o_solver_num_iterations` | `64` | ″ | ″ |
| `g2o_solver_num_iterations_full` | `256` | ″ | ″ |
| `g2o_solver_num_iterations_full_periodic` | `30` | ″ | ″ |
| `g2o_solver_type` | `lm_var_cholmod` | ″ | ″ |
| `gps_edge_intervals` | `15` | ″ | ″ |
| `gps_edge_robust_kernel` | `Huber` | ″ | ″ |
| `gps_edge_robust_kernel_size` | `1.0` | ″ | ″ |
| `gps_edge_stddev_xy` | `5.0` | ″ | ″ |
| `gps_edge_stddev_z` | `5.0` | ″ | ″ |
| `graph_edge_log` | `''` | ″ | ″ |
| `graph_update_interval` | `0.1` | ″ | ″ |
| `gtsam_first_node_stddev_rot` | `1.0` | ″ | ″ |
| `gtsam_first_node_stddev_trans` | `1.0` | ″ | ″ |
| `gtsam_relinearize_skip` | `1` | ″ | ″ |
| `gtsam_relinearize_threshold` | `0.01` | ″ | ″ |
| `gtsam_smoother_lag` | `50.0` | ″ | ″ |
| `historyKeyframeFitnessScore` | `5` | ″ | ″ |
| `keyframe_delta_angle` | `0.2` | `0.3` | `0.2612` |
| `keyframe_delta_trans` | `0.75` | `1.0` | `1` |
| `keyframe_min_size` | `500` | ″ | ″ |
| `localizability_min_eigenvalue` | `0.02` | `0.02` | `0.2` |
| `localizability_mode` | `full` | ″ | ″ |
| `loop_candidate_radius_base` | `5` | ″ | ″ |
| `loop_candidate_radius_base_z` | `4.0` | ″ | ″ |
| `loop_closure_edge_robust_kernel` | `NONE` | ″ | ″ |
| `loop_closure_edge_robust_kernel_size` | `1.0` | ″ | ″ |
| `loop_closure_info_scale` | `0.1` | ″ | ″ |
| `loop_closure_initial_guess` | `identity_and_graph` | ″ | ″ |
| `loop_last_edge_radius_base` | `3.0` | ″ | ″ |
| `map_cloud_resolution` | `0.05` | ″ | ″ |
| `map_cloud_update_interval` | `6.0` | ″ | ″ |
| `max_baro_difference` | `2.0` | ″ | ″ |
| `max_gps_edge_stddev_xy` | `1.5` | ″ | ″ |
| `max_gps_edge_stddev_z` | `3.0` | ″ | ″ |
| `max_keyframes_per_update` | `50` | ″ | ″ |
| `max_stddev_q` | `0.1` | ″ | ″ |
| `max_stddev_x` | `0.5` | ″ | ″ |
| `max_yaw_difference` | `360` | ″ | ″ |
| `min_loop_interval_dist` | `2.0` | ″ | ″ |
| `min_stddev_q` | `0.001` | ″ | ″ |
| `min_stddev_x` | `0.005` | ″ | ″ |
| `odom_check_rot_thresh` | `0.2` | ″ | ″ |
| `odom_check_trans_thresh` | `2` | `2` | `1` |
| `odometry_drift_scale_xy` | `0.12` | ″ | ″ |
| `odometry_drift_scale_z` | `1.0` | ″ | ″ |
| `odometry_drift_xy` | `0.1` | ″ | ″ |
| `odometry_drift_z` | `0.2` | ″ | ″ |
| `odometry_edge_fusion` | `independent` | ″ | ″ |
| `odometry_edge_robust_kernel` | `NONE` | ″ | ″ |
| `odometry_edge_robust_kernel_size` | `1.0` | ″ | ″ |
| `pairwise_check_rot_thresh` | `0.2` | ″ | ″ |
| `pairwise_check_trans_thresh` | `1.5` | ″ | ″ |
| `planar_prior_robust_kernel` | – | `Huber` | – |
| `planar_prior_robust_kernel_size` | – | `1.0` | – |
| `planar_prior_z_stddev` | `0.01` | ″ | ″ |
| `publish_tf` | `true` | ″ | ″ |
| `raw_cloud_topic` | `/radar/accumulated_raw` | ″ | ″ |
| `reg_correspondence_randomness` | `20` | ″ | ″ |
| `reg_max_correspondence_distance` | `2.0` | ″ | ″ |
| `reg_max_optimizer_iterations` | `20` | ″ | ″ |
| `reg_maximum_iterations` | `64` | ″ | ″ |
| `reg_nn_search_method` | `DIRECT7` | ″ | ″ |
| `reg_num_threads` | `3` | ″ | ″ |
| `reg_resolution` | `1.0` | ″ | ″ |
| `reg_transformation_epsilon` | `0.1` | ″ | ″ |
| `reg_use_reciprocal_correspondences` | `false` | ″ | ″ |
| `registration_method` | `FAST_APDGICP` | ″ | ″ |
| `sc_azimuth_range` | `135` | ″ | ″ |
| `sc_dist_thresh` | `0.25` | ″ | ″ |
| `sc_lidar_height` | `1.2` | ″ | ″ |
| `sc_max_radius` | `40.0` | ″ | ″ |
| `sc_num_ring` | `20` | ″ | ″ |
| `sc_num_sector` | `60` | ″ | ″ |
| `sc_occupancy_weight` | `1000.0` | ″ | ″ |
| `show_sphere` | `true` | `true` | `false` |
| `sliding_window_include_loop_edges` | `true` | ″ | ″ |
| `sliding_window_size` | `400` | ″ | ″ |
| `sm_edge_max_stddev_q` | `1.0` | ″ | ″ |
| `sm_edge_max_stddev_x` | `5.0` | ″ | ″ |
| `sm_edge_max_stddev_z` | `2.0` | ″ | ″ |
| `use_const_inf_matrix` | `false` | ″ | ″ |
| `use_egovel_preinteg_trans` | `false` | ″ | ″ |
| `use_external_trigger` | `true` | ″ | ″ |
| `use_gtsam` | `false` | ″ | ″ |
| `use_raw_cloud_for_map` | `false` | ″ | ″ |
| `use_sliding_window` | `true` | ″ | ″ |
| `var_gain_a` | `20.0` | ″ | ″ |
| `xrio_edge_horizontal_density` | `0.0363` | `0.0088` | `0.0181` |
| `xrio_edge_robust_kernel` | `Huber` | ″ | ″ |
| `xrio_edge_robust_kernel_size` | `1.0` | ″ | ″ |
| `xrio_edge_rot_stddev` | `0.1` | `0.1` | `0.07` |
| `xrio_edge_trans_stddev` | `0.1` | ″ | ″ |
| `xrio_edge_vertical_density` | `0.0774` | `0.0837` | `0.0315` |
| `xrio_odom_topic` | `/rio/odom` | ″ | ″ |
| `xrio_only_vertex_trigger` | `true` | ″ | ″ |
| `xrio_vertex_trigger` | `true` | ″ | ″ |

Inert in this configuration: `distance_thresh` is read only when `enable_pf` is false; `enable_pf` is true on all three platforms.

## Node `radar_preprocessing_nodelet`

| Parameter | HeRCULES | SNAIL | Outdoors |
|---|---|---|---|
| `bilateral_sigma_r` | `0.03` | ″ | ″ |
| `bilateral_sigma_s` | `5` | ″ | ″ |
| `cov_aware_downsample` | `true` | ″ | ″ |
| `distance_far_thresh` | `100.0` | ″ | ″ |
| `distance_near_thresh` | `2` | ″ | ″ |
| `downsample_method` | `VOXELGRID` | ″ | ″ |
| `downsample_resolution` | `0.1` | ″ | ″ |
| `enable_dynamic_object_removal` | `false` | ″ | ″ |
| `outlier_removal_method` | `RADIUS` | ″ | ″ |
| `power_threshold` | `0.0` | ″ | ″ |
| `radius_min_neighbors` | `1` | ″ | ″ |
| `radius_radius` | `0.5` | ″ | ″ |
| `statistical_mean_k` | `30` | ″ | ″ |
| `statistical_stddev` | `1.2` | ″ | ″ |
| `use_distance_filter` | `true` | ″ | ″ |
| `z_high_thresh` | `100.0` | ″ | ″ |
| `z_low_thresh` | `-100.0` | ″ | ″ |

## Node `radar_slam`

| Parameter | HeRCULES | SNAIL | Outdoors |
|---|---|---|---|
| `baselinkFrame` | `radar_base_link` | ″ | ″ |
| `extrinsicRPY` | `[0.999735807578, -0.0215215701795, -0.0081643477385, -0.02148120581797, -0.9997581134183, 0.00502853428037, -0.00826995351904, -0.0048509797951, -0.99995400578406]` | ″ | ″ |
| `extrinsicRot` | `[0.999735807578, -0.0215215701795, -0.0081643477385, -0.02148120581797, -0.9997581134183, 0.00502853428037, -0.00826995351904, -0.0048509797951, -0.99995400578406]` | ″ | ″ |
| `extrinsicTrans` | `[-0.3176955976234, -0.13761019052125, 0.05898352725152]` | ″ | ″ |
| `gpsTopic` | `/ublox/fix` | ″ | ″ |
| `imuAccBiasN` | `0.00011782392708033614` | ″ | ″ |
| `imuAccNoise` | `0.0022281160035059417` | ″ | ″ |
| `imuGravity` | `9.80511` | ″ | ″ |
| `imuGyrBiasN` | `2.616129872371749e-06` | ″ | ″ |
| `imuGyrNoise` | `0.00011667951042710442` | ″ | ″ |
| `imuRPYWeight` | `0.01` | ″ | ″ |
| `imuTopic` | `/rio/imu_xrio` | ″ | ″ |
| `lidarFrame` | `''` | ″ | ″ |
| `mapFrame` | `radar_map` | ″ | ″ |
| `odomTopic` | `/odom` | ″ | ″ |
| `odometryFrame` | `radar_odom` | ″ | ″ |
| `pointCloudTopic` | `/radar_converted` | ″ | ″ |
| `savePCD` | `true` | ″ | ″ |
| `savePCDDirectory` | `<data_path>/PCD_Radar/` | ″ | ″ |

## Node `rio`

| Parameter | HeRCULES | SNAIL | Outdoors |
|---|---|---|---|
| `N_ransac_points` | `3` | ″ | ″ |
| `allowed_outlier_percentage` | `0.25` | ″ | ″ |
| `altimeter_update` | `false` | ″ | ″ |
| `azimuth_thresh_deg` | `150.0` | `360.0` | `150.0` |
| `b_0_a_x` | `0` | ″ | ″ |
| `b_0_a_y` | `0` | ″ | ″ |
| `b_0_a_z` | `0` | ″ | ″ |
| `b_0_alt` | `0` | ″ | ″ |
| `b_0_w_x_deg` | `0` | ″ | ″ |
| `b_0_w_y_deg` | `0` | ″ | ″ |
| `b_0_w_z_deg` | `0.0` | ″ | ″ |
| `calib_gyro` | `true` | ″ | ″ |
| `drift_cov_carry_bias` | `true` | ″ | ″ |
| `drift_noise_psd_w_deg` | `[0.174, 0.158, 0.079]` | `[0.092, 0.118, 0.053]` | `[0.197, 0.206, 0.204]` |
| `elevation_thresh_deg` | `45` | ″ | ″ |
| `estimate_extrinsics` | `true` | ″ | ″ |
| `estimated_extrinsics_error_att` | `false` | ″ | ″ |
| `filter_max_z` | `5.0` | `100.0` | `5.0` |
| `filter_min_z` | `-5.0` | `-100.0` | `-5.0` |
| `frame_id` | `odom` | ″ | ″ |
| `g_n` | `9.81` | ″ | ″ |
| `imu_filter/cutoff_hz` | `10.0` | `15.0` | `15.0` |
| `imu_filter/enabled` | `false` | `true` | `true` |
| `imu_filter/filter_gyro` | `false` | `true` | `true` |
| `imu_filter/imu_rate_hz` | `100.0` | ″ | ″ |
| `inlier_thresh` | `0.15` | ″ | ″ |
| `log_nis` | `false` | ″ | ″ |
| `max_dist` | `100` | ″ | ″ |
| `max_r_cond` | `10000.0` | `1000.0` | `1000.0` |
| `max_sigma_x` | `0.25` | ″ | ″ |
| `max_sigma_y` | `0.25` | ″ | ″ |
| `max_sigma_z` | `0.25` | ″ | ″ |
| `max_v_r_norm` | `30.0` | ″ | ″ |
| `min_db` | `3` | ″ | ″ |
| `min_dist` | `0.5` | ″ | ″ |
| `min_inlier_points` | `8` | ″ | ″ |
| `min_speed_odr` | `4.0` | ″ | ″ |
| `model_noise_offset_deg` | `2.0` | ″ | ″ |
| `model_noise_scale_deg` | `10.0` | ″ | ″ |
| `n_radar` | `1` | `1` | `3` |
| `nhc/enabled` | `false` | ″ | ″ |
| `nhc/rate_divider` | `20` | `5` | `5` |
| `nhc/sigma_lateral` | `0.1` | `0.2` | `0.2` |
| `nhc/sigma_vertical` | `0.5` | `3.0` | `3.0` |
| `nhc/suv_no_inplace_rotation` | `false` | ″ | ″ |
| `nhc/yaw_hold_enabled` | – | `true` | `true` |
| `nhc/yaw_hold_sigma_deg` | – | `0.5` | `0.5` |
| `nhc/zaru_max_speed` | `0.3` | `0.5` | `0.5` |
| `nhc/zaru_sigma_yaw_rate` | `0.01` | `0.02` | `0.02` |
| `noise_psd_a` | `0.03` | ″ | ″ |
| `noise_psd_b_a` | `1e-05` | ″ | ″ |
| `noise_psd_b_alt` | `1e-05` | ″ | ″ |
| `noise_psd_b_w_deg` | `5e-06` | ″ | ″ |
| `noise_psd_w_deg` | `0.2` | ″ | ″ |
| `outlier_percentil_radar` | `0.05` | ″ | ″ |
| `outlier_percentil_radar_yaw` | `0.05` | `0.05` | `0.5` |
| `outlier_prob` | `0.5` | ″ | ″ |
| `p_0_x` | `0` | ″ | ″ |
| `p_0_y` | `0` | ″ | ″ |
| `p_0_z` | `0` | ″ | ″ |
| `pose_path_publisher_rate` | `5` | ″ | ″ |
| `publisher_rate` | `30` | ″ | ″ |
| `radar_0/l_b_r_x` | `2.64891938` | `-0.01717985` | `0.76` |
| `radar_0/l_b_r_y` | `0.02998762` | `0.00129091` | `1.22` |
| `radar_0/l_b_r_z` | `-1.10991602` | `0.25430644` | `0.1275` |
| `radar_0/q_b_r_w` | `0.999934416` | `0.998392916` | `0.866074787` |
| `radar_0/q_b_r_x` | `0.003645722` | `-0.02035392` | `0.0` |
| `radar_0/q_b_r_y` | `0.006651048` | `-0.046452874` | `0.0` |
| `radar_0/q_b_r_z` | `0.008581093` | `0.02528704` | `-0.499914455` |
| `radar_0/radar_frame_ms` | `50.0` | `50.0` | `18.5` |
| `radar_0/radar_rate` | `20` | ″ | ″ |
| `radar_0/topic_baro_altimeter` | `''` | `''` | `/sensor_platform/baro` |
| `radar_0/topic_imu` | `/imu_filtered` | ″ | ″ |
| `radar_0/topic_radar_scan` | `/radar0/scan` | ″ | ″ |
| `radar_0/topic_radar_trigger` | `/radar0/trigger` | ″ | ″ |
| `radar_1/l_b_r_x` | – | – | `-0.76` |
| `radar_1/l_b_r_y` | – | – | `1.22` |
| `radar_1/l_b_r_z` | – | – | `0.1275` |
| `radar_1/q_b_r_w` | – | – | `0.866074787` |
| `radar_1/q_b_r_x` | – | – | `0.0` |
| `radar_1/q_b_r_y` | – | – | `0.0` |
| `radar_1/q_b_r_z` | – | – | `0.499914455` |
| `radar_1/radar_frame_ms` | – | – | `18.5` |
| `radar_1/radar_rate` | – | – | `20` |
| `radar_1/topic_baro_altimeter` | – | – | `/sensor_platform/baro` |
| `radar_1/topic_imu` | – | – | `/imu_filtered` |
| `radar_1/topic_radar_scan` | – | – | `/radar1/scan` |
| `radar_1/topic_radar_trigger` | – | – | `/radar1/trigger` |
| `radar_2/l_b_r_x` | – | – | `0.0` |
| `radar_2/l_b_r_y` | – | – | `1.63` |
| `radar_2/l_b_r_z` | – | – | `0.1375` |
| `radar_2/q_b_r_w` | – | – | `1.0` |
| `radar_2/q_b_r_x` | – | – | `0.0` |
| `radar_2/q_b_r_y` | – | – | `0.0` |
| `radar_2/q_b_r_z` | – | – | `0.0` |
| `radar_2/radar_frame_ms` | – | – | `18.5` |
| `radar_2/radar_rate` | – | – | `20` |
| `radar_2/topic_baro_altimeter` | – | – | `/sensor_platform/baro` |
| `radar_2/topic_imu` | – | – | `/imu_filtered` |
| `radar_2/topic_radar_scan` | – | – | `/radar2/scan` |
| `radar_2/topic_radar_trigger` | – | – | `/radar2/trigger` |
| `radar_correct_yaw` | `false` | ″ | ″ |
| `radar_frame_ms` | `50.0` | `50.0` | – |
| `radar_rate` | `20.0` | `20.0` | – |
| `radar_update` | `true` | ″ | ″ |
| `radar_velocity_correction_factor` | `1.0` | ″ | ″ |
| `radar_yaw_update` | `false` | ″ | ″ |
| `recovery_correct_attitude` | `false` | ″ | ″ |
| `republish_ground_truth` | `true` | ″ | ″ |
| `sigma_altimeter` | `5.0` | ″ | ″ |
| `sigma_b_a` | `0.1` | ″ | ″ |
| `sigma_b_alt` | `0` | ″ | ″ |
| `sigma_b_w_deg` | `0.0003` | ″ | ″ |
| `sigma_eul_b_r_pitch_deg` | `0.15` | ″ | ″ |
| `sigma_eul_b_r_roll_deg` | `0.15` | ″ | ″ |
| `sigma_eul_b_r_yaw_deg` | `0.15` | ″ | ″ |
| `sigma_l_b_r_x` | `0.0151` | ″ | ″ |
| `sigma_l_b_r_y` | `0.0151` | ″ | ″ |
| `sigma_l_b_r_z` | `0.0151` | ″ | ″ |
| `sigma_offset_radar_x` | `0.05` | ″ | ″ |
| `sigma_offset_radar_y` | `0.05` | ″ | ″ |
| `sigma_offset_radar_z` | `0.05` | ″ | ″ |
| `sigma_p` | `0` | ″ | ″ |
| `sigma_radar_yaw_deg` | `3` | ″ | ″ |
| `sigma_roll_pitch_deg` | `2` | ″ | ″ |
| `sigma_v` | `0` | ″ | ″ |
| `sigma_v_r` | `0.125` | ″ | ″ |
| `sigma_yaw_deg` | `0` | ″ | ″ |
| `sigma_zero_velocity_x` | `0.025` | ″ | ″ |
| `sigma_zero_velocity_y` | `0.025` | ″ | ″ |
| `sigma_zero_velocity_z` | `0.025` | ″ | ″ |
| `sim_mode` | `false` | ″ | ″ |
| `sm_yaw_aiding/enabled` | `false` | ″ | ″ |
| `sm_yaw_aiding/min_speed` | `0.0` | `1.0` | `1.0` |
| `sm_yaw_aiding/sigma_deg` | `1.0` | ″ | ″ |
| `sm_yaw_aiding/topic` | `/odom` | ″ | ″ |
| `success_prob` | `0.99999` | ″ | ″ |
| `thresh_median_zero_velocity` | `0.05` | ″ | ″ |
| `topic_baro_altimeter` | `''` | ″ | ″ |
| `topic_ground_truth_pose` | `/ground_truth/pose` | ″ | ″ |
| `topic_ground_truth_twist` | `/ground_truth/twist` | ″ | ″ |
| `topic_ground_truth_twist_body` | `/ground_truth/twist_body` | ″ | ″ |
| `topic_imu` | `/imu_filtered` | ″ | ″ |
| `topic_radar_scan` | `/radar/scan` | ″ | ″ |
| `topic_radar_trigger` | `/radar/trigger` | ″ | ″ |
| `use_cholesky_instead_of_bdcsvd` | `true` | ″ | ″ |
| `use_diagonal_noise` | `false` | ″ | ″ |
| `use_odr` | `true` | ″ | ″ |
| `use_ransac` | `true` | ″ | ″ |
| `use_reduced_radar_clone` | `false` | ″ | ″ |
| `use_w` | `true` | ″ | ″ |
| `v_0_x` | `0` | ″ | ″ |
| `v_0_y` | `0` | ″ | ″ |
| `v_0_z` | `0` | ″ | ″ |
| `yaw_0_deg` | `0` | ″ | ″ |
| `yaw_aiding_N_gaussian` | `21` | ″ | ″ |
| `yaw_aiding_N_init` | `300` | ″ | ″ |
| `yaw_aiding_ele_thresh_deg` | `10` | ″ | ″ |
| `yaw_aiding_gaussian_sigma` | `3` | ″ | ″ |
| `yaw_aiding_init_inlier_thresh_deg` | `2.0` | ″ | ″ |
| `yaw_aiding_max_dist` | `3` | ″ | ″ |
| `yaw_aiding_min_N_peak` | `60` | ″ | ″ |
| `yaw_aiding_min_dist` | `0.25` | ″ | ″ |
| `yaw_aiding_min_snr_detection` | `5` | ″ | ″ |
| `yaw_aiding_min_v_xy` | `0.25` | ″ | ″ |
| `yaw_aiding_yaw_inlier_thresh_deg` | `50.0` | ″ | ″ |

## Node `save_xrio_extrinsics`

| Parameter | HeRCULES | SNAIL | Outdoors |
|---|---|---|---|
| `output_dir` | `<data_path>/` | ″ | ″ |

## Node `scan_matching_odometry_nodelet`

| Parameter | HeRCULES | SNAIL | Outdoors |
|---|---|---|---|
| `azimuth_var` | `1.4` | `1.4` | `0.7` |
| `dist_var` | `0.88` | `0.88` | `0.86` |
| `downsample_method` | `NONE` | ″ | ″ |
| `downsample_resolution` | `0.1` | ″ | ″ |
| `elevation_var` | `2.3` | `2.3` | `1.0` |
| `enable_imu_fusion` | `false` | ″ | ″ |
| `enable_imu_thresholding` | `false` | ″ | ″ |
| `enable_localizability_info` | `true` | ″ | ″ |
| `enable_scan_to_map` | `false` | ″ | ″ |
| `enable_transform_thresholding` | `false` | ″ | ″ |
| `enable_xrio_thresholding` | `true` | ″ | ″ |
| `imu_fusion_ratio` | `0.1` | ″ | ″ |
| `keyframe_delta_angle` | `0.2` | `0.3` | `0.2` |
| `keyframe_delta_trans` | `0.75` | `1.0` | `1.0` |
| `keyframe_min_size` | `100` | ″ | ″ |
| `localizability_mode` | `full` | ″ | ″ |
| `localizability_noise_sigma` | `0.1` | ″ | ″ |
| `max_acceptable_angle` | `3` | ″ | ″ |
| `max_acceptable_trans` | `0.3` | ″ | ″ |
| `max_diff_angle` | `0.8` | ″ | ″ |
| `max_diff_trans` | `0.3` | ″ | ″ |
| `max_egovel_cum` | `1` | ″ | ″ |
| `max_submap_frames` | `5` | ″ | ″ |
| `max_xrio_diff_angle` | `0.05` | ″ | ″ |
| `max_xrio_diff_trans` | `0.2` | ″ | ″ |
| `min_scan_to_map_keyframes` | `100` | ″ | ″ |
| `publish_tf` | `true` | ″ | ″ |
| `reg_correspondence_randomness` | `20` | ″ | ″ |
| `reg_max_correspondence_distance` | `2.0` | ″ | ″ |
| `reg_max_optimizer_iterations` | `20` | ″ | ″ |
| `reg_maximum_iterations` | `64` | ″ | ″ |
| `reg_nn_search_method` | `DIRECT7` | ″ | ″ |
| `reg_num_threads` | `3` | ″ | ″ |
| `reg_physical_surface_cov` | `false` | ″ | ″ |
| `reg_resolution` | `1.0` | ″ | ″ |
| `reg_surface_cov_scale` | `1.0` | ″ | ″ |
| `reg_transformation_epsilon` | `0.1` | ″ | ″ |
| `reg_use_reciprocal_correspondences` | `false` | ″ | ″ |
| `registration_method` | `FAST_APDGICP` | ″ | ″ |
| `sm_fitness_cov_scale` | `0.0023` | `0.0016` | `0.0052` |
| `sm_registration_log` | `''` | ″ | ″ |
| `use_ego_vel` | `false` | ″ | ″ |
| `use_external_trigger` | `false` | ″ | ″ |
| `use_traj_cov` | `true` | ″ | ″ |
| `xrio_odom_topic` | `/rio/odom` | ″ | ″ |

## Used only by the ablation modes `localizability_mode` iso / diag

| Parameter | HeRCULES | SNAIL | Outdoors |
|---|---|---|---|
| `localizability_reg (scan_matching_odometry_nodelet)` | `0.0001` | `0.0001` | `0.001` |
| `localizability_strength (scan_matching_odometry_nodelet)` | `1.0` | ″ | ″ |
| `d_ref (code constant kSmDref, src/4DRadarSLAM/include/radar_graph_slam/edge_covariance.hpp)` | `10.0` | ″ | ″ |

## Code constants and defaults not set by the launch files

| Constant | Value | Meaning | File |
|---|---|---|---|
| `kSmSingularTol` | `6.0 * std::numeric_limits<double>::epsilon()` | full mode: H/M counts as singular when lambda_min <= this * lambda_max | `src/4DRadarSLAM/include/radar_graph_slam/edge_covariance.hpp` |
| `kSmFullEps` | `1e-6` | full mode: eigenvalue floor applied only to a singular H/M | `src/4DRadarSLAM/include/radar_graph_slam/edge_covariance.hpp` |
| `kSmFitnessGuard` | `1e-10` | lower bound on the registration fitness [m^2] | `src/4DRadarSLAM/include/radar_graph_slam/edge_covariance.hpp` |
| `localizability voxel` | `1.0` | leaf size of the voxel centroids the localizability matrix is built from [m] | `src/4DRadarSLAM/apps/scan_matching_odometry_nodelet.cpp` |
| `localizability_k_neighbors` | `20` | rosparam not set by the launch files (code default): neighbouring centroids of each normal | `src/4DRadarSLAM/apps/scan_matching_odometry_nodelet.cpp` |
| `r_ref` | `400.0` | reference range of the range standard deviation dist_var [m] | `src/radar_accumulator/src/online_radar_accumulator_nodelet.cpp` |
| `kInputSyncQueue` | `1000` | messages per input held by the input synchronizers | `src/4DRadarSLAM/include/radar_graph_slam/sync_drop_counter.hpp` |
| `kXrioKeepMargin` | `1.0` | x_rio samples kept before the previous keyframe of the next x_rio edge [s] | `src/4DRadarSLAM/apps/radar_graph_slam_nodelet.cpp` |
