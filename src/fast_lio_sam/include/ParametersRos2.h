#pragma once
#include "frontend/FastlioOdometry.hpp"
#include "backend/backend/Backend.h"
#include "MapDirectory.h"
#include <rclcpp/rclcpp.hpp>

inline void load_ros_parameters(rclcpp::Node::SharedPtr &node, bool &path_en, bool &scan_pub_en, bool &dense_pub_en,
                                std::string &lidar_topic, std::string &imu_topic,
                                std::string &map_frame, std::string &body_frame, std::string &lidar_frame)
{
    node->declare_parameter("path_en", false);
    node->declare_parameter("scan_publish_en", false);
    node->declare_parameter("dense_publish_en", false);

    node->get_parameter("path_en", path_en);
    node->get_parameter("scan_publish_en", scan_pub_en);
    node->get_parameter("dense_publish_en", dense_pub_en);

    node->declare_parameter("lidar_topic", "/livox/lidar");
    node->declare_parameter("imu_topic", "/livox/imu");
    node->declare_parameter("map_frame", "camera_init");
    node->declare_parameter("body_frame", "body");
    node->declare_parameter("lidar_frame", "lidar");

    node->get_parameter("lidar_topic", lidar_topic);
    node->get_parameter("imu_topic", imu_topic);
    node->get_parameter("map_frame", map_frame);
    node->get_parameter("body_frame", body_frame);
    node->get_parameter("lidar_frame", lidar_frame);
}

inline void load_parameters(rclcpp::Node::SharedPtr &node, FastlioOdometry &frontend, Backend &backend, bool &save_globalmap_en)
{
    if (node->declare_parameter("lidar_type", 1) != 1)
        throw std::invalid_argument("MID360 input must use interfaces/msg/CustomMsg");

    double blind, detect_range;
    vector<double> extrinT;
    vector<double> extrinR;
    V3D extrinT_eigen;
    M3D extrinR_eigen;
    double gyr_cov, acc_cov, b_gyr_cov, b_acc_cov;

    node->declare_parameter("keyframe_add_dist_threshold", 1.f);
    node->declare_parameter("keyframe_add_angle_threshold", 0.2f);
    node->declare_parameter("recontruct_kdtree", true);
    node->declare_parameter("ikdtree_reconstruct_keyframe_num", 10);
    node->declare_parameter("ikdtree_reconstruct_downsamp_size", 0.1f);
    node->declare_parameter("loop_closure_enable_flag", false);
    node->declare_parameter("loop_closure_interval", 1000);
    node->declare_parameter("loop_keyframe_num_thld", 50);
    node->declare_parameter("loop_closure_search_radius", 10.f);
    node->declare_parameter("loop_closure_keyframe_interval", 30);
    node->declare_parameter("keyframe_search_num", 20);
    node->declare_parameter("loop_closure_fitness_use_adaptability", false);
    node->declare_parameter("loop_closure_fitness_score_thld_min", 0.1);
    node->declare_parameter("loop_closure_fitness_score_thld_max", 0.3);
    node->declare_parameter("icp_downsamp_size", 0.1);
    node->declare_parameter("odom_loop_vaild_period", vector<double>());
    node->declare_parameter("scancontext_loop_vaild_period", vector<double>());
    node->declare_parameter("gyr_cov", 0.1);
    node->declare_parameter("acc_cov", 0.1);
    node->declare_parameter("b_gyr_cov", 0.0001);
    node->declare_parameter("b_acc_cov", 0.0001);
    node->declare_parameter("blind", 0.01);
    node->declare_parameter("det_range", 300.);
    node->declare_parameter("save_globalmap_en", true);
    node->declare_parameter("save_keyframe_en", true);
    node->declare_parameter("save_keyframe_descriptor_en", true);
    node->declare_parameter("save_resolution", 0.1f);
    node->declare_parameter("map_path", "");
    node->declare_parameter("map_name", "");
    node->declare_parameter("lidar_height", 2.0);
    node->declare_parameter("sc_dist_thres", 0.5);

    node->get_parameter("keyframe_add_dist_threshold", backend.backend->keyframe_add_dist_threshold);
    node->get_parameter("keyframe_add_angle_threshold", backend.backend->keyframe_add_angle_threshold);
    node->get_parameter("recontruct_kdtree", backend.backend->recontruct_kdtree);
    node->get_parameter("ikdtree_reconstruct_keyframe_num", backend.backend->ikdtree_reconstruct_keyframe_num);
    node->get_parameter("ikdtree_reconstruct_downsamp_size", backend.backend->ikdtree_reconstruct_downsamp_size);

    node->get_parameter("loop_closure_enable_flag", backend.loop_closure_enable_flag);
    node->get_parameter("loop_closure_interval", backend.loop_closure_interval);
    node->get_parameter("loop_keyframe_num_thld", backend.loopClosure->loop_keyframe_num_thld);
    node->get_parameter("loop_closure_search_radius", backend.loopClosure->loop_closure_search_radius);
    node->get_parameter("loop_closure_keyframe_interval", backend.loopClosure->loop_closure_keyframe_interval);
    node->get_parameter("keyframe_search_num", backend.loopClosure->keyframe_search_num);
    node->get_parameter("loop_closure_fitness_use_adaptability", backend.loopClosure->loop_closure_fitness_use_adaptability);
    node->get_parameter("loop_closure_fitness_score_thld_min", backend.loopClosure->loop_closure_fitness_score_thld_min);
    node->get_parameter("loop_closure_fitness_score_thld_max", backend.loopClosure->loop_closure_fitness_score_thld_max);
    node->get_parameter("icp_downsamp_size", backend.loopClosure->icp_downsamp_size);
    node->get_parameter("odom_loop_vaild_period", backend.loopClosure->loop_vaild_period["odom"]);
    node->get_parameter("scancontext_loop_vaild_period", backend.loopClosure->loop_vaild_period["scancontext"]);

    node->get_parameter("gyr_cov", gyr_cov);
    node->get_parameter("acc_cov", acc_cov);
    node->get_parameter("b_gyr_cov", b_gyr_cov);
    node->get_parameter("b_acc_cov", b_acc_cov);
    node->get_parameter("blind", blind);
    node->get_parameter("det_range", detect_range);
    node->get_parameter("save_globalmap_en", save_globalmap_en);
    node->get_parameter("save_keyframe_en", backend.save_keyframe_en);
    node->get_parameter("save_keyframe_descriptor_en", backend.save_keyframe_descriptor_en);
    node->get_parameter("save_resolution", backend.save_resolution);
    node->get_parameter("map_path", backend.map_path);
    if (backend.map_path.empty())
        backend.map_path = PCD_FILE_DIR("");
    const auto map_name = node->get_parameter("map_name").as_string();
    backend.map_path = mapping_maps::create_session(backend.map_path, map_name);
    backend.globalmap_path = backend.map_path + "/globalmap.pcd";
    backend.trajectory_path = backend.map_path + "/trajectory.pcd";
    backend.keyframe_path = backend.map_path + "/keyframe/";
    backend.scd_path = backend.map_path + "/scancontext/";
    RCLCPP_INFO(node->get_logger(), "Mapping output directory: %s", backend.map_path.c_str());
    RCLCPP_INFO(node->get_logger(), "For localization use map_name:=%s",
                std::filesystem::path(backend.map_path).filename().c_str());

    node->get_parameter("lidar_height", backend.loopClosure->sc_manager->LIDAR_HEIGHT);
    node->get_parameter("sc_dist_thres", backend.loopClosure->sc_manager->SC_DIST_THRES);

    frontend.lidar->blind = blind;
    frontend.imu->set_imu_cov(process_noise_cov(gyr_cov, acc_cov, b_gyr_cov, b_acc_cov));

    vector<double> gravity_init, eular_init;
    node->declare_parameter("timedelay_lidar2imu", 0.f);
    node->declare_parameter("gravity_align", true);
    node->declare_parameter("gravity_init", vector<double>());
    node->declare_parameter("eular_init", vector<double>());
    node->get_parameter("timedelay_lidar2imu", frontend.timedelay_lidar2imu);
    node->get_parameter("gravity_align", frontend.gravity_align);
    node->get_parameter("gravity_init", gravity_init);
    node->get_parameter("eular_init", eular_init);
    frontend.preset_gravity << VEC_FROM_ARRAY(gravity_init);
    V3D rpy_init;
    rpy_init << VEC_FROM_ARRAY(eular_init);
    rpy_init *= M_PI / 180;
    frontend.imu_init_rot = EigenMath::RPY2Quaternion(rpy_init);

    node->declare_parameter("max_iteration", 4);
    node->declare_parameter("surf_frame_ds_res", 0.5);
    node->declare_parameter("point_skip_num", 2);
    node->declare_parameter("space_down_sample", true);
    node->declare_parameter("ikdtree_resolution", 0.5);
    node->declare_parameter("lidar_model_search_range", 5.);
    node->declare_parameter("lidar_meas_cov", 0.001);
    node->declare_parameter("cube_side_length", 200.);
    node->declare_parameter("extrinsic_est_en", true);
    node->declare_parameter("runtime_log_enable", 0);
    node->get_parameter("max_iteration", frontend.num_max_iterations);
    node->get_parameter("surf_frame_ds_res", frontend.surf_frame_ds_res);
    node->get_parameter("point_skip_num", frontend.point_skip_num);
    node->get_parameter("space_down_sample", frontend.space_down_sample);
    node->get_parameter("ikdtree_resolution", frontend.ikdtree_resolution);
    node->get_parameter("lidar_model_search_range", frontend.lidar_model_search_range);
    node->get_parameter("lidar_meas_cov", frontend.lidar_meas_cov);
    node->get_parameter("cube_side_length", frontend.cube_len);
    node->get_parameter("extrinsic_est_en", frontend.extrinsic_est_en);
    node->get_parameter("runtime_log_enable", frontend.loger.runtime_log);

    node->declare_parameter("extrinsic_T", vector<double>());
    node->declare_parameter("extrinsic_R", vector<double>());
    node->get_parameter("extrinsic_T", extrinT);
    node->get_parameter("extrinsic_R", extrinR);
    extrinT_eigen << VEC_FROM_ARRAY(extrinT);
    extrinR_eigen << MAT_FROM_ARRAY(extrinR);
    frontend.set_extrinsic(extrinT_eigen, extrinR_eigen);
    frontend.init_estimator();

    node->declare_parameter("lio_ground_constraint_enable", false);
    node->declare_parameter("lio_ground_constraint_angle", 5.f);
    node->declare_parameter("gtsam_ground_constraint_enable", false);
    node->declare_parameter("update_height", true);
    node->declare_parameter("add_height_factor_threshold", 0.1);
    node->declare_parameter("loop_closure_height_thld", 20.f);
    node->get_parameter("lio_ground_constraint_enable", frontend.ground_constraint_enable);
    node->get_parameter("lio_ground_constraint_angle", frontend.ground_constraint_angle);
    node->get_parameter("gtsam_ground_constraint_enable", backend.backend->z_axis_constraint_enable);
    node->get_parameter("update_height", backend.backend->update_height);
    node->get_parameter("add_height_factor_threshold", backend.backend->add_height_factor_threshold);
    node->get_parameter("loop_closure_height_thld", backend.loopClosure->loop_closure_height_thld);
    backend.init_system_mode();
}

inline void load_pgm_parameters(rclcpp::Node::SharedPtr &node, bool &save_pgm, double &pgm_resolution, float &min_z, float &max_z)
{
    node->declare_parameter("save_pgm", false);
    node->declare_parameter("pgm_resolution", 0.05);
    node->declare_parameter("min_z", -1.5f);
    node->declare_parameter("max_z", 0.1f);

    node->get_parameter("save_pgm", save_pgm);
    node->get_parameter("pgm_resolution", pgm_resolution);
    node->get_parameter("min_z", min_z);
    node->get_parameter("max_z", max_z);
}
