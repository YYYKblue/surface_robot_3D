#pragma once
#include <omp.h>
#include <math.h>
#include <thread>
#include <atomic>
#include <mutex>
#include "backend/Header.h"
#include "FactorGraphOptimization.h"
#include "LoopClosure.h"
#include "../utility/Pcd2Pgm.h"

class Backend
{
public:
    Backend();

    ~Backend();

    void stop_threads();

    void init_system_mode();

    void run(PointXYZIRPYT &this_pose6d, PointCloudType::Ptr &feats_undistort, PointCloudType::Ptr &submap_fix);

    void save_globalmap();

    void save_pgm(const double &pgm_resolution = 0.05, const float &min_z = -1.5, const float &max_z = 0.1);

    void save_trajectory();

    PointCloudType::Ptr get_submap_visual(float globalMapVisualizationSearchRadius, float globalMapVisualizationPoseDensity, float globalMapVisualizationLeafSize, bool showOptimizedPose = true);

private:
    void load_keyframe(const std::string &keyframe_path, PointCloudType::Ptr keyframe_pc,
                       int keyframe_cnt, int num_digits = 6);

    void save_keyframe(PointCloudType::Ptr &cloud, int keyframe_cnt, int num_digits = 6);

    void loopClosureThread();

public:
    bool loop_closure_enable_flag = false;

    /*** module ***/
    shared_ptr<FactorGraphOptimization> backend;
    shared_ptr<LoopClosure> loopClosure;

    int loop_closure_interval = 300;
    std::thread loopthread;
    std::atomic<bool> stop_requested{false};
    LoopConstraint loop_constraint;

    /*** keyframe config ***/
    bool save_keyframe_en = false;
    bool save_keyframe_descriptor_en = false;
    shared_ptr<deque<PointCloudType::Ptr>> keyframe_scan;

    /*** trajectory by lidar pose in camera_init frame(imu pose + extrinsic) ***/
    pcl::PointCloud<PointXYZIRPYT>::Ptr keyframe_pose6d_unoptimized;
    pcl::PointCloud<PointXYZIRPYT>::Ptr keyframe_pose6d_optimized;

    /*** global map maintain ***/
    float save_resolution;
    string map_path;
    string globalmap_path = PCD_FILE_DIR("globalmap.pcd");
    string trajectory_path = PCD_FILE_DIR("trajectory.pcd");
    string keyframe_path = PCD_FILE_DIR("keyframe/");
    string scd_path = PCD_FILE_DIR("scancontext/");
};
