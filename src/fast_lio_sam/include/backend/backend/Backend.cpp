#include "Backend.h"
#include <pcl/impl/pcl_base.hpp>
#include <pcl/filters/impl/voxel_grid.hpp>
#include <pcl/kdtree/impl/kdtree_flann.hpp>

Backend::Backend()
{
    save_resolution = 0.1;


    keyframe_pose6d_unoptimized.reset(new pcl::PointCloud<PointXYZIRPYT>());
    keyframe_pose6d_optimized.reset(new pcl::PointCloud<PointXYZIRPYT>());
    keyframe_scan.reset(new deque<PointCloudType::Ptr>());

    backend = std::make_shared<FactorGraphOptimization>(keyframe_pose6d_optimized, keyframe_scan);
    loopClosure = make_shared<LoopClosure>();
}

Backend::~Backend()
{
    stop_threads();
}

void Backend::stop_threads()
{
    stop_requested.store(true);
    if (loopthread.joinable())
        loopthread.join();
}

void Backend::init_system_mode()
{
    stop_requested.store(false);
    loopthread = std::thread(&Backend::loopClosureThread, this);

    FileOperation::createDirectoryOrRecreate(keyframe_path);
    FileOperation::createDirectoryOrRecreate(scd_path);
}

void Backend::run(PointXYZIRPYT &this_pose6d, PointCloudType::Ptr &feats_undistort, PointCloudType::Ptr &submap_fix)
{
    this_pose6d.intensity = keyframe_pose6d_unoptimized->size();
    if (backend->is_keyframe(this_pose6d))
    {
        // save keyframe info
        keyframe_pose6d_unoptimized->push_back(this_pose6d);

        PointCloudType::Ptr this_keyframe(new PointCloudType());
        octreeDownsampling(feats_undistort, this_keyframe, 0.1);
        keyframe_scan->push_back(this_keyframe);

        loopClosure->add_keyframe_descriptor(this_keyframe, save_keyframe_descriptor_en ? scd_path : "");
        if (save_keyframe_en)
            save_keyframe(feats_undistort, keyframe_scan->size());

        /*** loop closure ***/
        loopClosure->get_loop_constraint(loop_constraint);
        backend->run(loop_constraint, this_pose6d, submap_fix);
    }
}

void Backend::save_globalmap()
{
    auto keyframe_num = keyframe_scan->size();
    PointCloudType::Ptr pcl_map_full(new PointCloudType());
    if (keyframe_pose6d_optimized->size() == keyframe_num)
        for (auto i = 0; i < keyframe_num; ++i)
            *pcl_map_full += *pointcloudKeyframeToWorld((*keyframe_scan)[i], (*keyframe_pose6d_optimized)[i]);
    else if (keyframe_pose6d_unoptimized->size() == keyframe_num)
        for (auto i = 0; i < keyframe_num; ++i)
            *pcl_map_full += *pointcloudKeyframeToWorld((*keyframe_scan)[i], (*keyframe_pose6d_unoptimized)[i]);
    else
        LOG_ERROR("no keyframe_num matched, when save global map!");

    octreeDownsampling(pcl_map_full, pcl_map_full, save_resolution);
    savePCDFile(globalmap_path, *pcl_map_full);
    LOG_WARN("Success save global map to %s.", globalmap_path.c_str());
}

// min_z/max_z: 去倾斜后、相对传感器原点的垂向高度切片范围（此时 z 轴已竖直）
void Backend::save_pgm(const double &pgm_resolution, const float &min_z, const float &max_z)
{
    pcl::PointCloud<PointXYZIRPYT>::Ptr keyframe_pose6d(new pcl::PointCloud<PointXYZIRPYT>());
    PointCloudType::Ptr global_map(new PointCloudType());
    pcl::io::loadPCDFile(trajectory_path, *keyframe_pose6d);
    for (auto i = 0; i < keyframe_pose6d->size(); ++i)
    {
        PointCloudType::Ptr keyframe_pc(new PointCloudType());
        load_keyframe(keyframe_path, keyframe_pc, i, 6);
        // octreeDownsampling(keyframe_pc, keyframe_pc, 0.1);
        // 先按该帧位姿把机体轴旋转到与世界系平行（z 轴竖直，去倾斜），再按相对传感器高度切片，最后平移到世界系
        *global_map += *pointcloudKeyframeToWorldSliced(keyframe_pc, (*keyframe_pose6d)[i], min_z, max_z);
    }
    Pcd2Pgm mg(pgm_resolution, map_path + "/map");
    mg.convert_from_pcd(global_map);
    mg.convert_to_pgm();
    LOG_WARN("Success save pgm to %s.", map_path.c_str());
}

void Backend::save_trajectory()
{
#ifndef NO_LOGER
    FILE *file_pose_unoptimized = fopen(DEBUG_FILE_DIR("keyframe_pose.txt").c_str(), "w");
    fprintf(file_pose_unoptimized, "# keyframe trajectory unoptimized\n# timestamp tx ty tz qx qy qz qw\n");
    int pose_num = keyframe_pose6d_unoptimized->points.size();
    for (auto i = 0; i < pose_num; ++i)
    {
        const auto &pose = keyframe_pose6d_unoptimized->points[i];
        const auto &lidar_rot = EigenMath::RPY2Quaternion(V3D(pose.roll, pose.pitch, pose.yaw));
        const auto &lidar_pos = V3D(pose.x, pose.y, pose.z);
        LogAnalysis::save_trajectory(file_pose_unoptimized, lidar_pos, lidar_rot, pose.time);
    }
    LOG_WARN("Success save global unoptimized lidar poses to file ...");
    fclose(file_pose_unoptimized);

    FILE *file_pose_optimized = fopen(DEBUG_FILE_DIR("keyframe_pose_optimized.txt").c_str(), "w");
    fprintf(file_pose_optimized, "# keyframe trajectory optimized\n# timestamp tx ty tz qx qy qz qw\n");
    pose_num = keyframe_pose6d_optimized->points.size();
    for (auto i = 0; i < pose_num; ++i)
    {
        const auto &pose = keyframe_pose6d_optimized->points[i];
        const auto &lidar_rot = EigenMath::RPY2Quaternion(V3D(pose.roll, pose.pitch, pose.yaw));
        const auto &lidar_pos = V3D(pose.x, pose.y, pose.z);
        LogAnalysis::save_trajectory(file_pose_optimized, lidar_pos, lidar_rot, pose.time);
    }
    LOG_WARN("Success save global optimized lidar poses to file ...");
    fclose(file_pose_optimized);
#endif

    pcl::PCDWriter pcd_writer;
    pcd_writer.writeBinary(trajectory_path, *keyframe_pose6d_optimized);
    LOG_WARN("Success save trajectory poses to %s.", trajectory_path.c_str());

#ifndef NO_LOGER
    if (map_path.compare("") != 0)
        fs::copy_file(DEBUG_FILE_DIR("keyframe_pose_optimized.txt"), map_path + "/keyframe_pose_optimized.txt", fs::copy_options::overwrite_existing);
#endif
}

PointCloudType::Ptr Backend::get_submap_visual(float globalMapVisualizationSearchRadius, float globalMapVisualizationPoseDensity, float globalMapVisualizationLeafSize, bool showOptimizedPose)
{
    pcl::PointCloud<PointXYZIRPYT>::Ptr keyframe_pose(new pcl::PointCloud<PointXYZIRPYT>());
    backend->pose_mtx.lock();
    if (showOptimizedPose)
        *keyframe_pose = *keyframe_pose6d_optimized;
    else
        *keyframe_pose = *keyframe_pose6d_unoptimized;
    backend->pose_mtx.unlock();

    if (keyframe_pose->points.empty())
        return PointCloudType::Ptr(nullptr);

    pcl::KdTreeFLANN<PointXYZIRPYT>::Ptr kdtreeGlobalMap(new pcl::KdTreeFLANN<PointXYZIRPYT>());
    pcl::PointCloud<PointXYZIRPYT>::Ptr globalMapKeyPoses(new pcl::PointCloud<PointXYZIRPYT>());
    pcl::PointCloud<PointXYZIRPYT>::Ptr globalMapKeyPosesDS(new pcl::PointCloud<PointXYZIRPYT>());
    PointCloudType::Ptr globalMapKeyFrames(new PointCloudType());
    PointCloudType::Ptr globalMapKeyFramesDS(new PointCloudType());

    // search near key frames to visualize
    std::vector<int> pointSearchIndGlobalMap;
    std::vector<float> pointSearchSqDisGlobalMap;
    kdtreeGlobalMap->setInputCloud(keyframe_pose);
    kdtreeGlobalMap->radiusSearch(keyframe_pose->back(), globalMapVisualizationSearchRadius, pointSearchIndGlobalMap, pointSearchSqDisGlobalMap, 0);

    for (int i = 0; i < (int)pointSearchIndGlobalMap.size(); ++i)
        globalMapKeyPoses->push_back(keyframe_pose->points[pointSearchIndGlobalMap[i]]);
    // downsample near selected key frames pose
    pcl::VoxelGrid<PointXYZIRPYT> downSizeFilterGlobalMapKeyPoses;
    downSizeFilterGlobalMapKeyPoses.setLeafSize(globalMapVisualizationPoseDensity, globalMapVisualizationPoseDensity, globalMapVisualizationPoseDensity);
    downSizeFilterGlobalMapKeyPoses.setInputCloud(globalMapKeyPoses);
    downSizeFilterGlobalMapKeyPoses.filter(*globalMapKeyPosesDS);
    for (auto &pt : globalMapKeyPosesDS->points)
    {
        kdtreeGlobalMap->nearestKSearch(pt, 1, pointSearchIndGlobalMap, pointSearchSqDisGlobalMap);
        pt.intensity = keyframe_pose->points[pointSearchIndGlobalMap[0]].intensity;
    }

    for (int i = 0; i < (int)globalMapKeyPosesDS->size(); ++i)
    {
        if (pointDistance(globalMapKeyPosesDS->points[i], keyframe_pose->back()) > globalMapVisualizationSearchRadius)
            continue;
        int thisKeyInd = (int)globalMapKeyPosesDS->points[i].intensity;
        *globalMapKeyFrames += *pointcloudKeyframeToWorld((*keyframe_scan)[thisKeyInd], keyframe_pose->points[thisKeyInd]);
    }
    // downsample key frames
    octreeDownsampling(globalMapKeyFrames, globalMapKeyFramesDS, globalMapVisualizationLeafSize);
    return globalMapKeyFramesDS;
}

// 读取关键帧原始点云（雷达/机体原始坐标系）。此处不再做高度切片，
// 去倾斜与高度切片统一在 pointcloudKeyframeToWorldSliced() 中完成。
void Backend::load_keyframe(const std::string &keyframe_path, PointCloudType::Ptr keyframe_pc,
                            int keyframe_cnt, int num_digits)
{
    std::ostringstream out;
    out << std::internal << std::setfill('0') << std::setw(num_digits) << keyframe_cnt;
    std::string keyframe_idx = out.str();
    string keyframe_file(keyframe_path + keyframe_idx + string(".pcd"));
    pcl::PointCloud<pcl::PointXYZI>::Ptr tmp_pc(new pcl::PointCloud<pcl::PointXYZI>());
    pcl::io::loadPCDFile(keyframe_file, *tmp_pc);
    for (auto i = 0; i < tmp_pc->points.size(); ++i)
    {
        if (tmp_pc->points[i].x < 0) // 保留原行为：丢弃雷达系后方(x<0)的点
            continue;
        PointType point;
        pcl::copyPoint(tmp_pc->points[i], point);
        keyframe_pc->points.emplace_back(point);
    }
}

void Backend::save_keyframe(PointCloudType::Ptr &cloud, int keyframe_cnt, int num_digits)
{
    std::ostringstream out;
    out << std::internal << std::setfill('0') << std::setw(num_digits) << keyframe_cnt - 1;
    std::string keyframe_idx = out.str();
    string keyframe_file(keyframe_path + keyframe_idx + string(".pcd"));
    savePCDFile(keyframe_file, *cloud);
}

void Backend::loopClosureThread()
{
    if (loop_closure_enable_flag == false)
        return;

    LOG_WARN("loop closure enabled!");
    while (!stop_requested.load())
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(loop_closure_interval));
        if (stop_requested.load())
            break;
        backend->get_keyframe_pose6d(loopClosure->copy_keyframe_pose6d);
        loopClosure->run(*keyframe_scan);
    }
}
