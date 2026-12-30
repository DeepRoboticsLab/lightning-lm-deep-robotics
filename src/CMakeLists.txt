add_library(${PROJECT_NAME}.libs SHARED
        common/nav_state.cc
        common/constant.h
        common/options.cc
        common/params.cc

        io/yaml_io.cc
        io/file_io.cc

        core/lightning_math.cc
        core/lio/eskf.cc
        core/lio/laser_mapping.cc
        core/lio/rate_history.cc
        core/lio/ray_window.cc
        core/lio/reacquire.cc
        core/lio/interrupted_sweep.cc
        core/lio/plane_turn.cc
        core/registration/surfel_alignment.cc
        core/lio/pointcloud_preprocess.cc
        core/loop_closing/loop_closing.cc
        core/loop_closing/revisit_planes.cc
        core/loop_closing/loop_registration.cc
        core/loop_closing/crossing_review.cc
        core/loop_closing/crossing_fit.cc
        core/loop_closing/crossing_surfaces.cc
        core/loop_closing/crossing_solver.cc
        core/loop_closing/crossing_balance.cc
        core/loop_closing/crossing_balance_math.cc

        core/g2p5/g2p5_map.cc
        core/g2p5/g2p5.cc
        core/g2p5/g2p5_subgrid.cc

        core/maps/tiled_map.cc
        core/maps/tiled_map_chunk.cc

        core/localization/localization_result.cc
        core/localization/global_localization.cc
        core/localization/lidar_loc/lidar_loc.cc
        core/localization/lidar_loc/pclomp/ndt_omp.cpp
        core/localization/lidar_loc/pclomp/voxel_grid_covariance_omp.cpp

        core/localization/pose_graph/pgo.cc
        core/localization/pose_graph/pgo_impl.cc
        core/localization/pose_graph/pose_extrapolator.cc
        core/localization/localization.cpp

        utils/timer.cc
        utils/console.cc
        utils/pointcloud_utils.cc

        ui/pangolin_window.cc
        ui/pangolin_window_impl.cc
        ui/ui_car.cc
        ui/ui_cloud.cc
        ui/ui_trajectory.cc

        core/system/slam.cc
        core/system/map_epoch.cc
        core/system/loc_system.cc

        wrapper/bag_io.cc
        wrapper/slam_recorder.cc
        wrapper/online_visualization.cc
)

ament_target_dependencies(
        ${PROJECT_NAME}.libs
        "rclcpp"
        "std_msgs"
        "geometry_msgs"
        "sensor_msgs"
        "nav_msgs"
        "std_srvs"
        "message_filters"
        "pcl_conversions"
        "tf2_ros"
        "tf2_msgs"
        "tf2"
)

add_dependencies(${PROJECT_NAME}.libs
        livox_interfaces2__rosidl_typesupport_cpp
        # Loaded at runtime when rosbag2 deserializes Livox CustomMsg.
        livox_interfaces2__rosidl_typesupport_fastrtps_cpp
        ${PROJECT_NAME}__rosidl_typesupport_cpp
)

include_directories(${PROJECT_SOURCE_DIR}/src/core/miao)
add_subdirectory(core/miao)

target_link_libraries(${PROJECT_NAME}.libs
        ${third_party_libs}
        ${PCL_LIBRARIES}
        miao.core
        miao.utils
        livox_interfaces2__rosidl_typesupport_cpp
        ${PROJECT_NAME}__rosidl_typesupport_cpp
)

install(TARGETS ${PROJECT_NAME}.libs miao.core miao.utils
        DESTINATION lib)

add_subdirectory(app)
