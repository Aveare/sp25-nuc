cmake_minimum_required(VERSION 3.16.3)

project(sp_vision)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_BUILD_TYPE Release)
message(STATUS "--------------------CMAKE_BUILD_TYPE: ${CMAKE_BUILD_TYPE}--------------------")

find_package(OpenCV REQUIRED)
find_package(fmt REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json REQUIRED)
set(OpenVINO_DIR "/opt/intel/openvino_2024.6.0/runtime/cmake/")
find_package(OpenVINO REQUIRED)

include_directories(${EIGEN3_INCLUDE_DIR})
include_directories(${OpenCV_INCLUDE_DIRS})
include_directories(${PROJECT_SOURCE_DIR})


add_subdirectory(tools)
add_subdirectory(io)
add_subdirectory(tasks/auto_aim)
add_subdirectory(tasks/auto_buff)
add_subdirectory(tasks/omniperception)

####################src###################
add_executable(standard src/standard.cpp)
add_executable(mt_standard src/mt_standard.cpp)
add_executable(standard_mpc src/standard_mpc.cpp)
add_executable(auto_aim_debug_mpc src/auto_aim_debug_mpc.cpp)
add_executable(mt_auto_aim_debug src/mt_auto_aim_debug.cpp)
add_executable(auto_buff_debug src/auto_buff_debug.cpp)
add_executable(auto_buff_debug_mpc src/auto_buff_debug_mpc.cpp)
add_executable(uav src/uav.cpp)
add_executable(uav_debug src/uav_debug.cpp)

target_link_libraries(standard ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim auto_buff tools io)
target_link_libraries(mt_standard ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim auto_buff tools io)
target_link_libraries(standard_mpc ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim auto_buff tools io)
target_link_libraries(auto_aim_debug_mpc ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim auto_buff tools io)
target_link_libraries(mt_auto_aim_debug ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim auto_buff tools io)
target_link_libraries(auto_buff_debug ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_buff tools io ${CERES_LIBRARIES})
target_link_libraries(auto_buff_debug_mpc ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_buff tools io ${CERES_LIBRARIES})
target_link_libraries(uav ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim auto_buff tools io)
target_link_libraries(uav_debug ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)

##################calibration################
add_executable(capture calibration/capture.cpp)
add_executable(calibrate_camera calibration/calibrate_camera.cpp)
add_executable(calibrate_handeye calibration/calibrate_handeye.cpp)
add_executable(calibrate_robotworld_handeye calibration/calibrate_robotworld_handeye.cpp)
add_executable(split_video calibration/split_video.cpp)

target_link_libraries(capture ${OpenCV_LIBS} fmt::fmt tools io)
target_link_libraries(calibrate_camera ${OpenCV_LIBS} fmt::fmt yaml-cpp tools)
target_link_libraries(calibrate_handeye ${OpenCV_LIBS} fmt::fmt yaml-cpp tools)
target_link_libraries(calibrate_robotworld_handeye ${OpenCV_LIBS} fmt::fmt yaml-cpp tools)
target_link_libraries(split_video ${OpenCV_LIBS} fmt::fmt tools)

##################tests##################
add_executable(auto_aim_test tests/auto_aim_test.cpp)
add_executable(auto_buff_test tests/auto_buff_test.cpp)
add_executable(camera_detect_test tests/camera_detect_test.cpp)
add_executable(async_detect_test tests/async_detect_test.cpp)
add_executable(camera_test tests/camera_test.cpp)
add_executable(camera_thread_test tests/camera_thread_test.cpp)
add_executable(cboard_test tests/cboard_test.cpp)
add_executable(fire_test tests/fire_test.cpp)
add_executable(detector_video_test tests/detector_video_test.cpp)
add_executable(gimbal_response_test tests/gimbal_response_test.cpp)
add_executable(multi_usbcamera_test tests/multi_usbcamera_test.cpp)
add_executable(usbcamera_detect_test tests/usbcamera_detect_test.cpp)
add_executable(usbcamera_test tests/usbcamera_test.cpp)
add_executable(handeye_test tests/handeye_test.cpp)
add_executable(dm_test tests/dm_test.cpp)
add_executable(minimum_vision_system tests/minimum_vision_system.cpp)

target_link_libraries(auto_aim_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io auto_aim)
target_link_libraries(auto_buff_test ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_buff tools io)
target_link_libraries(camera_detect_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools auto_aim io)
target_link_libraries(async_detect_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools auto_aim io)
target_link_libraries(camera_test ${OpenCV_LIBS} fmt::fmt tools io)
target_link_libraries(camera_thread_test ${OpenCV_LIBS} fmt::fmt auto_aim tools io)
target_link_libraries(cboard_test ${OpenCV_LIBS} fmt::fmt tools io)
target_link_libraries(fire_test ${OpenCV_LIBS} fmt::fmt tools io)
target_link_libraries(detector_video_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools auto_aim)
target_link_libraries(gimbal_response_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)
target_link_libraries(multi_usbcamera_test ${OpenCV_LIBS} fmt::fmt tools io)
target_link_libraries(usbcamera_detect_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io auto_aim)
target_link_libraries(usbcamera_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)
target_link_libraries(handeye_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io auto_aim)
target_link_libraries(dm_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)
target_link_libraries(minimum_vision_system ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io auto_aim)

add_executable(gimbal_test tests/gimbal_test.cpp)
target_link_libraries(gimbal_test ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)

add_executable(planner_test tests/planner_test.cpp)
target_link_libraries(planner_test ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)

add_executable(planner_test_offline tests/planner_test_offline.cpp)
target_link_libraries(planner_test_offline ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)

add_executable(usbcdc_track_regress tests/usbcdc_track_regress.cpp)
target_include_directories(usbcdc_track_regress PRIVATE ${PROJECT_SOURCE_DIR}/autoaim_usbcdc_handover_20261225/src)
target_link_libraries(usbcdc_track_regress ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)

# 检查 ROS 环境
find_package(ament_cmake QUIET)
find_package(rclcpp QUIET)
find_package(std_msgs QUIET)
find_package(rosidl_typesupport_cpp QUIET)
find_package(sp_msgs QUIET)
find_package(rm_interfaces QUIET)
# 只有在找到 ROS 环境时才会添加 sentry 和 publish_test
if(ament_cmake_FOUND AND rclcpp_FOUND AND std_msgs_FOUND AND rosidl_typesupport_cpp_FOUND AND sp_msgs_FOUND)
    # 编译 sentry 和 publish_test
    add_executable(sentry src/sentry.cpp)
    add_executable(sentry_bp src/sentry_bp.cpp)
    add_executable(sentry_debug src/sentry_debug.cpp)
    add_executable(sentry_multithread src/sentry_multithread.cpp)
    add_executable(publish_test tests/publish_test.cpp)
    add_executable(subscribe_test tests/subscribe_test.cpp)
    add_executable(topic_loop_test tests/topic_loop_test.cpp)

    target_link_libraries(sentry ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim omniperception tools io)
    target_link_libraries(sentry_bp ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim omniperception tools io)
    target_link_libraries(sentry_debug ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim omniperception tools io)
    target_link_libraries(sentry_multithread ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim omniperception tools io)
    target_link_libraries(publish_test ${OpenCV_LIBS} fmt::fmt tools io auto_aim)
    target_link_libraries(subscribe_test ${OpenCV_LIBS} fmt::fmt tools io)
    target_link_libraries(topic_loop_test ${OpenCV_LIBS} fmt::fmt tools io)
else()
    message(STATUS "ROS2 environment not found, skipping ROS2-related code.")
endif()

# COD integration is independent of the legacy sp_msgs navigation interface.
# sentry_usb_bridge owns the USB serial port; cod_sentry communicates only over ROS 2.
if(ament_cmake_FOUND AND rclcpp_FOUND AND std_msgs_FOUND AND rm_interfaces_FOUND)
    add_library(cod_ros2 STATIC io/ros2/cod_bridge.cpp)
    target_include_directories(cod_ros2 PUBLIC ${PROJECT_SOURCE_DIR})
    target_link_libraries(cod_ros2 Eigen3::Eigen)
    ament_target_dependencies(cod_ros2 rclcpp std_msgs rm_interfaces)

    add_executable(cod_sentry src/cod_sentry.cpp)
    target_link_libraries(
        cod_sentry ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim omniperception tools io cod_ros2)
    ament_target_dependencies(cod_sentry rclcpp std_msgs rm_interfaces)

    add_executable(cod_bridge_test tests/cod_bridge_test.cpp)
    target_link_libraries(cod_bridge_test cod_ros2)
    ament_target_dependencies(cod_bridge_test rclcpp std_msgs rm_interfaces)

    add_executable(calibrate_gun_camera calibration/calibrate_gun_camera.cpp)
    target_link_libraries(
        calibrate_gun_camera ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io cod_ros2)
    ament_target_dependencies(calibrate_gun_camera rclcpp std_msgs rm_interfaces)
    message(STATUS "COD rm_interfaces found, compiling cod_sentry.")
else()
    message(STATUS "COD rm_interfaces not found, skipping cod_sentry.")
endif()

add_executable(probe_detect tests/probe_detect.cpp)
target_link_libraries(probe_detect ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)

add_executable(probe_synth tests/probe_synth.cpp)
target_link_libraries(probe_synth ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)

add_executable(probe_stages tests/probe_stages.cpp)
target_link_libraries(probe_stages ${OpenCV_LIBS} fmt::fmt yaml-cpp tools)

add_executable(probe_cls tests/probe_cls.cpp)
target_link_libraries(probe_cls ${OpenCV_LIBS} fmt::fmt yaml-cpp tools)

add_executable(probe_stage_live tests/probe_stage_live.cpp)
target_link_libraries(probe_stage_live ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)

add_executable(probe_bright tests/probe_bright.cpp)
target_link_libraries(probe_bright ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)

add_executable(preview tests/preview.cpp)
target_link_libraries(preview ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)

add_executable(probe_why tests/probe_why.cpp)
target_link_libraries(probe_why ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)

add_executable(align tests/align.cpp)
target_link_libraries(align ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)

add_executable(probe_grid tests/probe_grid.cpp)
target_link_libraries(probe_grid ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)

add_executable(probe_e2e tests/probe_e2e.cpp)
target_link_libraries(probe_e2e ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)

add_executable(check_board tests/check_board.cpp)
target_link_libraries(check_board ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)

add_executable(capture_calib tests/capture_calib.cpp)
target_link_libraries(capture_calib ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)

add_executable(probe_grid_detect tests/probe_grid_detect.cpp)
target_link_libraries(probe_grid_detect ${OpenCV_LIBS} fmt::fmt)

add_executable(probe_crop_search tests/probe_crop_search.cpp)
target_link_libraries(probe_crop_search ${OpenCV_LIBS} fmt::fmt)

add_executable(capture_calib3 tests/capture_calib3.cpp)
target_link_libraries(capture_calib3 ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)
add_executable(probe_lattice tests/probe_lattice.cpp)
target_link_libraries(probe_lattice ${OpenCV_LIBS} fmt::fmt)
add_executable(calibrate_headless tests/calibrate_headless.cpp)
target_link_libraries(calibrate_headless ${OpenCV_LIBS} fmt::fmt yaml-cpp)
add_executable(capture_calib4 tests/capture_calib4.cpp)
target_link_libraries(capture_calib4 ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)
add_executable(probe_multiview tests/probe_multiview.cpp)
target_link_libraries(probe_multiview ${OpenCV_LIBS} fmt::fmt)
add_executable(probe_flicker tests/probe_flicker.cpp)
target_link_libraries(probe_flicker ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)
add_executable(probe_blobstats tests/probe_blobstats.cpp)
target_link_libraries(probe_blobstats ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)
add_executable(probe_wb tests/probe_wb.cpp)
target_link_libraries(probe_wb ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)

add_executable(capture_live tests/capture_live.cpp)
target_link_libraries(capture_live ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)

add_executable(calibrate_robust tests/calibrate_robust.cpp)
target_link_libraries(calibrate_robust ${OpenCV_LIBS} fmt::fmt yaml-cpp)
