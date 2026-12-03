cmake_minimum_required(VERSION 3.16)
project(hnurmvision_training LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(hnurm_interfaces REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs highgui calib3d dnn video videoio)
find_package(Threads REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
add_library(training_io io/config.cpp)
target_include_directories(training_io PUBLIC include io ${OpenCV_INCLUDE_DIRS})
target_link_libraries(training_io Eigen3::Eigen yaml-cpp ${OpenCV_LIBS})
ament_target_dependencies(training_io rclcpp sensor_msgs hnurm_interfaces)
target_compile_options(training_io PRIVATE -Wall -Wextra -Wpedantic)
add_library(training_lessons lessons/lesson02_io.cpp
 lessons/lesson03_detection.cpp lessons/lesson04_tracking.cpp
 lessons/lesson05_aiming.cpp src/pose_inference.cpp src/hybrid_classifier.cpp
 src/lesson04_runtime.cpp
 src/motion_predictor.cpp src/rotation_model.cpp src/target_filter.cpp
 src/lightbar_refine.cpp src/nn_proposal.cpp)
target_link_libraries(training_lessons PUBLIC training_io)
add_executable(training src/main.cpp src/realtime_processor.cpp)
target_link_libraries(training PRIVATE training_lessons Threads::Threads)
add_executable(lesson04_demo src/lesson04_demo.cpp)
target_link_libraries(lesson04_demo PRIVATE training_lessons Threads::Threads)
target_compile_options(lesson04_demo PRIVATE -Wall -Wextra -Wpedantic)

# 灯条端点亚像素精修的合成图像测试（只依赖 OpenCV + src/lightbar_refine.cpp，
# 不链接 ROS：任何环境下都能单独跑）。默认构建，ctest 里叫 lightbar_refine_test。
option(BUILD_LIGHTBAR_REFINE_TEST "Build the synthetic light-bar sub-pixel refinement test" ON)
if(BUILD_LIGHTBAR_REFINE_TEST)
  enable_testing()
  add_executable(lightbar_refine_test test/lightbar_refine_test.cpp src/lightbar_refine.cpp)
  target_include_directories(lightbar_refine_test PRIVATE include ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(lightbar_refine_test PRIVATE ${OpenCV_LIBS})
  target_compile_options(lightbar_refine_test PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME lightbar_refine_test COMMAND lightbar_refine_test)
  set_tests_properties(lightbar_refine_test PROPERTIES TIMEOUT 120)
endif()


# hybrid 异步分类器的离线测试（W4）：只链接 OpenCV/Eigen/Threads，不依赖 ROS、CUDA、
# socket 或权重——注入假的灯条检测器/网络检测器，验证：
#   1) 控制路径不阻塞（异步路径立即返回 opencv 几何）；
#   2) 后台 worker 填 TTL 缓存后，下一帧回填 class_id/confidence；
#   3) RM_HYBRID_ASYNC=0 的同步回退路径仍立即给出编号；
#   4) socket/推理不可用时优雅降级（保留几何、class=-1、不崩溃）；
#   5) shutdown 可重复、之后不再有新推理。默认构建，ctest 名 hybrid_classifier_test。
option(BUILD_HYBRID_CLASSIFIER_TEST "Build the offline hybrid async-classifier test" ON)
if(BUILD_HYBRID_CLASSIFIER_TEST)
  enable_testing()
  add_executable(hybrid_classifier_test test/hybrid_classifier_test.cpp src/hybrid_classifier.cpp)
  target_include_directories(hybrid_classifier_test PRIVATE include ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(hybrid_classifier_test PRIVATE Eigen3::Eigen Threads::Threads ${OpenCV_LIBS})
  target_compile_options(hybrid_classifier_test PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME hybrid_classifier_test COMMAND hybrid_classifier_test)
  set_tests_properties(hybrid_classifier_test PROPERTIES TIMEOUT 120)
endif()

# 第四讲离线测试，默认不构建。
option(BUILD_LESSON04_PNP_TEST "Build the isolated lesson 04 PnP core test" OFF)
if(BUILD_LESSON04_PNP_TEST)
  enable_testing()
  add_executable(lesson04_pnp_test test/lesson04_pnp_test.cpp lessons/lesson04_tracking.cpp src/lesson04_runtime.cpp src/motion_predictor.cpp src/rotation_model.cpp src/target_filter.cpp)
  target_include_directories(lesson04_pnp_test PRIVATE include ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(lesson04_pnp_test PRIVATE Eigen3::Eigen yaml-cpp ${OpenCV_LIBS})
  add_test(NAME lesson04_pnp_test COMMAND lesson04_pnp_test ${CMAKE_CURRENT_SOURCE_DIR}/configs/simulation.yaml)
  set_tests_properties(lesson04_pnp_test PROPERTIES TIMEOUT 45)
  add_executable(lesson04_tracking_test test/lesson04_tracking_test.cpp)
  target_link_libraries(lesson04_tracking_test PRIVATE training_lessons)
  target_compile_options(lesson04_tracking_test PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME lesson04_tracking_test COMMAND lesson04_tracking_test ${CMAKE_CURRENT_SOURCE_DIR}/configs/lesson04.yaml)
  set_tests_properties(lesson04_tracking_test PROPERTIES TIMEOUT 45)
endif()

option(BUILD_ROUND13_TOOLS "Build round 13 diagnosis tools" OFF)
if(BUILD_ROUND13_TOOLS)
  add_executable(round13_overlay experiments/round13/overlay_detections.cpp)
  target_link_libraries(round13_overlay PRIVATE training_lessons)
  target_compile_options(round13_overlay PRIVATE -Wall -Wextra -Wpedantic)
  add_executable(round13_replay_rotation experiments/round13/replay_rotation.cpp)
  target_link_libraries(round13_replay_rotation PRIVATE training_lessons)
  target_compile_options(round13_replay_rotation PRIVATE -Wall -Wextra -Wpedantic)
endif()

option(BUILD_LESSON05_TEST "Build lesson 05 aiming test" OFF)
if(BUILD_LESSON05_TEST)
  enable_testing()
  add_executable(lesson05_aiming_test test/lesson05_aiming_test.cpp)
  add_executable(rotation_model_test test/rotation_model_test.cpp)
  target_link_libraries(rotation_model_test PRIVATE training_lessons)
  target_compile_options(rotation_model_test PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME rotation_model_test COMMAND rotation_model_test)
  target_link_libraries(lesson05_aiming_test PRIVATE training_lessons)
  target_compile_options(lesson05_aiming_test PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME lesson05_aiming_test COMMAND lesson05_aiming_test)
endif()

# W3 实时链路回归测试（默认不构建，避免改变既有构建/测试集合）：
#   realtime_processor_publish_test —— 完成驱动发布 wait_latest 的语义（解算完成唤醒、
#     无在途任务不空等、不重复消费、stop() 立即唤醒）。需要 ROS 库，但不需要节点/仿真器。
#   mesh_refine_budget_test —— 网格精修降本旋钮的耗时代价与位姿近似（纯 CPU）。
# 打开方式：cmake -S . -B build -DBUILD_REALTIME_CHAIN_TESTS=ON
option(BUILD_REALTIME_CHAIN_TESTS "Build W3 realtime publish path / mesh budget tests" OFF)
if(BUILD_REALTIME_CHAIN_TESTS)
  enable_testing()
  add_executable(realtime_processor_publish_test test/realtime_processor_publish_test.cpp
    src/realtime_processor.cpp)
  target_link_libraries(realtime_processor_publish_test PRIVATE training_lessons Threads::Threads)
  target_compile_options(realtime_processor_publish_test PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME realtime_processor_publish_test COMMAND realtime_processor_publish_test
    ${CMAKE_CURRENT_SOURCE_DIR}/configs/lesson04.yaml)
  set_tests_properties(realtime_processor_publish_test PROPERTIES TIMEOUT 60)

  add_executable(mesh_refine_budget_test test/mesh_refine_budget_test.cpp
    lessons/lesson04_tracking.cpp src/lesson04_runtime.cpp
    src/motion_predictor.cpp src/rotation_model.cpp src/target_filter.cpp)
  target_include_directories(mesh_refine_budget_test PRIVATE include ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(mesh_refine_budget_test PRIVATE Eigen3::Eigen yaml-cpp ${OpenCV_LIBS})
  target_compile_options(mesh_refine_budget_test PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME mesh_refine_budget_test COMMAND mesh_refine_budget_test
    ${CMAKE_CURRENT_SOURCE_DIR}/configs/lesson04.yaml)
  set_tests_properties(mesh_refine_budget_test PROPERTIES TIMEOUT 120)
endif()
