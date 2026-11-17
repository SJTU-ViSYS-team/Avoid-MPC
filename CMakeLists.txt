cmake_minimum_required(VERSION 3.5)
project(avoid_mpc)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()

list(APPEND CMAKE_MODULE_PATH ${PROJECT_SOURCE_DIR}/cmake)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(quadrotor_msgs REQUIRED)
find_package(OpenCV 4 REQUIRED)
find_package(Eigen3 3.1.0 REQUIRED)
find_package(OnnxRuntime REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/DynamicsParameters.msg"
  DEPENDENCIES std_msgs
)
rosidl_get_typesupport_target(dynamics_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)

include_directories(
  include
  ${PROJECT_SOURCE_DIR}
  ${EIGEN3_INCLUDE_DIR}
)

add_executable(mpc_obstacle_avoidance_node
  src/mpc_obstacle_avoidance_node.cpp
  src/AcadosMpc.cpp
  src/DepthCostInference.cpp
  src/KeyframeManager.cpp
  src/DepthFov.cpp
  src/AvoidanceStateMachine.cpp
  src/ParameterManager.cpp
  src/COGFilter.cpp
  src/VelocityYawController.cpp
  src/HorizonFrame.cpp
)

ament_target_dependencies(mpc_obstacle_avoidance_node
  rclcpp
  cv_bridge
  sensor_msgs
  nav_msgs
  trajectory_msgs
  geometry_msgs
  quadrotor_msgs
)

target_link_libraries(mpc_obstacle_avoidance_node
  "${dynamics_typesupport}"
  ${OpenCV_LIBS}
  ${ONNXRUNTIME_LIBRARY}
  ${CMAKE_DL_LIBS}
)
target_include_directories(mpc_obstacle_avoidance_node PRIVATE
  ${ONNXRUNTIME_INCLUDE_DIR}
)

install(TARGETS mpc_obstacle_avoidance_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS tools/isaac_arena_bridge.py
  tools/system_identification_node.py
  DESTINATION lib/${PROJECT_NAME}
)
install(FILES tools/mpc_dynamics.py tools/system_identification.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES include/AcadosMpc.h include/AvoidMpcAcados.h
  DESTINATION include/${PROJECT_NAME}
)

install(DIRECTORY config launch so models
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
  PATTERN "*_codegen" EXCLUDE
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  set(AVOID_MPC_IDENTIFICATION_PYTHON "${Python3_EXECUTABLE}" CACHE FILEPATH
    "Python interpreter with CasADi, scipy and ROS for identification tests")
  execute_process(COMMAND "${AVOID_MPC_IDENTIFICATION_PYTHON}" -c "import casadi, scipy, rclpy"
    RESULT_VARIABLE identification_python_status OUTPUT_QUIET ERROR_QUIET)
  if(identification_python_status EQUAL 0)
    ament_add_test(test_system_identification
      COMMAND "${AVOID_MPC_IDENTIFICATION_PYTHON}" "${PROJECT_SOURCE_DIR}/test/test_system_identification.py"
      GENERATE_RESULT_FOR_RETURN_CODE_ZERO TIMEOUT 30)
    ament_add_test(test_system_identification_node
      COMMAND "${AVOID_MPC_IDENTIFICATION_PYTHON}" "${PROJECT_SOURCE_DIR}/test/test_system_identification_node.py"
      GENERATE_RESULT_FOR_RETURN_CODE_ZERO TIMEOUT 30 ENV ROS_DOMAIN_ID=49)
  else()
    message(WARNING "Identification tests need CasADi/scipy/rclpy; set AVOID_MPC_IDENTIFICATION_PYTHON")
  endif()
  ament_add_gtest(test_mpc_blockage_recovery test/test_mpc_blockage_recovery.cpp)
  ament_add_gtest(test_mpc_reference test/test_mpc_reference.cpp)
  ament_target_dependencies(test_mpc_reference rclcpp trajectory_msgs)
  ament_add_gtest(test_mpc_terminal_reference test/test_mpc_terminal_reference.cpp)
  ament_add_test(test_bspline_launch
    COMMAND "${Python3_EXECUTABLE}" "${PROJECT_SOURCE_DIR}/test/test_bspline_launch.py"
      "${PROJECT_SOURCE_DIR}/launch/mpc_bspline_isaac.launch.py"
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO TIMEOUT 20)
  ament_add_test(test_arena_bspline_config
    COMMAND "${Python3_EXECUTABLE}" "${PROJECT_SOURCE_DIR}/test/test_arena_bspline_config.py"
      "${PROJECT_SOURCE_DIR}/tools/arena_bspline_config.py"
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO TIMEOUT 20)
  ament_add_gtest(test_parameter_manager
    test/test_parameter_manager.cpp
    src/ParameterManager.cpp
  )
  ament_target_dependencies(test_parameter_manager rclcpp)
  ament_add_gtest(test_rotor_drag_compensation test/test_rotor_drag_compensation.cpp)
  target_compile_definitions(test_parameter_manager PRIVATE
    AVOID_MPC_TEST_CONFIG="${PROJECT_SOURCE_DIR}/config/mpc_parameters.yaml"
  )
  ament_add_test(test_isaac_arena_bridge
    COMMAND "${Python3_EXECUTABLE}" "${PROJECT_SOURCE_DIR}/test/test_isaac_arena_bridge.py"
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    TIMEOUT 30
    ENV ROS_DOMAIN_ID=48
  )
  ament_add_test(test_isaac_takeoff_launch
    COMMAND "${Python3_EXECUTABLE}" "${PROJECT_SOURCE_DIR}/test/test_isaac_takeoff_launch.py"
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO TIMEOUT 20)
  ament_add_gtest(test_velocity_yaw_controller
    test/test_velocity_yaw_controller.cpp
    src/VelocityYawController.cpp
  )
  target_include_directories(test_velocity_yaw_controller PRIVATE
    include
  )

  ament_add_gtest(test_horizon_frame
    test/test_horizon_frame.cpp
    src/HorizonFrame.cpp
  )
  target_include_directories(test_horizon_frame PRIVATE
    include
    ${EIGEN3_INCLUDE_DIR}
  )

  ament_add_gtest(test_depth_fov
    test/test_depth_fov.cpp
    src/DepthFov.cpp
  )
  target_include_directories(test_depth_fov PRIVATE
    include
    ${EIGEN3_INCLUDE_DIR}
  )

  ament_add_gtest(test_depth_cost_inference
    test/test_depth_cost_inference.cpp
    src/DepthCostInference.cpp
    src/KeyframeManager.cpp
    src/DepthFov.cpp
    src/HorizonFrame.cpp
  )
  target_include_directories(test_depth_cost_inference PRIVATE
    include
    ${EIGEN3_INCLUDE_DIR}
    ${ONNXRUNTIME_INCLUDE_DIR}
  )
  target_link_libraries(test_depth_cost_inference
    ${OpenCV_LIBS}
    ${ONNXRUNTIME_LIBRARY}
  )
  target_compile_definitions(test_depth_cost_inference PRIVATE
    AVOID_MPC_MODEL_DIR="${PROJECT_SOURCE_DIR}/models"
  )


  ament_add_gtest(test_keyframe_manager
    test/test_keyframe_manager.cpp
    src/KeyframeManager.cpp
    src/DepthFov.cpp
  )
  target_include_directories(test_keyframe_manager PRIVATE
    include
    ${EIGEN3_INCLUDE_DIR}
  )

  set(ACADOS_MPC_TEST_LIBRARY
    "${PROJECT_SOURCE_DIR}/so/acados_mpc_collision_cost_v1/libavoid_mpc_acados.so"
  )
  if(EXISTS "${ACADOS_MPC_TEST_LIBRARY}")
    add_executable(test_mpc_acados_c_api test/test_mpc_acados_c_api.cpp)
    target_include_directories(test_mpc_acados_c_api PRIVATE include)
    target_link_libraries(test_mpc_acados_c_api "${ACADOS_MPC_TEST_LIBRARY}")
    ament_add_test(test_mpc_acados_c_api
      COMMAND "$<TARGET_FILE:test_mpc_acados_c_api>"
      GENERATE_RESULT_FOR_RETURN_CODE_ZERO
      TIMEOUT 30
    )
    ament_add_gtest(test_acados_mpc_adapter
      test/test_acados_mpc_adapter.cpp
      src/AcadosMpc.cpp
    )
    target_include_directories(test_acados_mpc_adapter PRIVATE include)
    target_link_libraries(test_acados_mpc_adapter ${CMAKE_DL_LIBS})
    target_compile_definitions(test_acados_mpc_adapter PRIVATE
      AVOID_MPC_ACADOS_TEST_LIBRARY="${ACADOS_MPC_TEST_LIBRARY}"
    )
  else()
    message(WARNING
      "Generated acados MPC library not found; adapter test is disabled: "
      "${ACADOS_MPC_TEST_LIBRARY}"
    )
  endif()
endif()

ament_export_dependencies(rclcpp)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
