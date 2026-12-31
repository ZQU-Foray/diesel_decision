cmake_minimum_required(VERSION 3.16)
project(diesel_decision VERSION 0.1.0 LANGUAGES CXX)

# 默认采用 AUTO：在 colcon / ROS 2 + BehaviorTree.CPP 4 环境中零参数自动启用完整构建，
# 缺少 BT4（如未单独挂载 BT4 的 Humble 环境）时显式告警并退化为核心库 + 轻量仿真；
# 显式传入 ON 但在依赖缺失时立即报错。
set(DIESEL_BUILD_SKILLS "AUTO" CACHE STRING
    "Build BehaviorTree.CPP skill execution layer (AUTO/ON/OFF)")
set_property(CACHE DIESEL_BUILD_SKILLS PROPERTY STRINGS AUTO ON OFF)
set(DIESEL_BUILD_ROS "AUTO" CACHE STRING
    "Build prototype ROS runtime and local messages (AUTO/ON/OFF)")
set_property(CACHE DIESEL_BUILD_ROS PROPERTY STRINGS AUTO ON OFF)
set(DIESEL_NAV_SOURCE_DIR "" CACHE PATH "diesel_navigation dev source for optional in-process adapter")

# 安装产物在自定义 BT4 前缀或非默认 lib 目录下的 RPATH 硬化
set(CMAKE_INSTALL_RPATH "$ORIGIN;$ORIGIN/..")
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)

function(_diesel_normalize_tristate out_var raw_val opt_name)
    string(TOUPPER "${raw_val}" _upper)
    if(_upper STREQUAL "AUTO")
        set(${out_var} "AUTO" PARENT_SCOPE)
    elseif(_upper MATCHES "^(ON|TRUE|YES|Y|1)$")
        set(${out_var} "ON" PARENT_SCOPE)
    elseif(_upper MATCHES "^(OFF|FALSE|NO|N|0)$")
        set(${out_var} "OFF" PARENT_SCOPE)
    else()
        message(FATAL_ERROR "${opt_name} must be AUTO, ON, or OFF (got: '${raw_val}')")
    endif()
endfunction()

_diesel_normalize_tristate(_DIESEL_SKILLS_MODE "${DIESEL_BUILD_SKILLS}" "DIESEL_BUILD_SKILLS")
_diesel_normalize_tristate(_DIESEL_ROS_MODE "${DIESEL_BUILD_ROS}" "DIESEL_BUILD_ROS")

if(_DIESEL_ROS_MODE STREQUAL "ON" AND _DIESEL_SKILLS_MODE STREQUAL "OFF")
    message(FATAL_ERROR "DIESEL_BUILD_ROS=ON requires skill execution; cannot combine with DIESEL_BUILD_SKILLS=OFF")
endif()

# 统一探测一次 ament_cmake，避免 ROS 开启与末尾 ament_package() 重复 find_package
find_package(ament_cmake QUIET)

set(_DIESEL_DO_SKILLS FALSE)
set(_DIESEL_DO_ROS FALSE)
set(_DIESEL_BTCPP_TARGET "")
set(_DIESEL_BT4_REASON "")

if(NOT _DIESEL_SKILLS_MODE STREQUAL "OFF")
    find_package(Threads QUIET)
    find_package(behaviortree_cpp QUIET)
    if(NOT Threads_FOUND)
        set(_DIESEL_BT4_REASON "Threads not found")
    elseif(NOT behaviortree_cpp_FOUND)
        set(_DIESEL_BT4_REASON "behaviortree_cpp (>= 4) package not found")
    elseif(DEFINED behaviortree_cpp_VERSION AND behaviortree_cpp_VERSION VERSION_LESS 4)
        set(_DIESEL_BT4_REASON "behaviortree_cpp version ${behaviortree_cpp_VERSION} < 4 (BehaviorTree.CPP 4 required)")
    else()
        # ROS/ament 安装与独立安装导出的命名空间不同；构建时别名不会自动被安装导出。
        foreach(candidate IN ITEMS behaviortree_cpp::behaviortree_cpp BT::behaviortree_cpp behaviortree_cpp)
            if(TARGET ${candidate})
                set(_DIESEL_BTCPP_TARGET ${candidate})
                break()
            endif()
        endforeach()
        if(NOT _DIESEL_BTCPP_TARGET)
            set(_DIESEL_BT4_REASON
                "behaviortree_cpp was found, but no supported imported target is available (exported: ${behaviortree_cpp_TARGETS})")
        endif()
    endif()

    if(_DIESEL_BTCPP_TARGET)
        set(_DIESEL_DO_SKILLS TRUE)
    elseif(_DIESEL_SKILLS_MODE STREQUAL "ON" OR _DIESEL_ROS_MODE STREQUAL "ON")
        message(FATAL_ERROR "Skill execution requires BehaviorTree.CPP 4: ${_DIESEL_BT4_REASON}")
    elseif(ament_cmake_FOUND)
        message(WARNING
            "Diesel AUTO mode: skipping skill and ROS targets (${_DIESEL_BT4_REASON}); building core + battle_sim only.")
    else()
        message(STATUS
            "Diesel AUTO mode: skipping skill targets (${_DIESEL_BT4_REASON}); building core + battle_sim only.")
    endif()
endif()

if(_DIESEL_ROS_MODE STREQUAL "ON" OR (_DIESEL_ROS_MODE STREQUAL "AUTO" AND _DIESEL_DO_SKILLS))
    if(NOT ament_cmake_FOUND)
        if(_DIESEL_ROS_MODE STREQUAL "ON")
            message(FATAL_ERROR "DIESEL_BUILD_ROS=ON requires ament_cmake (source a ROS 2 setup.bash)")
        endif()
    else()
        set(_DIESEL_ROS_FIND_MODE QUIET)
        if(_DIESEL_ROS_MODE STREQUAL "ON")
            set(_DIESEL_ROS_FIND_MODE REQUIRED)
        endif()
        set(_DIESEL_ROS_MISSING "")
        foreach(ros_pkg IN ITEMS rclcpp ament_index_cpp rosidl_default_generators std_msgs builtin_interfaces)
            find_package(${ros_pkg} ${_DIESEL_ROS_FIND_MODE})
            if(NOT ${ros_pkg}_FOUND)
                list(APPEND _DIESEL_ROS_MISSING ${ros_pkg})
            endif()
        endforeach()
        if(DIESEL_NAV_SOURCE_DIR)
            foreach(ros_nav_pkg IN ITEMS geometry_msgs nav_msgs visualization_msgs)
                find_package(${ros_nav_pkg} ${_DIESEL_ROS_FIND_MODE})
                if(NOT ${ros_nav_pkg}_FOUND)
                    list(APPEND _DIESEL_ROS_MISSING ${ros_nav_pkg})
                endif()
            endforeach()
            # L3 定位消息包为可选依赖：存在时启用 localization/state 与 dynamic_obstacles，
            # 缺失时保持独立 CI 与 /odom 兼容。
            find_package(diesel_localization_ros QUIET)
        endif()
        if(NOT _DIESEL_ROS_MISSING)
            set(_DIESEL_DO_ROS TRUE)
        else()
            message(WARNING
                "Diesel AUTO mode: missing ROS 2 packages (${_DIESEL_ROS_MISSING}); skipping ROS runtime target.")
        endif()
    endif()
endif()

message(STATUS
    "Diesel build config: SKILLS=${_DIESEL_DO_SKILLS} (mode=${_DIESEL_SKILLS_MODE}), ROS=${_DIESEL_DO_ROS} (mode=${_DIESEL_ROS_MODE}), NAV_DIR='${DIESEL_NAV_SOURCE_DIR}'")

if(_DIESEL_DO_ROS)
    enable_language(C)
    rosidl_generate_interfaces(${PROJECT_NAME}
        "msg/PrototypeWorld.msg" "msg/PrototypeDecision.msg"
        DEPENDENCIES std_msgs builtin_interfaces)
endif()

add_library(diesel_decision_core
    src/decision_engine.cpp
    src/defend_point_scorer.cpp
    src/hysteresis.cpp
    src/local_costmap_query.cpp
    src/safety_gate.cpp
    src/skill_layer.cpp
    src/state_estimator.cpp
    src/tactical_layer.cpp
    src/trace_logger.cpp
)
target_compile_features(diesel_decision_core PUBLIC cxx_std_17)
target_include_directories(diesel_decision_core PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

add_executable(diesel_decision_demo examples/decision_demo.cpp)
target_link_libraries(diesel_decision_demo PRIVATE diesel_decision_core)

add_executable(diesel_hysteresis_demo examples/hysteresis_demo.cpp)
target_link_libraries(diesel_hysteresis_demo PRIVATE diesel_decision_core)

add_library(diesel_battle_sim
    src/battle_sim.cpp
)
target_compile_features(diesel_battle_sim PUBLIC cxx_std_17)
target_link_libraries(diesel_battle_sim PUBLIC diesel_decision_core)

add_executable(diesel_battle_sim_cli examples/battle_sim_cli.cpp)
target_link_libraries(diesel_battle_sim_cli PRIVATE diesel_battle_sim)

include(CTest)
if(DIESEL_NAV_SOURCE_DIR)
    if(NOT EXISTS "${DIESEL_NAV_SOURCE_DIR}/include/diesel/nav/nav_engine.hpp")
        message(FATAL_ERROR "DIESEL_NAV_SOURCE_DIR must point to diesel_navigation dev source")
    endif()
    add_library(diesel_decision_nav_core STATIC
        ${DIESEL_NAV_SOURCE_DIR}/src/grid_map.cpp
        ${DIESEL_NAV_SOURCE_DIR}/src/costmap.cpp
        ${DIESEL_NAV_SOURCE_DIR}/src/astar_planner.cpp
        ${DIESEL_NAV_SOURCE_DIR}/src/pursuit_controller.cpp
        ${DIESEL_NAV_SOURCE_DIR}/src/nav_engine.cpp
        ${DIESEL_NAV_SOURCE_DIR}/src/params.cpp
        ${DIESEL_NAV_SOURCE_DIR}/src/regions.cpp)
    # ROS/ament 将适配器构建为共享库时，静态导航对象必须使用位置无关代码。
    set_target_properties(diesel_decision_nav_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
    target_include_directories(diesel_decision_nav_core PUBLIC ${DIESEL_NAV_SOURCE_DIR}/include)
    target_compile_features(diesel_decision_nav_core PUBLIC cxx_std_17)
    # 适配器静态链接进节点，避免安装后依赖未导出的构建目录共享库。
    add_library(diesel_decision_nav_backend STATIC src/diesel_navigation_backend.cpp)
    target_link_libraries(diesel_decision_nav_backend PUBLIC diesel_decision_core diesel_decision_nav_core)
    target_include_directories(diesel_decision_nav_backend PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
    if(BUILD_TESTING)
        add_executable(diesel_nav_backend_test test/diesel_backend_test.cpp)
        target_link_libraries(diesel_nav_backend_test PRIVATE diesel_decision_nav_backend)
        add_test(NAME diesel_nav_backend_test COMMAND diesel_nav_backend_test)
    endif()
endif()
if(BUILD_TESTING)
    add_executable(diesel_decision_test test/decision_test.cpp)
    target_link_libraries(diesel_decision_test PRIVATE diesel_decision_core)
    add_test(NAME diesel_decision_test COMMAND diesel_decision_test)
    add_executable(diesel_hysteresis_test test/hysteresis_test.cpp)
    target_link_libraries(diesel_hysteresis_test PRIVATE diesel_decision_core)
    add_test(NAME diesel_hysteresis_test COMMAND diesel_hysteresis_test)
    add_executable(diesel_state_estimator_test test/state_estimator_test.cpp)
    target_link_libraries(diesel_state_estimator_test PRIVATE diesel_decision_core)
    add_test(NAME diesel_state_estimator_test COMMAND diesel_state_estimator_test)
    add_executable(diesel_defend_point_scorer_test test/defend_point_scorer_test.cpp)
    target_link_libraries(diesel_defend_point_scorer_test PRIVATE diesel_decision_core)
    add_test(NAME diesel_defend_point_scorer_test COMMAND diesel_defend_point_scorer_test)
    add_executable(diesel_local_costmap_query_test test/local_costmap_query_test.cpp)
    target_link_libraries(diesel_local_costmap_query_test PRIVATE diesel_decision_core)
    add_test(NAME diesel_local_costmap_query_test COMMAND diesel_local_costmap_query_test)
    add_executable(diesel_battle_sim_test test/battle_sim_test.cpp)
    target_link_libraries(diesel_battle_sim_test PRIVATE diesel_battle_sim)
    add_test(NAME diesel_battle_sim_test COMMAND diesel_battle_sim_test)
    add_executable(diesel_trace_logger_test test/trace_logger_test.cpp)
    target_link_libraries(diesel_trace_logger_test PRIVATE diesel_battle_sim)
    add_test(NAME diesel_trace_logger_test COMMAND diesel_trace_logger_test)
endif()

if(_DIESEL_DO_SKILLS)
    message(STATUS "Diesel BehaviorTree.CPP target: ${_DIESEL_BTCPP_TARGET}")
    add_library(diesel_decision_skills src/skill_executor.cpp src/mock_navigation.cpp src/failure_recovery.cpp)
    target_link_libraries(diesel_decision_skills PUBLIC diesel_decision_core ${_DIESEL_BTCPP_TARGET})
    add_executable(diesel_patrol_demo examples/patrol_demo.cpp)
    target_link_libraries(diesel_patrol_demo PRIVATE diesel_decision_skills)
    if(BUILD_TESTING)
        add_executable(diesel_patrol_test test/patrol_test.cpp)
        target_link_libraries(diesel_patrol_test PRIVATE diesel_decision_skills)
        add_test(NAME diesel_patrol_test COMMAND diesel_patrol_test
            "${CMAKE_CURRENT_SOURCE_DIR}/behavior_trees/sentry_main.xml")
        add_executable(diesel_failure_recovery_test test/failure_recovery_test.cpp)
        target_link_libraries(diesel_failure_recovery_test PRIVATE diesel_decision_skills)
        add_test(NAME diesel_failure_recovery_test COMMAND diesel_failure_recovery_test
            "${CMAKE_CURRENT_SOURCE_DIR}/behavior_trees/sentry_main.xml")
        add_executable(diesel_all_skills_test test/all_skills_test.cpp)
        target_link_libraries(diesel_all_skills_test PRIVATE diesel_decision_skills)
        add_test(NAME diesel_all_skills_test COMMAND diesel_all_skills_test
            "${CMAKE_CURRENT_SOURCE_DIR}/behavior_trees/sentry_main.xml")
        add_executable(diesel_opening_capture_test test/opening_capture_test.cpp)
        target_link_libraries(diesel_opening_capture_test PRIVATE diesel_decision_skills)
        add_test(NAME diesel_opening_capture_test COMMAND diesel_opening_capture_test
            "${CMAKE_CURRENT_SOURCE_DIR}/behavior_trees/sentry_main.xml")
        add_executable(diesel_central_zone_test test/central_zone_test.cpp)
        target_link_libraries(diesel_central_zone_test PRIVATE diesel_decision_skills)
        add_test(NAME diesel_central_zone_test COMMAND diesel_central_zone_test
            "${CMAKE_CURRENT_SOURCE_DIR}/behavior_trees/sentry_main.xml")
        if(DIESEL_NAV_SOURCE_DIR)
            add_executable(diesel_real_map_integration_test test/real_map_integration_test.cpp)
            target_link_libraries(diesel_real_map_integration_test PRIVATE
                diesel_decision_skills diesel_decision_nav_backend)
            add_test(NAME diesel_real_map_integration_test COMMAND diesel_real_map_integration_test
                "${CMAKE_CURRENT_SOURCE_DIR}/behavior_trees/sentry_main.xml"
                "${DIESEL_NAV_SOURCE_DIR}")
        endif()
    endif()
    if(DIESEL_NAV_SOURCE_DIR)
        add_executable(diesel_real_map_demo examples/real_map_demo.cpp)
        target_link_libraries(diesel_real_map_demo PRIVATE
            diesel_decision_skills diesel_decision_nav_backend)
        target_compile_definitions(diesel_real_map_demo PRIVATE
            DIESEL_DEFAULT_TREE_FILE="${CMAKE_CURRENT_SOURCE_DIR}/behavior_trees/sentry_main.xml"
            DIESEL_DEFAULT_NAV_DIR="${DIESEL_NAV_SOURCE_DIR}")
        install(TARGETS diesel_real_map_demo RUNTIME DESTINATION lib/${PROJECT_NAME})
    endif()
    install(TARGETS diesel_decision_skills EXPORT diesel_decision_targets
        ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
    install(TARGETS diesel_patrol_demo RUNTIME DESTINATION lib/${PROJECT_NAME})
endif()

if(_DIESEL_DO_ROS)
    add_executable(diesel_decision_node src/ros/decision_node.cpp)
    target_link_libraries(diesel_decision_node PRIVATE diesel_decision_skills)
    ament_target_dependencies(diesel_decision_node PUBLIC rclcpp ament_index_cpp)
    if(DIESEL_NAV_SOURCE_DIR)
        target_link_libraries(diesel_decision_node PRIVATE diesel_decision_nav_backend)
        target_compile_definitions(diesel_decision_node PRIVATE DIESEL_HAS_NAV_ENGINE=1)
        ament_target_dependencies(diesel_decision_node PUBLIC geometry_msgs nav_msgs visualization_msgs)
        if(diesel_localization_ros_FOUND)
            # 仅链接 rosidl C++ 消息类型支持目标，避免上游 export_diesel_localization_ros
            # 导出可执行目标或底层建图库导致 CMake 目标校验失败与冗余链接。
            if(TARGET diesel_localization_ros::diesel_localization_ros__rosidl_typesupport_cpp)
                target_compile_definitions(diesel_decision_node PRIVATE DIESEL_HAS_LOCALIZATION_MSGS=1)
                target_link_libraries(diesel_decision_node PRIVATE
                    diesel_localization_ros::diesel_localization_ros__rosidl_typesupport_cpp)
                message(STATUS "Diesel ROS node: diesel_localization_ros enabled (rosidl_typesupport_cpp)")
            else()
                target_compile_definitions(diesel_decision_node PRIVATE DIESEL_HAS_LOCALIZATION_MSGS=1)
                ament_target_dependencies(diesel_decision_node PUBLIC diesel_localization_ros)
                message(STATUS "Diesel ROS node: diesel_localization_ros enabled")
            endif()
        endif()
    endif()
    rosidl_get_typesupport_target(diesel_typesupport ${PROJECT_NAME} "rosidl_typesupport_cpp")
    target_link_libraries(diesel_decision_node PRIVATE ${diesel_typesupport})
    install(TARGETS diesel_decision_node RUNTIME DESTINATION lib/${PROJECT_NAME})
    install(PROGRAMS scripts/mock_world.py DESTINATION lib/${PROJECT_NAME} RENAME diesel_mock_world)
    install(PROGRAMS scripts/assessment_sim_harness.py DESTINATION lib/${PROJECT_NAME} RENAME diesel_assessment_sim)
    install(PROGRAMS scripts/generate_slalom_profile.py DESTINATION lib/${PROJECT_NAME} RENAME diesel_generate_slalom)
    install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
    ament_export_dependencies(rosidl_default_runtime)
endif()

install(DIRECTORY behavior_trees/ DESTINATION share/${PROJECT_NAME}/behavior_trees)
install(DIRECTORY include/ DESTINATION include)
install(TARGETS diesel_decision_core diesel_battle_sim EXPORT diesel_decision_targets
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
)
install(EXPORT diesel_decision_targets
    NAMESPACE diesel_decision::
    DESTINATION share/${PROJECT_NAME}/cmake
)

if(ament_cmake_FOUND)
    if(_DIESEL_DO_SKILLS)
        ament_export_dependencies(Threads behaviortree_cpp)
    endif()
    ament_export_include_directories(include)
    ament_export_targets(diesel_decision_targets HAS_LIBRARY_TARGET)
    ament_package()
endif()
