cmake_minimum_required(VERSION 3.16)
project(diesel_decision VERSION 0.1.0 LANGUAGES CXX)

option(DIESEL_BUILD_SKILLS "Build BehaviorTree.CPP skill execution layer" OFF)
option(DIESEL_BUILD_ROS "Build prototype ROS runtime and local messages" OFF)
set(DIESEL_NAV_SOURCE_DIR "" CACHE PATH "diesel_navigation dev source for optional in-process adapter")
if(DIESEL_BUILD_ROS)
    set(DIESEL_BUILD_SKILLS ON)
    enable_language(C)
    find_package(ament_cmake REQUIRED)
    find_package(rclcpp REQUIRED)
    find_package(ament_index_cpp REQUIRED)
    find_package(rosidl_default_generators REQUIRED)
    find_package(std_msgs REQUIRED)
    find_package(builtin_interfaces REQUIRED)
    if(DIESEL_NAV_SOURCE_DIR)
        find_package(geometry_msgs REQUIRED)
        find_package(nav_msgs REQUIRED)
    endif()
    rosidl_generate_interfaces(${PROJECT_NAME}
        "msg/PrototypeWorld.msg" "msg/PrototypeDecision.msg"
        DEPENDENCIES std_msgs builtin_interfaces)
endif()

add_library(diesel_decision_core
    src/decision_engine.cpp
    src/defend_point_scorer.cpp
    src/hysteresis.cpp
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
    add_executable(diesel_battle_sim_test test/battle_sim_test.cpp)
    target_link_libraries(diesel_battle_sim_test PRIVATE diesel_battle_sim)
    add_test(NAME diesel_battle_sim_test COMMAND diesel_battle_sim_test)
    add_executable(diesel_trace_logger_test test/trace_logger_test.cpp)
    target_link_libraries(diesel_trace_logger_test PRIVATE diesel_battle_sim)
    add_test(NAME diesel_trace_logger_test COMMAND diesel_trace_logger_test)
endif()

if(DIESEL_BUILD_SKILLS)
    find_package(Threads REQUIRED)
    find_package(behaviortree_cpp REQUIRED)
    if(DEFINED behaviortree_cpp_VERSION AND behaviortree_cpp_VERSION VERSION_LESS 4)
        message(FATAL_ERROR "Skill execution requires BehaviorTree.CPP 4")
    endif()
    # ROS/ament 安装与独立安装导出的命名空间不同；构建时别名不会自动被安装导出。
    set(DIESEL_BTCPP_TARGET "")
    foreach(candidate IN ITEMS behaviortree_cpp::behaviortree_cpp BT::behaviortree_cpp behaviortree_cpp)
        if(TARGET ${candidate})
            set(DIESEL_BTCPP_TARGET ${candidate})
            break()
        endif()
    endforeach()
    if(NOT DIESEL_BTCPP_TARGET)
        message(FATAL_ERROR
            "behaviortree_cpp was found, but no supported imported target is available. "
            "Exported targets: ${behaviortree_cpp_TARGETS}")
    endif()
    message(STATUS "Diesel BehaviorTree.CPP target: ${DIESEL_BTCPP_TARGET}")
    add_library(diesel_decision_skills src/skill_executor.cpp src/mock_navigation.cpp src/failure_recovery.cpp)
    target_link_libraries(diesel_decision_skills PUBLIC diesel_decision_core ${DIESEL_BTCPP_TARGET})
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

if(DIESEL_BUILD_ROS)
    add_executable(diesel_decision_node src/ros/decision_node.cpp)
    target_link_libraries(diesel_decision_node PRIVATE diesel_decision_skills)
    ament_target_dependencies(diesel_decision_node PUBLIC rclcpp ament_index_cpp)
    if(DIESEL_NAV_SOURCE_DIR)
        target_link_libraries(diesel_decision_node PRIVATE diesel_decision_nav_backend)
        target_compile_definitions(diesel_decision_node PRIVATE DIESEL_HAS_NAV_ENGINE=1)
        ament_target_dependencies(diesel_decision_node PUBLIC geometry_msgs nav_msgs)
    endif()
    rosidl_get_typesupport_target(diesel_typesupport ${PROJECT_NAME} "rosidl_typesupport_cpp")
    target_link_libraries(diesel_decision_node PRIVATE ${diesel_typesupport})
    install(TARGETS diesel_decision_node RUNTIME DESTINATION lib/${PROJECT_NAME})
    install(PROGRAMS scripts/mock_world.py DESTINATION lib/${PROJECT_NAME} RENAME diesel_mock_world)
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

find_package(ament_cmake QUIET)
if(ament_cmake_FOUND)
    if(DIESEL_BUILD_SKILLS)
        ament_export_dependencies(Threads behaviortree_cpp)
    endif()
    ament_export_include_directories(include)
    ament_export_targets(diesel_decision_targets HAS_LIBRARY_TARGET)
    ament_package()
endif()
