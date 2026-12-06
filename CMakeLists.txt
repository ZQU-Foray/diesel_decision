cmake_minimum_required(VERSION 3.16)
project(foray_decision VERSION 0.1.0 LANGUAGES CXX)

option(FORAY_BUILD_SKILLS "Build BehaviorTree.CPP patrol execution prototype" OFF)
option(FORAY_BUILD_ROS "Build prototype ROS runtime and local messages" OFF)
set(DIESEL_NAV_SOURCE_DIR "" CACHE PATH "diesel_navigation dev source for optional in-process adapter")
if(FORAY_BUILD_ROS)
    set(FORAY_BUILD_SKILLS ON)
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

add_library(foray_decision_core
    src/decision_engine.cpp
    src/hysteresis.cpp
    src/safety_gate.cpp
    src/skill_layer.cpp
    src/state_estimator.cpp
    src/tactical_layer.cpp
)
target_compile_features(foray_decision_core PUBLIC cxx_std_17)
target_include_directories(foray_decision_core PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

add_executable(foray_decision_demo examples/decision_demo.cpp)
target_link_libraries(foray_decision_demo PRIVATE foray_decision_core)

add_executable(foray_hysteresis_demo examples/hysteresis_demo.cpp)
target_link_libraries(foray_hysteresis_demo PRIVATE foray_decision_core)

include(CTest)
if(DIESEL_NAV_SOURCE_DIR)
    if(NOT EXISTS "${DIESEL_NAV_SOURCE_DIR}/include/diesel/nav/nav_engine.hpp")
        message(FATAL_ERROR "DIESEL_NAV_SOURCE_DIR must point to diesel_navigation dev source")
    endif()
    add_library(foray_diesel_navigation STATIC
        ${DIESEL_NAV_SOURCE_DIR}/src/grid_map.cpp
        ${DIESEL_NAV_SOURCE_DIR}/src/costmap.cpp
        ${DIESEL_NAV_SOURCE_DIR}/src/astar_planner.cpp
        ${DIESEL_NAV_SOURCE_DIR}/src/pursuit_controller.cpp
        ${DIESEL_NAV_SOURCE_DIR}/src/nav_engine.cpp
        ${DIESEL_NAV_SOURCE_DIR}/src/params.cpp
        ${DIESEL_NAV_SOURCE_DIR}/src/regions.cpp)
    # ROS/ament 将适配器构建为共享库时，静态导航对象必须使用位置无关代码。
    set_target_properties(foray_diesel_navigation PROPERTIES POSITION_INDEPENDENT_CODE ON)
    target_include_directories(foray_diesel_navigation PUBLIC ${DIESEL_NAV_SOURCE_DIR}/include)
    target_compile_features(foray_diesel_navigation PUBLIC cxx_std_17)
    # 适配器静态链接进节点，避免安装后依赖未导出的构建目录共享库。
    add_library(foray_diesel_backend STATIC src/diesel_navigation_backend.cpp)
    target_link_libraries(foray_diesel_backend PUBLIC foray_decision_core foray_diesel_navigation)
    target_include_directories(foray_diesel_backend PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
    if(BUILD_TESTING)
        add_executable(foray_diesel_backend_test test/diesel_backend_test.cpp)
        target_link_libraries(foray_diesel_backend_test PRIVATE foray_diesel_backend)
        add_test(NAME foray_diesel_backend_test COMMAND foray_diesel_backend_test)
    endif()
endif()
if(BUILD_TESTING)
    add_executable(foray_decision_test test/decision_test.cpp)
    target_link_libraries(foray_decision_test PRIVATE foray_decision_core)
    add_test(NAME foray_decision_test COMMAND foray_decision_test)
    add_executable(foray_hysteresis_test test/hysteresis_test.cpp)
    target_link_libraries(foray_hysteresis_test PRIVATE foray_decision_core)
    add_test(NAME foray_hysteresis_test COMMAND foray_hysteresis_test)
    add_executable(foray_state_estimator_test test/state_estimator_test.cpp)
    target_link_libraries(foray_state_estimator_test PRIVATE foray_decision_core)
    add_test(NAME foray_state_estimator_test COMMAND foray_state_estimator_test)
endif()

if(FORAY_BUILD_SKILLS)
    find_package(Threads REQUIRED)
    find_package(behaviortree_cpp REQUIRED)
    if(DEFINED behaviortree_cpp_VERSION AND behaviortree_cpp_VERSION VERSION_LESS 4)
        message(FATAL_ERROR "Skill execution requires BehaviorTree.CPP 4")
    endif()
    # ROS/ament 安装与独立安装导出的命名空间不同；构建时别名不会自动被安装导出。
    set(FORAY_BTCPP_TARGET "")
    foreach(candidate IN ITEMS behaviortree_cpp::behaviortree_cpp BT::behaviortree_cpp behaviortree_cpp)
        if(TARGET ${candidate})
            set(FORAY_BTCPP_TARGET ${candidate})
            break()
        endif()
    endforeach()
    if(NOT FORAY_BTCPP_TARGET)
        message(FATAL_ERROR
            "behaviortree_cpp was found, but no supported imported target is available. "
            "Exported targets: ${behaviortree_cpp_TARGETS}")
    endif()
    message(STATUS "Foray BehaviorTree.CPP target: ${FORAY_BTCPP_TARGET}")
    add_library(foray_decision_skills src/skill_executor.cpp src/mock_navigation.cpp src/failure_recovery.cpp)
    target_link_libraries(foray_decision_skills PUBLIC foray_decision_core ${FORAY_BTCPP_TARGET})
    add_executable(foray_patrol_demo examples/patrol_demo.cpp)
    target_link_libraries(foray_patrol_demo PRIVATE foray_decision_skills)
    if(BUILD_TESTING)
        add_executable(foray_patrol_test test/patrol_test.cpp)
        target_link_libraries(foray_patrol_test PRIVATE foray_decision_skills)
        add_test(NAME foray_patrol_test COMMAND foray_patrol_test
            "${CMAKE_CURRENT_SOURCE_DIR}/behavior_trees/sentry_main.xml")
    endif()
    if(BUILD_TESTING)
        add_executable(foray_failure_recovery_test test/failure_recovery_test.cpp)
        target_link_libraries(foray_failure_recovery_test PRIVATE foray_decision_skills)
        add_test(NAME foray_failure_recovery_test COMMAND foray_failure_recovery_test
            "${CMAKE_CURRENT_SOURCE_DIR}/behavior_trees/sentry_main.xml")
        add_executable(foray_all_skills_test test/all_skills_test.cpp)
        target_link_libraries(foray_all_skills_test PRIVATE foray_decision_skills)
        add_test(NAME foray_all_skills_test COMMAND foray_all_skills_test
            "${CMAKE_CURRENT_SOURCE_DIR}/behavior_trees/sentry_main.xml")
        add_executable(foray_opening_capture_test test/opening_capture_test.cpp)
        target_link_libraries(foray_opening_capture_test PRIVATE foray_decision_skills)
        add_test(NAME foray_opening_capture_test COMMAND foray_opening_capture_test
            "${CMAKE_CURRENT_SOURCE_DIR}/behavior_trees/sentry_main.xml")
        add_executable(foray_central_zone_test test/central_zone_test.cpp)
        target_link_libraries(foray_central_zone_test PRIVATE foray_decision_skills)
        add_test(NAME foray_central_zone_test COMMAND foray_central_zone_test
            "${CMAKE_CURRENT_SOURCE_DIR}/behavior_trees/sentry_main.xml")
    endif()
    install(TARGETS foray_decision_skills EXPORT foray_decision_targets
        ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
    install(TARGETS foray_patrol_demo RUNTIME DESTINATION lib/${PROJECT_NAME})
endif()

if(FORAY_BUILD_ROS)
    add_executable(foray_decision_node src/ros/decision_node.cpp)
    target_link_libraries(foray_decision_node PRIVATE foray_decision_skills)
    ament_target_dependencies(foray_decision_node PUBLIC rclcpp ament_index_cpp)
    if(DIESEL_NAV_SOURCE_DIR)
        target_link_libraries(foray_decision_node PRIVATE foray_diesel_backend)
        target_compile_definitions(foray_decision_node PRIVATE FORAY_HAS_DIESEL=1)
        ament_target_dependencies(foray_decision_node PUBLIC geometry_msgs nav_msgs)
    endif()
    rosidl_get_typesupport_target(foray_typesupport ${PROJECT_NAME} "rosidl_typesupport_cpp")
    target_link_libraries(foray_decision_node PRIVATE ${foray_typesupport})
    install(TARGETS foray_decision_node RUNTIME DESTINATION lib/${PROJECT_NAME})
    install(PROGRAMS scripts/mock_world.py DESTINATION lib/${PROJECT_NAME} RENAME foray_mock_world)
    install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
    ament_export_dependencies(rosidl_default_runtime)
endif()

install(DIRECTORY behavior_trees/ DESTINATION share/${PROJECT_NAME}/behavior_trees)
install(DIRECTORY include/ DESTINATION include)
install(TARGETS foray_decision_core EXPORT foray_decision_targets
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
)
install(EXPORT foray_decision_targets
    NAMESPACE foray_decision::
    DESTINATION share/${PROJECT_NAME}/cmake
)

find_package(ament_cmake QUIET)
if(ament_cmake_FOUND)
    if(FORAY_BUILD_SKILLS)
        ament_export_dependencies(Threads behaviortree_cpp)
    endif()
    ament_export_include_directories(include)
    ament_export_targets(foray_decision_targets HAS_LIBRARY_TARGET)
    ament_package()
endif()
