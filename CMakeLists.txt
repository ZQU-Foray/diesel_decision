cmake_minimum_required(VERSION 3.16)
project(foray_decision VERSION 0.1.0 LANGUAGES CXX)

add_library(foray_decision_core
    src/decision_engine.cpp
    src/hysteresis.cpp
    src/safety_gate.cpp
    src/skill_layer.cpp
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
if(BUILD_TESTING)
    add_executable(foray_decision_test test/decision_test.cpp)
    target_link_libraries(foray_decision_test PRIVATE foray_decision_core)
    add_test(NAME foray_decision_test COMMAND foray_decision_test)
    add_executable(foray_hysteresis_test test/hysteresis_test.cpp)
    target_link_libraries(foray_hysteresis_test PRIVATE foray_decision_core)
    add_test(NAME foray_hysteresis_test COMMAND foray_hysteresis_test)
endif()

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
    ament_export_include_directories(include)
    ament_export_targets(foray_decision_targets HAS_LIBRARY_TARGET)
    ament_package()
endif()
