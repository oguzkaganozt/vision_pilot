# GoogleTest: the installed one, or else the same release fetched, as Eigen is
# for a plain CMake build (the standalone CI build has none installed).
find_package(GTest QUIET)
if(NOT GTest_FOUND)
    include(FetchContent)
    FetchContent_Declare(
            googletest
            GIT_REPOSITORY https://github.com/google/googletest.git
            GIT_TAG v1.14.0
            GIT_SHALLOW TRUE
    )
    set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
    set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(googletest)
endif()

# The longitudinal planner is compiled in directly: the planning library also
# holds the lateral MPC, which needs Ipopt, and this test needs neither.
add_executable(test_trajectory_generator
        test_trajectory_generator.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/../../../modules/safety_guardian/planning/src/longitudinal_planning.cpp
)

target_include_directories(test_trajectory_generator
        PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../../../modules/safety_guardian/planning/include
)

target_link_libraries(test_trajectory_generator
        PRIVATE
        trajectory
        GTest::gtest_main
)

include(GoogleTest)
gtest_discover_tests(test_trajectory_generator)
