cmake_minimum_required(VERSION 3.24)
project(brain_tests CXX)

set(CMAKE_CXX_STANDARD 20)
enable_testing()
include(cmake/dependencies.cmake)
include(GoogleTest)

# Only files with no IDF includes are built here
include_directories(../components/pami/include ../components/controlLink/include ../components/logic/include
                    ../components/lidar/include ../components/pathfinding/include
                    ../components/mastLink/include)
link_libraries(GTest::gtest_main)

function(add_host_test name)
    add_executable(${name} ${ARGN})
    # A hang (e.g. a missing timeout in pushImage) fails instead of blocking ctest
    gtest_discover_tests(${name} PROPERTIES TIMEOUT 10)
endfunction()

add_host_test(testProtocol testProtocol.cpp ../components/controlLink/src/protocol.cpp)
add_host_test(testOtaPush testOtaPush.cpp ../components/controlLink/src/protocol.cpp
              ../components/controlLink/src/otaPush.cpp)
add_host_test(testShared testShared.cpp)
add_host_test(testLogic testMatch.cpp testIdentity.cpp testRole.cpp ../components/logic/src/match.cpp
              ../components/logic/src/identity.cpp ../components/logic/src/Role.cpp)
add_host_test(testRoles testAttacker.cpp testDefender.cpp testStrategy.cpp ../components/logic/src/match.cpp
              ../components/logic/src/identity.cpp ../components/logic/src/Role.cpp
              ../components/logic/src/Attacker.cpp ../components/logic/src/Defender.cpp
              ../components/pami/src/Pami.cpp)
add_host_test(testLidar testLidar.cpp ../components/lidar/src/scan.cpp)
add_host_test(testPath testPath.cpp)
add_host_test(testMastLink testMastLink.cpp ../components/mastLink/src/protocol.cpp)
add_host_test(testFusion testFusion.cpp ../components/lidar/src/scan.cpp ../components/pathfinding/src/path.cpp
              ../components/logic/src/match.cpp ../components/pami/src/Pami.cpp)
