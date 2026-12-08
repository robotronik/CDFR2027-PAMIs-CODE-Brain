cmake_minimum_required(VERSION 3.24)
project(brain_tests CXX)

set(CMAKE_CXX_STANDARD 17)
enable_testing()
include(cmake/dependencies.cmake)
include(GoogleTest)

# protocol.cpp and otaPush.cpp have no IDF includes, so they build on the host
add_executable(testProtocol testProtocol.cpp ../components/controlLink/src/protocol.cpp)
target_include_directories(testProtocol PRIVATE ../components/controlLink/include)
target_link_libraries(testProtocol GTest::gtest_main)
gtest_discover_tests(testProtocol)

add_executable(testOtaPush testOtaPush.cpp ../components/controlLink/src/protocol.cpp
                           ../components/controlLink/src/otaPush.cpp)
target_include_directories(testOtaPush PRIVATE ../components/controlLink/include)
target_link_libraries(testOtaPush GTest::gtest_main)
# A missing timeout in pushImage shows up as a hang
gtest_discover_tests(testOtaPush PROPERTIES TIMEOUT 10)

add_executable(testShared testShared.cpp)
target_include_directories(testShared PRIVATE ../components/pami/include)
target_link_libraries(testShared GTest::gtest_main)
gtest_discover_tests(testShared)

# match.cpp, identity.cpp and Role.cpp have no IDF includes either
add_executable(testLogic testMatch.cpp testIdentity.cpp testRole.cpp ../components/logic/src/match.cpp
                         ../components/logic/src/identity.cpp ../components/logic/src/Role.cpp)
target_include_directories(testLogic PRIVATE ../components/logic/include ../components/pami/include)
target_link_libraries(testLogic GTest::gtest_main)
gtest_discover_tests(testLogic)

# scan.cpp has no IDF includes
add_executable(testLidar testLidar.cpp ../components/lidar/src/scan.cpp)
target_include_directories(testLidar PRIVATE ../components/lidar/include ../components/pami/include)
target_link_libraries(testLidar GTest::gtest_main)
gtest_discover_tests(testLidar)
