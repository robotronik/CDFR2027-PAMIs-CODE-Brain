cmake_minimum_required(VERSION 3.24)
project(brain_tests CXX)

set(CMAKE_CXX_STANDARD 17)
enable_testing()
include(cmake/dependencies.cmake)
include(GoogleTest)

# protocol.cpp and ota_push.cpp have no IDF includes, so they build on the host
add_executable(test_protocol test_protocol.cpp ../components/control_link/src/protocol.cpp)
target_include_directories(test_protocol PRIVATE ../components/control_link/include)
target_link_libraries(test_protocol GTest::gtest_main)
gtest_discover_tests(test_protocol)

add_executable(test_ota_push test_ota_push.cpp ../components/control_link/src/protocol.cpp
                             ../components/control_link/src/ota_push.cpp)
target_include_directories(test_ota_push PRIVATE ../components/control_link/include)
target_link_libraries(test_ota_push GTest::gtest_main)
# A missing timeout in pushImage shows up as a hang
gtest_discover_tests(test_ota_push PROPERTIES TIMEOUT 10)

add_executable(test_shared test_shared.cpp)
target_include_directories(test_shared PRIVATE ../components/pami/include)
target_link_libraries(test_shared GTest::gtest_main)
gtest_discover_tests(test_shared)

# match.cpp and identity.cpp have no IDF includes either
add_executable(test_logic test_match.cpp test_identity.cpp ../components/logic/src/match.cpp
                          ../components/logic/src/identity.cpp)
target_include_directories(test_logic PRIVATE ../components/logic/include ../components/pami/include)
target_link_libraries(test_logic GTest::gtest_main)
gtest_discover_tests(test_logic)
