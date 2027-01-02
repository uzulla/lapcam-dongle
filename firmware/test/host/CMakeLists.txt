# Host-side unit tests for the protocol code (RaceBox parser, OBD poller, the lapcam API answers), using the Unity bundled with ESP-IDF:
#   cmake -S test/host -B test/host/build && cmake --build test/host/build
#   test/host/build/test_racebox && test/host/build/test_obd && test/host/build/test_cam
cmake_minimum_required(VERSION 3.22)
project(lapcam_dongle_host_test C CXX)
set(CMAKE_CXX_STANDARD 20)

set(UNITY_DIR $ENV{IDF_PATH}/components/unity/unity/src)
set(COMPONENTS ${CMAKE_CURRENT_LIST_DIR}/../../components)

add_executable(test_racebox test_racebox.cpp ${COMPONENTS}/racebox/racebox.cpp ${UNITY_DIR}/unity.c)
target_include_directories(test_racebox PRIVATE ${COMPONENTS}/racebox/include ${UNITY_DIR})
target_compile_options(test_racebox PRIVATE -Wall)

add_executable(test_obd test_obd.cpp ${COMPONENTS}/obd/obd.cpp ${COMPONENTS}/obd/signals.cpp ${COMPONENTS}/obd/fuel.cpp ${UNITY_DIR}/unity.c)
target_include_directories(test_obd PRIVATE ${COMPONENTS}/obd/include ${UNITY_DIR})
target_compile_options(test_obd PRIVATE -Wall)

add_executable(test_cam test_cam.cpp ${UNITY_DIR}/unity.c)
target_include_directories(test_cam PRIVATE ${CMAKE_CURRENT_LIST_DIR}/../../main ${UNITY_DIR})
target_compile_options(test_cam PRIVATE -Wall)
