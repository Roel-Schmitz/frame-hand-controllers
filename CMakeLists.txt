cmake_minimum_required(VERSION 3.16)
project(FrameHandsController VERSION 0.2.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# Fetch pinned OpenVR v2.15.6 SDK headers/binaries if not already cached
set(OPENVR_COMMIT "0924064316de3effbcd1acf1e309182a2deb1c05")
set(OPENVR_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/openvr")
file(MAKE_DIRECTORY "${OPENVR_DIR}/headers")

foreach(HDR openvr.h openvr_driver.h openvr_capi.h)
    if(NOT EXISTS "${OPENVR_DIR}/headers/${HDR}")
        message(STATUS "Downloading OpenVR header ${HDR}...")
        file(DOWNLOAD
            "https://raw.githubusercontent.com/ValveSoftware/openvr/${OPENVR_COMMIT}/headers/${HDR}"
            "${OPENVR_DIR}/headers/${HDR}"
            STATUS DL_STATUS)
    endif()
endforeach()

if(WIN32)
    file(MAKE_DIRECTORY "${OPENVR_DIR}/lib/win64" "${OPENVR_DIR}/bin/win64")
    if(NOT EXISTS "${OPENVR_DIR}/lib/win64/openvr_api.lib")
        file(DOWNLOAD
            "https://raw.githubusercontent.com/ValveSoftware/openvr/${OPENVR_COMMIT}/lib/win64/openvr_api.lib"
            "${OPENVR_DIR}/lib/win64/openvr_api.lib")
    endif()
    if(NOT EXISTS "${OPENVR_DIR}/bin/win64/openvr_api.dll")
        file(DOWNLOAD
            "https://raw.githubusercontent.com/ValveSoftware/openvr/${OPENVR_COMMIT}/bin/win64/openvr_api.dll"
            "${OPENVR_DIR}/bin/win64/openvr_api.dll")
    endif()
    set(OPENVR_API_LIB "${OPENVR_DIR}/lib/win64/openvr_api.lib")
    set(PLATFORM_SOCK_LIBS ws2_32)
    set(DRIVER_BIN_SUBDIR "win64")
    add_compile_definitions(_CRT_SECURE_NO_WARNINGS NOMINMAX WIN32_LEAN_AND_MEAN)
else()
    if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
        set(DRIVER_BIN_SUBDIR "linuxarm64")
        file(MAKE_DIRECTORY "${OPENVR_DIR}/bin/linuxarm64")
        if(EXISTS "/opt/steamvr/bin/linuxarm64/libopenvr_api.so")
            set(OPENVR_API_LIB "/opt/steamvr/bin/linuxarm64/libopenvr_api.so")
        else()
            if(NOT EXISTS "${OPENVR_DIR}/bin/linuxarm64/libopenvr_api.so")
                file(DOWNLOAD
                    "https://raw.githubusercontent.com/ValveSoftware/openvr/${OPENVR_COMMIT}/bin/linuxarm64/libopenvr_api.so"
                    "${OPENVR_DIR}/bin/linuxarm64/libopenvr_api.so")
            endif()
            set(OPENVR_API_LIB "${OPENVR_DIR}/bin/linuxarm64/libopenvr_api.so")
        endif()
    else()
        set(DRIVER_BIN_SUBDIR "linux64")
        file(MAKE_DIRECTORY "${OPENVR_DIR}/bin/linux64")
        if(NOT EXISTS "${OPENVR_DIR}/bin/linux64/libopenvr_api.so")
            file(DOWNLOAD
                "https://raw.githubusercontent.com/ValveSoftware/openvr/${OPENVR_COMMIT}/bin/linux64/libopenvr_api.so"
                "${OPENVR_DIR}/bin/linux64/libopenvr_api.so")
        endif()
        set(OPENVR_API_LIB "${OPENVR_DIR}/bin/linux64/libopenvr_api.so")
    endif()
    set(PLATFORM_SOCK_LIBS pthread dl)
endif()

# 1. Pure C++17 Cross-Platform Core Library (Aim, Pinch Stabilization, Gestures, Router, Dorsal UI, Blink Hook)
add_library(fh_controller_core STATIC
    controller/core/aim_stabilizer.cpp
    controller/core/gesture_engine.cpp
    controller/core/controller_router.cpp
    controller/core/dorsal_hit_test.cpp
    controller/core/eye_blink_hook.cpp
    controller/core/fh_settings.cpp
)
target_include_directories(fh_controller_core PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/controller"
    "${CMAKE_CURRENT_SOURCE_DIR}/hands/include"
)

# 2. Core Unit Test Suite (runs offline with zero OpenVR runtime required)
enable_testing()
add_executable(fh_core_tests
    controller/tests/core_tests.cpp
)
target_link_libraries(fh_core_tests PRIVATE fh_controller_core ${PLATFORM_SOCK_LIBS})
add_test(NAME fh_core_tests COMMAND fh_core_tests)

# 3. OpenVR Virtual Controller Server Driver (driver_framehands.dll / driver_framehands.so)
add_library(driver_framehands SHARED
    controller/driver/driver_provider.cpp
    controller/driver/virtual_controller.cpp
    controller/driver/physical_mute_hook.cpp
)
target_include_directories(driver_framehands PRIVATE "${OPENVR_DIR}/headers")
target_link_libraries(driver_framehands PRIVATE fh_controller_core ${PLATFORM_SOCK_LIBS})
set_target_properties(driver_framehands PROPERTIES
    PREFIX ""
    OUTPUT_NAME "driver_framehands"
    LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/framehands_driver/bin/${DRIVER_BIN_SUBDIR}"
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/framehands_driver/bin/${DRIVER_BIN_SUBDIR}"
)
if(NOT WIN32 AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_link_options(driver_framehands PRIVATE -static-libstdc++ -static-libgcc)
endif()

# Copy driver manifest and resources into packageable OpenVR driver directory
add_custom_command(TARGET driver_framehands POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory
        "${CMAKE_CURRENT_SOURCE_DIR}/controller/driver/resources"
        "${CMAKE_BINARY_DIR}/framehands_driver"
)

# 4. SteamVR Dashboard Settings & Back-of-Hand Virtual Buttons Overlay
add_executable(framehands-overlay
    controller/overlay/overlay_main.cpp
)
target_include_directories(framehands-overlay PRIVATE
    "${OPENVR_DIR}/headers"
    "${CMAKE_CURRENT_SOURCE_DIR}/dashboard"
)
target_link_libraries(framehands-overlay PRIVATE fh_controller_core "${OPENVR_API_LIB}" ${PLATFORM_SOCK_LIBS})
if(WIN32)
    add_custom_command(TARGET framehands-overlay POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${OPENVR_DIR}/bin/win64/openvr_api.dll"
            "$<TARGET_FILE_DIR:framehands-overlay>/openvr_api.dll"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${CMAKE_CURRENT_SOURCE_DIR}/dashboard/assets/InterVariable.ttf"
            "$<TARGET_FILE_DIR:framehands-overlay>/InterVariable.ttf"
    )
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
    target_link_options(framehands-overlay PRIVATE "-Wl,-rpath,/opt/steamvr/bin/linuxarm64")
endif()

# 5. Desktop Hand-Tracking Simulator / Test Feeder
add_executable(fh-sim
    controller/tools/fh_sim.cpp
)
target_link_libraries(fh-sim PRIVATE fh_controller_core ${PLATFORM_SOCK_LIBS})

# 6. Native Linux / SteamOS ARM64 SHM-to-UDP Bridge Daemon
if(NOT WIN32)
    add_executable(fh-bridge
        controller/bridge/fh_bridge.cpp
    )
    target_link_libraries(fh-bridge PRIVATE fh_controller_core ${PLATFORM_SOCK_LIBS})
endif()
