cmake_minimum_required(VERSION 3.14)
project(hebi_motor_test VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ── HEBI SDK (provides the 'hebi' imported target) ──────────────────────────
add_subdirectory(hebi-cpp/hebi)

# ── HEBI C++ source files (these wrap the C API into C++ classes) ───────────
set(HEBI_CPP_SOURCES
    hebi-cpp/src/command.cpp
    hebi-cpp/src/feedback.cpp
    hebi-cpp/src/group.cpp
    hebi-cpp/src/group_command.cpp
    hebi-cpp/src/group_feedback.cpp
    hebi-cpp/src/group_info.cpp
    hebi-cpp/src/info.cpp
    hebi-cpp/src/log_file.cpp
    hebi-cpp/src/lookup.cpp
    hebi-cpp/src/mac_address.cpp
    hebi-cpp/src/message_helpers.cpp
    hebi-cpp/src/version.cpp
)

# ──  sources ─────────────────────────────────────────────────────────────
set(YOUR_SOURCES
    src/SafetyWrapper.cpp
    src/Logger.cpp
    src/MotorInterface.cpp
)

# ── Shared include dirs ───────────────────────────────────────────────────────
set(ALL_INCLUDES
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/hebi-cpp/src
    ${CMAKE_SOURCE_DIR}/hebi-cpp/hebi/include
)

# ── Helper function: build one test executable ───────────────────────────────
function(add_test_exe TARGET_NAME SOURCE_FILE)
    add_executable(${TARGET_NAME}
        ${SOURCE_FILE}
        ${YOUR_SOURCES}
        ${HEBI_CPP_SOURCES}
    )
    target_include_directories(${TARGET_NAME} PRIVATE ${ALL_INCLUDES})
    target_link_libraries(${TARGET_NAME} PRIVATE hebi)

    # Copy hebi.dll next to the exe after build
    add_custom_command(TARGET ${TARGET_NAME} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${CMAKE_SOURCE_DIR}/hebi-cpp/hebi/lib/win_x64/hebi.dll"
            "$<TARGET_FILE_DIR:${TARGET_NAME}>"
        COMMENT "Copying hebi.dll -> ${TARGET_NAME}"
    )
endfunction()

# ── Test executables ──────────────────────────────────────────────────────────
add_test_exe(test_cogging    tests/test_cogging.cpp)
add_test_exe(test_torque     tests/test_torque.cpp)
add_test_exe(test_friction   tests/test_friction.cpp)
add_test_exe(test_bandwidth  tests/test_bandwidth.cpp)

# ── Deploy executable ─────────────────────────────────────────────────────────
add_executable(motor_test
    deploy/main.cpp
    ${YOUR_SOURCES}
    ${HEBI_CPP_SOURCES}
)
target_include_directories(motor_test PRIVATE ${ALL_INCLUDES})
target_link_libraries(motor_test PRIVATE hebi)
add_custom_command(TARGET motor_test POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${CMAKE_SOURCE_DIR}/hebi-cpp/hebi/lib/win_x64/hebi.dll"
        "$<TARGET_FILE_DIR:motor_test>"
    COMMENT "Copying hebi.dll -> motor_test"
)