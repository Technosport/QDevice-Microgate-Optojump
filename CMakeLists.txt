cmake_minimum_required(VERSION 3.20)
project(qdevice_optojump LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(QDEVICE_SDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../qdevice-ximu3/third_party/qdevice_sdk" CACHE PATH "Path to Qualisys QDevice SDK")

add_library(optojump_core STATIC
    src/OptoJumpProtocol.cpp
    src/OptoJumpFtdiClient.cpp
    src/RunningMetricsEngine.cpp
    src/OptoJumpSampleBuffer.cpp
)
target_include_directories(optojump_core PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

if (MSVC)
    target_compile_options(optojump_core PRIVATE /W4)
else ()
    target_compile_options(optojump_core PRIVATE -Wall -Wextra -Wpedantic)
endif ()

find_package(Threads REQUIRED)
target_link_libraries(optojump_core PUBLIC Threads::Threads)

enable_testing()
add_executable(optojump_core_tests tests/test_optojump_core.cpp)
target_link_libraries(optojump_core_tests PRIVATE optojump_core)
if (MSVC)
    target_compile_options(optojump_core_tests PRIVATE /W4)
else ()
    target_compile_options(optojump_core_tests PRIVATE -Wall -Wextra -Wpedantic)
endif ()
add_test(NAME optojump_core_tests COMMAND optojump_core_tests)

add_executable(optojump_diag tools/optojump_diag.cpp)
target_link_libraries(optojump_diag PRIVATE optojump_core)
if (MSVC)
    target_compile_options(optojump_diag PRIVATE /W4)
else ()
    target_compile_options(optojump_diag PRIVATE -Wall -Wextra -Wpedantic)
endif ()

add_executable(optojump_reprocess tools/optojump_reprocess.cpp)
target_link_libraries(optojump_reprocess PRIVATE optojump_core)
if (MSVC)
    target_compile_options(optojump_reprocess PRIVATE /W4)
else ()
    target_compile_options(optojump_reprocess PRIVATE -Wall -Wextra -Wpedantic)
endif ()

if (WIN32 AND EXISTS "${QDEVICE_SDK_DIR}/api/qualisys/qdevice-api/qdevice_api.h")
    add_library(qdevice_optojump SHARED src/QDeviceOptoJumpPlugin.cpp)
    target_include_directories(qdevice_optojump PRIVATE "${QDEVICE_SDK_DIR}/api")
    target_link_libraries(qdevice_optojump PRIVATE optojump_core Advapi32)
    if (MSVC)
        target_compile_options(qdevice_optojump PRIVATE /W4)
    else ()
        target_compile_options(qdevice_optojump PRIVATE -Wall -Wextra -Wpedantic)
    endif ()
    if (EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/assets/qdevice_optojump.png")
        add_custom_command(TARGET qdevice_optojump POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "${CMAKE_CURRENT_SOURCE_DIR}/assets/qdevice_optojump.png"
                "$<TARGET_FILE_DIR:qdevice_optojump>/qdevice_optojump.png"
        )
    endif ()
endif ()
