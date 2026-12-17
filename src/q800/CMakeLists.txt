# mac-phoenix-q800: a Quadra 800 with real hardware, for A/UX (macOS).
# Its own project, because it needs none of the main build's dependencies:
#   cmake -S src/q800 -B build-q800 -G Ninja && cmake --build build-q800 -j4
cmake_minimum_required(VERSION 3.20)
set(CMAKE_OSX_DEPLOYMENT_TARGET 13.0 CACHE STRING "")
project(mac-phoenix-q800 LANGUAGES C CXX OBJCXX)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_OBJCXX_STANDARD 20)
get_filename_component(ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../.. ABSOLUTE)
set(PROJECT_SOURCE_DIR ${ROOT})          # what src/cpu/mame's lists expect
add_subdirectory(${ROOT}/src/cpu/mame mame EXCLUDE_FROM_ALL)
set(PROJECT_SOURCE_DIR ${ROOT})

add_library(q800 STATIC q800.cpp adb.cpp asc.cpp dafb.cpp esp.cpp net.cpp platform_stub.cpp
    pointer.cpp rtc.cpp scc.cpp scsi_disk.cpp sonic.cpp ${ROOT}/src/cpu/core/guest_memory.cpp)
target_include_directories(q800 PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} ${ROOT}/src/cpu/core ${ROOT}/src/common/include)
target_link_libraries(q800 PUBLIC mame_m68k)
# Networking: libslirp and what it needs, linked statically (brew install libslirp).
find_package(PkgConfig)
if(PkgConfig_FOUND)
    pkg_check_modules(SLIRP slirp>=4.9)
endif()
if(SLIRP_FOUND)
    target_compile_definitions(q800 PRIVATE Q800_SLIRP)
    target_include_directories(q800 PRIVATE ${SLIRP_STATIC_INCLUDE_DIRS})
    foreach(lib slirp glib-2.0 intl pcre2-8)
        find_library(LIB_${lib} lib${lib}.a HINTS ${SLIRP_STATIC_LIBRARY_DIRS} REQUIRED)
        target_link_libraries(q800 PUBLIC ${LIB_${lib}})
    endforeach()
    target_link_libraries(q800 PUBLIC resolv iconv "-framework Foundation" "-framework AppKit" "-framework Carbon")
else()
    message(STATUS "libslirp not found: no networking")
endif()

add_executable(mac-phoenix-q800 main.mm)
target_compile_options(mac-phoenix-q800 PRIVATE -fobjc-arc)
target_link_libraries(mac-phoenix-q800 PRIVATE q800 "-framework AppKit" "-framework QuartzCore"
    "-framework AudioToolbox" "-framework CoreGraphics")
