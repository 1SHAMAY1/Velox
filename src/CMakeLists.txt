# Velox Source

# Collect sources (globally for now, can be explicit later)
file(GLOB_RECURSE VELOX_SOURCES 
    "core/*.cpp" "core/*.h"
    "math/*.cpp" "math/*.h"
    "physics/*.cpp" "physics/*.h"
    "physics3d/*.cpp" "physics3d/*.h"
    "api/*.cpp" "api/*.h"
)

add_library(Velox STATIC ${VELOX_SOURCES})
add_library(Velox::Velox ALIAS Velox)

find_package(Threads REQUIRED)
target_link_libraries(Velox PUBLIC Threads::Threads)

# Include directories
target_include_directories(Velox
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../include>
        $<INSTALL_INTERFACE:include>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}/core
        ${CMAKE_CURRENT_SOURCE_DIR}/math
        ${CMAKE_CURRENT_SOURCE_DIR}/physics
        ${CMAKE_CURRENT_SOURCE_DIR}/physics3d
        ${CMAKE_CURRENT_SOURCE_DIR}/api
)

target_compile_features(Velox PRIVATE cxx_std_20)

# Detect x86/x86_64 target architecture before enabling AVX2/SSE intrinsics
set(VELOX_TARGET_IS_X86 OFF)
if(CMAKE_OSX_ARCHITECTURES)
    set(VELOX_TARGET_IS_X86 ON)
    foreach(_arch IN LISTS CMAKE_OSX_ARCHITECTURES)
        string(TOLOWER "${_arch}" _arch_lc)
        if(NOT _arch_lc MATCHES "^(x86_64|amd64|i386|i686|x86)$")
            set(VELOX_TARGET_IS_X86 OFF)
        endif()
    endforeach()
else()
    string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" _velox_proc)
    if(_velox_proc MATCHES "^(x86_64|amd64|i386|i686|x86)$")
        set(VELOX_TARGET_IS_X86 ON)
    endif()
endif()

# Compiler flags & optimizations
if(MSVC)
    target_compile_options(Velox PRIVATE 
        /W4 /fp:fast
        $<$<CONFIG:Debug>:/Ob2>
        $<$<CONFIG:Release>:/O2>
        $<$<CONFIG:RelWithDebInfo>:/O2>
        $<$<CONFIG:MinSizeRel>:/O1>
    )
    if(VELOX_SIMD AND VELOX_TARGET_IS_X86)
        target_compile_options(Velox PRIVATE /arch:AVX2)
    endif()
else()
    target_compile_options(Velox PRIVATE 
        -Wall -Wextra -ffast-math
        $<$<CONFIG:Release>:-O3>
        $<$<CONFIG:RelWithDebInfo>:-O2>
    )
    if(VELOX_SIMD AND VELOX_TARGET_IS_X86)
        target_compile_options(Velox PRIVATE -mavx2)
    endif()
endif()

target_compile_definitions(Velox PUBLIC VELOX_STATIC)

if(VELOX_SIMD AND VELOX_TARGET_IS_X86)
    target_compile_definitions(Velox PRIVATE VELOX_SIMD)
endif()