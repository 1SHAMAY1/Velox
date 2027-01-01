cmake_minimum_required(VERSION 3.20)
cmake_policy(SET CMP0048 NEW)

project(Velox VERSION 0.1.2 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Output directories
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)

# Options
if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
    set(VELOX_IS_TOP_LEVEL ON)
else()
    set(VELOX_IS_TOP_LEVEL OFF)
endif()

option(VELOX_SIMD "Enable SIMD math optimizations" ON)
option(VELOX_BUILD_TESTS "Build Velox tests and benchmark executables" ${VELOX_IS_TOP_LEVEL})
option(VELOX_BUILD_VISUALIZER "Build the optional raylib visualizer" OFF)
option(VELOX_INSTALL "Generate CMake install and package targets" ${VELOX_IS_TOP_LEVEL})

if(VELOX_BUILD_TESTS)
    enable_testing()
endif()

# Allow older third-party dependencies (e.g. bullet3 3.25) to configure on CMake 4.x+
# while remaining a harmless no-op on CMake 3.x.
if(NOT DEFINED CMAKE_POLICY_VERSION_MINIMUM)
    set(CMAKE_POLICY_VERSION_MINIMUM 3.5)
endif()

# Subdirectories
add_subdirectory(src)
if(VELOX_BUILD_VISUALIZER AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/visualizer/CMakeLists.txt")
    add_subdirectory(visualizer)
endif()

if(VELOX_BUILD_TESTS)
    # Tests & Benchmarks
    set(TEST_FILES
    test_math
    test_math3d
    test_primitives3d
    test_collision3d
    test_rigidbody_stacking_3d
    test_rigidbody_restitution_friction_3d
    test_joints_3d
    test_api_3d
    test_ecs
    test_primitives
    test_joints_softbody
    test_gameplay
    test_raycasting
    test_rigidbody_stacking
    test_rigidbody_restitution
    test_rigidbody_ccd
    test_softbody_area_volume
    test_softbody_shape_match
    test_2d_audit_regressions
    test_chaos_stress
    test_physics_stress
    test_decentralized_behavior
    test_all_scenes_headless
    test_all_scenes_3d_headless
)

foreach(TEST_NAME ${TEST_FILES})
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/${TEST_NAME}.cpp")
        add_executable(${TEST_NAME} tests/${TEST_NAME}.cpp)
        target_link_libraries(${TEST_NAME} PRIVATE Velox)
        target_include_directories(${TEST_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/src)
        add_test(NAME ${TEST_NAME} COMMAND ${TEST_NAME})
    endif()
endforeach()

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/benchmarks/benchmark_physics.cpp")
    add_executable(benchmark_physics benchmarks/benchmark_physics.cpp)
    target_link_libraries(benchmark_physics PRIVATE Velox)
    target_include_directories(benchmark_physics PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/src)
endif()

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/benchmarks/benchmark_physics_3d.cpp")
    add_executable(benchmark_physics_3d benchmarks/benchmark_physics_3d.cpp)
    target_link_libraries(benchmark_physics_3d PRIVATE Velox)
    target_include_directories(benchmark_physics_3d PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/src)
endif()

include(FetchContent)

# Upstream Native Box2D
FetchContent_Declare(
    box2d
    GIT_REPOSITORY https://github.com/erincatto/box2d.git
    GIT_TAG v2.4.1
    GIT_SHALLOW TRUE
)
set(BOX2D_BUILD_UNIT_TESTS OFF CACHE BOOL "" FORCE)
set(BOX2D_BUILD_TESTBED OFF CACHE BOOL "" FORCE)
set(BOX2D_BUILD_DOCS OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(box2d)

# Upstream Native Chipmunk2D
FetchContent_Declare(
    chipmunk
    GIT_REPOSITORY https://github.com/slembcke/Chipmunk2D.git
    GIT_TAG master
    GIT_SHALLOW TRUE
)
set(BUILD_SHARED OFF CACHE BOOL "" FORCE)
set(BUILD_STATIC ON CACHE BOOL "" FORCE)
set(BUILD_DEMOS OFF CACHE BOOL "" FORCE)
set(INSTALL_DEMOS OFF CACHE BOOL "" FORCE)
set(INSTALL_STATIC OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(chipmunk)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/benchmarks/benchmark_real_engines.cpp")
    add_executable(benchmark_real_engines benchmarks/benchmark_real_engines.cpp)
    target_link_libraries(benchmark_real_engines PRIVATE Velox box2d chipmunk_static)
    target_include_directories(benchmark_real_engines PRIVATE 
        ${CMAKE_CURRENT_SOURCE_DIR}/include 
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${box2d_SOURCE_DIR}/include
        ${chipmunk_SOURCE_DIR}/include
    )
endif()

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_accuracy_vs_box2d.cpp")
    add_executable(test_accuracy_vs_box2d tests/test_accuracy_vs_box2d.cpp)
    target_link_libraries(test_accuracy_vs_box2d PRIVATE Velox box2d)
    target_include_directories(test_accuracy_vs_box2d PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${box2d_SOURCE_DIR}/include
    )
    add_test(NAME test_accuracy_vs_box2d COMMAND test_accuracy_vs_box2d)
endif()

# Upstream Native Jolt Physics (Industry-Standard Open-Source 3D Engine)
FetchContent_Declare(
    JoltPhysics
    GIT_REPOSITORY https://github.com/jrouwe/JoltPhysics.git
    GIT_TAG v5.2.0
    GIT_SHALLOW TRUE
    SOURCE_SUBDIR Build
)
set(TARGET_UNIT_TESTS OFF CACHE BOOL "" FORCE)
set(TARGET_HELLO_WORLD OFF CACHE BOOL "" FORCE)
set(TARGET_PERFORMANCE_TEST OFF CACHE BOOL "" FORCE)
set(TARGET_SAMPLES OFF CACHE BOOL "" FORCE)
set(TARGET_VIEWER OFF CACHE BOOL "" FORCE)
set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)
set(USE_STATIC_MSVC_RUNTIME_LIBRARY OFF CACHE BOOL "" FORCE)
set(INTERPROCEDURAL_OPTIMIZATION OFF CACHE BOOL "" FORCE)
set(ENABLE_ALL_WARNINGS OFF CACHE BOOL "" FORCE)
set(OVERRIDE_CXX_FLAGS OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(JoltPhysics)

# Upstream Native Bullet Physics 3 (Industry-Standard Open-Source 3D Engine)
# Upstream removed the "3.25" git tag when reorganizing toward 4.0.0-alpha;
# fetch the exact 3.25 release commit archive directly so FetchContent stays reproducible.
FetchContent_Declare(
    bullet3
    URL https://github.com/bulletphysics/bullet3/archive/2c204c49e56ed15ec5fcfa71d199ab6d6570b3f5.tar.gz
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
)
set(BUILD_BULLET2_DEMOS OFF CACHE BOOL "" FORCE)
set(BUILD_CPU_DEMOS OFF CACHE BOOL "" FORCE)
set(BUILD_OPENGL3_DEMOS OFF CACHE BOOL "" FORCE)
set(BUILD_EXTRAS OFF CACHE BOOL "" FORCE)
set(BUILD_UNIT_TESTS OFF CACHE BOOL "" FORCE)
set(BUILD_PYBULLET OFF CACHE BOOL "" FORCE)
set(BUILD_ENET OFF CACHE BOOL "" FORCE)
set(BUILD_CLSOCKET OFF CACHE BOOL "" FORCE)
set(USE_MSVC_RUNTIME_LIBRARY_DLL ON CACHE BOOL "" FORCE)
set(INSTALL_LIBS OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(bullet3)

# Upstream Native Box3D (Erin Catto, C17)
FetchContent_Declare(
    box3d
    GIT_REPOSITORY https://github.com/erincatto/box3d.git
    GIT_TAG main
    GIT_SHALLOW TRUE
)
set(BOX3D_SAMPLES OFF CACHE BOOL "" FORCE)
set(BOX3D_BENCHMARKS OFF CACHE BOOL "" FORCE)
set(BOX3D_UNIT_TESTS OFF CACHE BOOL "" FORCE)
set(BOX3D_DOCS OFF CACHE BOOL "" FORCE)
set(BOX3D_VALIDATE OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(box3d)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/benchmarks/benchmark_real_engines_3d.cpp")
    add_executable(benchmark_real_engines_3d benchmarks/benchmark_real_engines_3d.cpp)
    target_link_libraries(benchmark_real_engines_3d PRIVATE Velox Jolt BulletDynamics BulletCollision LinearMath box3d)
    target_include_directories(benchmark_real_engines_3d PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${joltphysics_SOURCE_DIR}
        ${bullet3_SOURCE_DIR}/src
        ${box3d_SOURCE_DIR}/include
    )
endif()

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_accuracy_vs_3d_engines.cpp")
    add_executable(test_accuracy_vs_3d_engines tests/test_accuracy_vs_3d_engines.cpp)
    target_link_libraries(test_accuracy_vs_3d_engines PRIVATE Velox Jolt BulletDynamics BulletCollision LinearMath box3d)
    target_include_directories(test_accuracy_vs_3d_engines PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${joltphysics_SOURCE_DIR}
        ${bullet3_SOURCE_DIR}/src
        ${box3d_SOURCE_DIR}/include
    )
        add_test(NAME test_accuracy_vs_3d_engines COMMAND test_accuracy_vs_3d_engines)
    endif()
endif()

# Install & Packaging
if(VELOX_INSTALL)
    include(GNUInstallDirs)
    include(CMakePackageConfigHelpers)

    install(TARGETS Velox
        EXPORT VeloxTargets
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    )

    install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/include/velox
        DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
    )

    install(FILES
        ${CMAKE_CURRENT_SOURCE_DIR}/LICENSE
        ${CMAKE_CURRENT_SOURCE_DIR}/README.md
        DESTINATION ${CMAKE_INSTALL_DOCDIR}
    )

    install(EXPORT VeloxTargets
        FILE VeloxTargets.cmake
        NAMESPACE Velox::
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/Velox
    )

    configure_package_config_file(
        ${CMAKE_CURRENT_SOURCE_DIR}/cmake/VeloxConfig.cmake.in
        ${CMAKE_CURRENT_BINARY_DIR}/VeloxConfig.cmake
        INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/Velox
    )

    write_basic_package_version_file(
        ${CMAKE_CURRENT_BINARY_DIR}/VeloxConfigVersion.cmake
        VERSION ${PROJECT_VERSION}
        COMPATIBILITY SameMajorVersion
    )

    install(FILES
        ${CMAKE_CURRENT_BINARY_DIR}/VeloxConfig.cmake
        ${CMAKE_CURRENT_BINARY_DIR}/VeloxConfigVersion.cmake
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/Velox
    )
endif()

if(VELOX_IS_TOP_LEVEL AND VELOX_INSTALL)
    set(CPACK_PACKAGE_NAME "Velox")
    set(CPACK_PACKAGE_VENDOR "Velox")
    set(CPACK_PACKAGE_DESCRIPTION_SUMMARY "High-performance 2D & 3D XPBD physics engine")
    set(CPACK_PACKAGE_VERSION ${PROJECT_VERSION})
    set(CPACK_PACKAGE_VERSION_MAJOR ${PROJECT_VERSION_MAJOR})
    set(CPACK_PACKAGE_VERSION_MINOR ${PROJECT_VERSION_MINOR})
    set(CPACK_PACKAGE_VERSION_PATCH ${PROJECT_VERSION_PATCH})
    set(CPACK_RESOURCE_FILE_LICENSE "${CMAKE_CURRENT_SOURCE_DIR}/LICENSE")
    set(CPACK_INCLUDE_TOPLEVEL_DIRECTORY ON)

    if(WIN32)
        set(CPACK_GENERATOR "ZIP")
    else()
        set(CPACK_GENERATOR "TGZ")
    endif()

    include(CPack)
endif()


