cmake_minimum_required(VERSION 3.21)

if(POLICY CMP0135)
    cmake_policy(SET CMP0135 NEW)
endif()
if(POLICY CMP0169)

    cmake_policy(SET CMP0169 OLD)
endif()

project(FROZEN_STORM LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)

    set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Choose the build type" FORCE)
endif()

set(POLYSCOPE_BACKEND_OPENGL3_GLFW ON CACHE BOOL "Enable Polyscope's GLFW backend" FORCE)
set(POLYSCOPE_BACKEND_OPENGL_MOCK OFF CACHE BOOL "Disable Polyscope's mock backend" FORCE)

include(FetchContent)

FetchContent_Declare(
    polyscope
    GIT_REPOSITORY https://github.com/nmwsharp/polyscope.git
    GIT_TAG v2.6.1
    GIT_SHALLOW TRUE
    GIT_SUBMODULES_RECURSE TRUE
)
FetchContent_MakeAvailable(polyscope)
set(FROZEN_STORM_POLYSCOPE_DIR "${polyscope_SOURCE_DIR}")

set(FROZEN_STORM_EIGEN3_INCLUDE_DIR "" CACHE PATH
    "Directory containing Eigen/Core")
if(NOT FROZEN_STORM_EIGEN3_INCLUDE_DIR)
    find_path(FROZEN_STORM_EIGEN3_INCLUDE_DIR Eigen/Core
        PATHS
            /usr/local/include/eigen3
            /opt/homebrew/include/eigen3
            /opt/local/include/eigen3
    )
endif()

if(NOT FROZEN_STORM_EIGEN3_INCLUDE_DIR)
    include(FetchContent)
    FetchContent_Declare(
        eigen
        URL https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz
    )
    FetchContent_GetProperties(eigen)
    if(NOT eigen_POPULATED)
        FetchContent_Populate(eigen)
    endif()
    set(FROZEN_STORM_EIGEN3_INCLUDE_DIR "${eigen_SOURCE_DIR}")
endif()

include(CTest)

add_executable(frozen_storm
    src/Application.cpp
    src/ApplicationSimulation.cpp
    src/ApplicationUi.cpp
    src/CollisionGeometry.cpp
    src/GltfLoader.cpp
    src/main.cpp
    src/Mesh.cpp
    src/ProjectiveDynamicsCollisions.cpp
    src/ProjectiveDynamicsSolver.cpp
    src/Scenario.cpp
)

target_include_directories(frozen_storm PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${FROZEN_STORM_EIGEN3_INCLUDE_DIR}"
    "${FROZEN_STORM_POLYSCOPE_DIR}/deps/json/include"
    "${FROZEN_STORM_POLYSCOPE_DIR}/deps/stb"
)

target_compile_definitions(frozen_storm PRIVATE
    FROZEN_STORM_PROJECT_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
)

target_link_libraries(frozen_storm PRIVATE
    polyscope
    glfw
    glad
    imgui
    glm::glm
    stb
)

target_compile_options(frozen_storm PRIVATE -Wall -Wextra -Wpedantic)
set_target_properties(frozen_storm PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")

add_executable(frozen_storm_character_debug
    tools/CharacterDebug.cpp
    src/GltfLoader.cpp
    src/Mesh.cpp
)

target_include_directories(frozen_storm_character_debug PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${FROZEN_STORM_EIGEN3_INCLUDE_DIR}"
    "${FROZEN_STORM_POLYSCOPE_DIR}/deps/json/include"
    "${FROZEN_STORM_POLYSCOPE_DIR}/deps/stb"
)

target_compile_definitions(frozen_storm_character_debug PRIVATE
    FROZEN_STORM_PROJECT_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
)

target_link_libraries(frozen_storm_character_debug PRIVATE stb glm::glm)
target_compile_options(frozen_storm_character_debug PRIVATE -Wall -Wextra -Wpedantic)

if(BUILD_TESTING)
    add_executable(frozen_storm_mesh_tests
        tests/MeshTests.cpp
        src/Mesh.cpp
    )

    target_include_directories(frozen_storm_mesh_tests PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/src"
        "${FROZEN_STORM_EIGEN3_INCLUDE_DIR}"
    )

    target_compile_options(frozen_storm_mesh_tests PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME frozen_storm_mesh_tests COMMAND frozen_storm_mesh_tests)

    add_executable(frozen_storm_solver_tests
        tests/ProjectiveDynamicsTests.cpp
        src/Mesh.cpp
        src/ProjectiveDynamicsCollisions.cpp
        src/ProjectiveDynamicsSolver.cpp
    )

    target_include_directories(frozen_storm_solver_tests PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/src"
        "${FROZEN_STORM_EIGEN3_INCLUDE_DIR}"
    )

    target_compile_options(frozen_storm_solver_tests PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME frozen_storm_solver_tests COMMAND frozen_storm_solver_tests)

    add_executable(frozen_storm_asset_tests
        tests/GltfLoaderTests.cpp
        src/GltfLoader.cpp
        src/Mesh.cpp
    )

    target_include_directories(frozen_storm_asset_tests PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/src"
        "${FROZEN_STORM_EIGEN3_INCLUDE_DIR}"
        "${FROZEN_STORM_POLYSCOPE_DIR}/deps/json/include"
        "${FROZEN_STORM_POLYSCOPE_DIR}/deps/stb"
    )

    target_compile_definitions(frozen_storm_asset_tests PRIVATE
        FROZEN_STORM_PROJECT_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    )

    target_link_libraries(frozen_storm_asset_tests PRIVATE stb glm::glm)
    target_compile_options(frozen_storm_asset_tests PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME frozen_storm_asset_tests COMMAND frozen_storm_asset_tests)
endif()
