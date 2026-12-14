cmake_minimum_required(VERSION 3.16)

project(CircleRasterizationAndBestFitGeometry
    VERSION 1.0.0
    DESCRIPTION "C++17 Circle Rasterization and Best-Fit Geometry (X11)"
    LANGUAGES CXX
)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Export compile commands for IDE tooling
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(X11 REQUIRED)

# Shared strict warning flags
add_library(project_warnings INTERFACE)
target_compile_options(project_warnings INTERFACE
    -Wall
    -Wextra
    -Wpedantic
)

# Window-system-independent geometry and numerical library
add_library(geometry_core STATIC
    src/geometry/Grid.cpp
    src/geometry/CircleRasterizer.cpp
    src/geometry/LinearAlgebra.cpp
    src/geometry/CircleFitter.cpp
    src/geometry/EllipseFitter.cpp
)
target_include_directories(geometry_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_link_libraries(geometry_core PUBLIC
    project_warnings
)

# Native X11 rendering and windowing layer
add_library(ui_common STATIC
    src/ui/X11Canvas.cpp
)
target_include_directories(ui_common PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${X11_INCLUDE_DIR}
)
target_link_libraries(ui_common PUBLIC
    geometry_core
    ${X11_LIBRARIES}
    project_warnings
)

# Problem 1: Circle Rasterization
add_executable(circle_rasterizer
    src/ui/rasterizer_main.cpp
)
target_link_libraries(circle_rasterizer PRIVATE
    ui_common
    geometry_core
    project_warnings
)

# Problem 2 (+ Extra Credit): Best-Fit Geometry
add_executable(best_fit_geometry
    src/ui/fitter_main.cpp
)
target_link_libraries(best_fit_geometry PRIVATE
    ui_common
    geometry_core
    project_warnings
)

# Unit Testing (CTest)
include(CTest)
if(BUILD_TESTING)
    add_executable(test_grid
        tests/test_grid.cpp
    )
    target_include_directories(test_grid PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/tests
    )
    target_link_libraries(test_grid PRIVATE
        geometry_core
        project_warnings
    )
    add_test(NAME GridTests COMMAND test_grid)

    add_executable(test_circle_rasterizer
        tests/test_circle_rasterizer.cpp
    )
    target_include_directories(test_circle_rasterizer PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/tests
    )
    target_link_libraries(test_circle_rasterizer PRIVATE
        geometry_core
        project_warnings
    )
    add_test(NAME CircleRasterizerTests COMMAND test_circle_rasterizer)

    add_executable(test_circle_fitter
        tests/test_circle_fitter.cpp
    )
    target_include_directories(test_circle_fitter PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/tests
    )
    target_link_libraries(test_circle_fitter PRIVATE
        geometry_core
        project_warnings
    )
    add_test(NAME CircleFitterTests COMMAND test_circle_fitter)

    add_executable(test_ellipse_fitter
        tests/test_ellipse_fitter.cpp
    )
    target_include_directories(test_ellipse_fitter PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/tests
    )
    target_link_libraries(test_ellipse_fitter PRIVATE
        geometry_core
        project_warnings
    )
    add_test(NAME EllipseFitterTests COMMAND test_ellipse_fitter)
endif()
