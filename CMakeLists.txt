# Basic CMake project
cmake_minimum_required(VERSION 3.28)

project(inverted_pedulum_lab LANGUAGES CXX)

set(CMAKE_COLOR_DIAGNOSTICS ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

include(FetchContent)

FetchContent_Declare(
    imgui
    GIT_REPOSITORY https://github.com/ocornut/imgui.git
    GIT_TAG v1.93.0
)

FetchContent_Declare(
    implot
    GIT_REPOSITORY https://github.com/epezent/implot.git
    GIT_TAG v1.1
)

FetchContent_Declare(
    Catch2
    GIT_REPOSITORY https://github.com/catchorg/Catch2.git
    GIT_TAG v3.8.1
)

FetchContent_Declare(
    tomlplusplus
    GIT_REPOSITORY https://github.com/marzer/tomlplusplus.git
    GIT_TAG v3.4.0
)

FetchContent_Declare(
    tl_expected
    GIT_REPOSITORY https://github.com/TartanLlama/expected.git
    GIT_TAG v1.3.1
)

set(EXPECTED_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(EXPECTED_BUILD_PACKAGE OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(imgui implot Catch2 tomlplusplus tl_expected)

find_package(glfw3 REQUIRED)
find_package(OpenGL REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(imgui_backend
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_demo.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl2.cpp
)

target_include_directories(imgui_backend PUBLIC
    ${imgui_SOURCE_DIR}
    ${imgui_SOURCE_DIR}/backends
)

target_link_libraries(imgui_backend PUBLIC
    glfw
    OpenGL::GL
)

add_library(implot_backend
    ${implot_SOURCE_DIR}/implot.cpp
    ${implot_SOURCE_DIR}/implot_items.cpp
)

target_include_directories(implot_backend PUBLIC
    ${implot_SOURCE_DIR}
)

target_link_libraries(implot_backend PUBLIC
    imgui_backend
)

add_executable(pendulum_app
    src/main.cpp
    src/cart_pole.cpp
    src/signals_buffer.cpp
    src/controller.cpp
    src/utils.cpp
    src/config.cpp
    src/observer.cpp
    src/statistics.cpp
)

target_link_libraries(pendulum_app PRIVATE
    imgui_backend
    implot_backend
    Eigen3::Eigen
    tomlplusplus::tomlplusplus
    tl::expected
)

target_compile_definitions(pendulum_app PRIVATE
    TOML_EXCEPTIONS=0
)

set_target_properties(pendulum_app PROPERTIES
    COMPILE_FLAGS "-Wall -Wextra -Wpedantic -Werror -Wconversion"
)

add_executable(pendulum_tests
    tests/basic_test.cpp
    tests/config_test.cpp
    tests/observer_test.cpp
    tests/utils_test.cpp
    src/cart_pole.cpp
    src/config.cpp
    src/controller.cpp
    src/observer.cpp
    src/utils.cpp
    src/statistics.cpp
)

target_include_directories(pendulum_tests PRIVATE
    src
)

target_link_libraries(pendulum_tests PRIVATE
    imgui_backend    
    Catch2::Catch2WithMain
    Eigen3::Eigen
    tomlplusplus::tomlplusplus
    tl::expected
)

target_compile_definitions(pendulum_tests PRIVATE
    TOML_EXCEPTIONS=0
)

include(CTest)
include(Catch)
catch_discover_tests(pendulum_tests)


####
# add_executable(
#     control_pipeline
#     control_pipeline.cpp
#     control_pipeline_test.cpp
#     test/tests-main.cpp
# )

# set_target_properties(control_pipeline PROPERTIES
#     CXX_STANDARD 23
#     CXX_STANDARD_REQUIRED OFF
#     CXX_EXTENSIONS OFF)

# set_target_properties(control_pipeline PROPERTIES
#     COMPILE_FLAGS "-Wall -Wextra -Wpedantic -Werror -Wconversion"
# )

# add_executable(
#     std_generator_test
#     std_generator_test.cpp
# )

# set_target_properties(std_generator_test PROPERTIES
#     CXX_STANDARD 23
#     CXX_STANDARD_REQUIRED OFF
#     CXX_EXTENSIONS OFF)

# set_target_properties(std_generator_test PROPERTIES
#     COMPILE_FLAGS "-Wall -Wextra -Wpedantic -Werror -Wconversion"
# )
