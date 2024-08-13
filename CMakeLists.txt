cmake_minimum_required(VERSION 3.27)
project(DistanceMeasuresHMT)

set(CMAKE_CXX_STANDARD 23)

# Add -O3 optimization flag
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3")

# Set the path to your local Armadillo installation
set(ARMADILLO_ROOT "include/armadillo-14.0.1")
set(CMAKE_PREFIX_PATH ${ARMADILLO_ROOT})

# Find and include Armadillo
find_package(Armadillo REQUIRED)

# Find and include Google Benchmark
find_package(benchmark REQUIRED)

# Add the filesystem library for GCC and Clang
if (CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -lstdc++fs")
endif ()

add_subdirectory(lib/glm)
add_subdirectory(lib/glfw-3.4)
add_subdirectory(include/bim)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Define your project sources, excluding src/benchmarks
set(PROJ_SOURCES
        src/algorithms/dtw/dtw.cpp
        src/algorithms/dtw/ssc_dtw.cpp
        src/algorithms/dtw/wdtw.cpp
        src/algorithms/dtw/local_weights_dtw.cpp
        src/algorithms/edit_distance.cpp
        src/algorithms/frechet/frechet.cpp
        src/algorithms/frechet/LCDFM.cpp
        src/algorithms/lcss.cpp
        src/algorithms/algorithm_executor.cpp
        src/app/main.cpp
        src/app/trajectory_analysis_manager.cpp
        src/app/motion_file_processor.cpp
        src/app/engine/engine.cpp
        src/imgui/layer.cpp
        src/imgui/image_loader.cpp
        src/imgui/imgui_layers.cpp
        src/imgui/my_layers/imgui_layer.cpp
        src/imgui/my_layers/classifier_layer.cpp
        src/imgui/my_layers/result_layer.cpp
        src/imgui/my_layers/setup_layer.cpp
        src/imgui/my_layers/benchmark_layer.cpp
        src/misc/enums.cpp
        src/opengl/shader.cpp
        src/opengl/sphere.cpp
        src/parsing/input_parser.cpp
        src/forward_kinematics/Joint.cpp
        src/forward_kinematics/Skeleton.cpp
        src/forward_kinematics/Animation.cpp
        imgui/imgui_demo.cpp
        src/algorithms/frechet/LCDFM.cpp
        src/algorithms/frechet/LCDFM.h
        include/stb_image_write.cpp
        include/pmp/Shader.cpp
        include/pmp/TrackballViewer.cpp
        include/pmp/Window.cpp
        include/bim/BIM_file.cpp
        include/bim/remove_blendshapes.cpp
        src/tests/test_lcdfm.h
        src/benchmarks/time/mybenchmark.cpp
        src/tests/fft_example.h
)

# Create the executable target
add_executable(${PROJECT_NAME} ${PROJ_SOURCES} ${LIBS_SOURCES})
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})

# Specify include directories
target_include_directories(${PROJECT_NAME} PUBLIC
        include/
        include/GLFW/
        include/imgui/
        include/Eigen/
        include/pmp/
        include/bim/
        benchmark/include/benchmark/
        lib/
        src/benchmarks
        src/
        src/app/
        src/tests/
        src/data/
        src/benchmarks/time/
        src/algorithms/
        src/algorithms/dtw/
        src/algorithms/frechet/
        src/app/engine/
        src/imgui/
        src/opengl/
        src/parsing/
        src/misc/
        src/forward_kinematics/
        ${ARMADILLO_INCLUDE_DIRS}
)

# Link against libraries
target_link_libraries(${PROJECT_NAME} PRIVATE ${ARMADILLO_LIBRARIES} glfw OpenGL::GL GLEW::GLEW imgui ${CMAKE_DL_LIBS} benchmark::benchmark)

add_library(imgui STATIC
        # Main Imgui files
        imgui/imgui.cpp
        imgui/imgui_draw.cpp
        imgui/imgui_impl_glfw.cpp
        imgui/implot.cpp
        imgui/implot_items.cpp
        imgui/example_implot.cpp
        imgui/implot_demo.cpp
        misc/cpp/imgui_stdlib.cpp
        include/imgui/imgui_neo_sequencer.cpp
        include/imgui/imgui_neo_internal.cpp
        imgui/imgui_impl_opengl3.cpp
        include/imgui/imgui_impl_opengl3.h
        imgui/imgui_widgets.cpp
        imgui/imgui_tables.cpp
)
add_library(imgui::imgui ALIAS imgui)
target_link_libraries(imgui
        PUBLIC
        OpenGL::GL
)

##############################################################################
# pmp
##############################################################################

# Find FFTW
find_package(FFTW3 REQUIRED)

# Include directories
include_directories(${FFTW3_INCLUDE_DIRS})

target_link_libraries(${PROJECT_NAME} PRIVATE ${FFTW3_LIBRARIES})

set(PMP_SOURCE_DIR "include/pmp")
include_directories(include)
add_subdirectory(include/pmp)
target_link_libraries(pmp)

target_include_directories(imgui PUBLIC include/imgui/)

# Link against OpenGL libraries
find_package(OpenGL REQUIRED)
target_link_libraries(${PROJECT_NAME} PRIVATE OpenGL::GL)

# Link against GLEW
find_package(GLEW REQUIRED)
target_link_libraries(${PROJECT_NAME} PRIVATE GLEW::GLEW)

# Link ImGui to the main project
target_link_libraries(${PROJECT_NAME} PRIVATE imgui)

# Additional system libraries
target_link_libraries(${PROJECT_NAME} PRIVATE
        ${CMAKE_DL_LIBS} # For dlfcn.h
)

# Windows-specific libraries
if (WIN32)
    target_link_libraries(${PROJECT_NAME} PRIVATE
            opengl32 # Link against OpenGL32 library explicitly on Windows
    )
endif ()
