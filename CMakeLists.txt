cmake_minimum_required(VERSION 3.10)
project(ezcalib)

if( ${CMAKE_VERSION} VERSION_LESS "3.8.2" )
    set(CMAKE_CXX_STANDARD 14)
else()
    set(CMAKE_CXX_STANDARD 17)
endif()

# set(CMAKE_BUILD_TYPE "Debug")
set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS "-Wall")
set(CMAKE_CXX_FLAGS_DEBUG "-g -O0")
set(CMAKE_CXX_FLAGS_RELEASE "-g -O3")

##################
## Dependencies ##
##################

# find_package(Boost REQUIRED COMPONENTS
#             program_options)


find_package(Eigen3 REQUIRED)

if (Eigen3_FOUND)
  message(STATUS "Found Eigen3 lib : ${Eigen3_VERSION} - ${EIGEN3_INCLUDE_DIRS}")
endif (Eigen3_FOUND)

find_package(OpenCV REQUIRED)

if(OpenCV_VERSION_MAJOR LESS 3)
  message(FATAL_ERROR "OpenCV 3 or 4 is required!  Current version : ${OpenCV_VERSION}" )
endif()


#Sophus
# First search for a custom build of Sophus within this project
find_package(Sophus REQUIRED
  HINTS ${PROJECT_SOURCE_DIR}/thirdparty/Sophus/install/share/sophus/cmake
)

if (Sophus_FOUND)
  message("Found Sophus lib : ${Sophus_VERSION} - ${Sophus_DIR}")
endif (Sophus_FOUND)


# Ceres
# First search for a custom build of Ceres within this project
find_package(Ceres REQUIRED
  HINTS ${PROJECT_SOURCE_DIR}/thirdparty/ceres-solver/install/lib/cmake/Ceres/
)

if (Ceres_FOUND)
  message(STATUS "Found Ceres lib : ${CERES_VERSION} - ${Ceres_DIR}")
endif (Ceres_FOUND)

# PoseLib
# First search for a custom build of PoseLib within this project
# (v3 estimates the pose along with the focal and the distortion, v2 does not)
find_package(PoseLib 3.0 REQUIRED
  HINTS ${PROJECT_SOURCE_DIR}/thirdparty/PoseLib/install/lib/cmake/PoseLib/
)

if (PoseLib_FOUND)
  message(STATUS "Found PoseLib lib : ${PoseLib_VERSION} - ${PoseLib_DIR}")
endif (PoseLib_FOUND)

# OpenMP
find_package(OpenMP REQUIRED)
if(OPENMP_FOUND)
  message(STATUS "Found OpenMP ${OPENMP_CXX_VERSION} ${OpenMP_C_VERSION}!")
  set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
endif()

###########
## Build ##
###########

file(GLOB ETHZ_ATAG2_FILES "thirdparty/ethz_apriltag2/src/*.cc")
add_library(ethz_apriltag2_lib ${ETHZ_ATAG2_FILES})

target_include_directories(ethz_apriltag2_lib
  PUBLIC
    thirdparty/ethz_apriltag2/include
)

target_link_libraries(ethz_apriltag2_lib
  PRIVATE
    ${OpenCV_LIBS}
    Eigen3::Eigen
)

add_library(ezcalib_core STATIC
              src/ezcalibrator.cpp
              src/calib_report.cpp
              src/camera.cpp
              src/target_blur.cpp)

target_include_directories(ezcalib_core
  PUBLIC
    ${PROJECT_SOURCE_DIR}
    ${PROJECT_SOURCE_DIR}/include
)

target_link_libraries(ezcalib_core
  PUBLIC
    Ceres::ceres
    PoseLib::PoseLib
    ${OpenCV_LIBS}
    stdc++fs
    ethz_apriltag2_lib
    Sophus::Sophus
    Eigen3::Eigen
)

add_executable(${PROJECT_NAME} apps/ezcalib.cpp)
target_link_libraries(${PROJECT_NAME} PRIVATE ezcalib_core)

#########
## GUI ##
#########

option(EZCALIB_BUILD_GUI "Build the GUI (requires Qt 5 or 6)" ON)

if(EZCALIB_BUILD_GUI)
  find_package(QT NAMES Qt6 Qt5 COMPONENTS Widgets QUIET)
  if(QT_FOUND)
    find_package(Qt${QT_VERSION_MAJOR} COMPONENTS Widgets QUIET)
  endif()
  if(NOT TARGET Qt${QT_VERSION_MAJOR}::Widgets)
    message(WARNING "Qt not found: the GUI will not be built. Install qt6-base-dev or qtbase5-dev to build it.")
    set(EZCALIB_BUILD_GUI OFF)
  endif()
endif()

if(EZCALIB_BUILD_GUI)
  message(STATUS "Found Qt ${QT_VERSION}: building the GUI")

  add_library(ezcalib_gui_core STATIC
                gui/calib_config.cpp
                gui/calib_runner.cpp
                gui/camera_model.cpp
                gui/charts.cpp
                gui/config_panel.cpp
                gui/image_view.cpp
                gui/main_window.cpp
                gui/ros_bag_dialog.cpp)
  set_target_properties(ezcalib_gui_core PROPERTIES AUTOMOC ON)
  target_include_directories(ezcalib_gui_core PUBLIC ${PROJECT_SOURCE_DIR}/gui)
  target_link_libraries(ezcalib_gui_core PUBLIC ezcalib_core Qt${QT_VERSION_MAJOR}::Widgets)

  # Scripts run by the GUI, when it is not installed
  target_compile_definitions(ezcalib_gui_core PRIVATE EZCALIB_SCRIPTS_DIR="${PROJECT_SOURCE_DIR}/scripts")

  # The calibration is run by the CLI executable, which must be next to the GUI
  add_dependencies(ezcalib_gui_core ${PROJECT_NAME})

  # OpenCV's highgui might use another version of Qt: do not load it, as the GUI does not need it
  if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    target_link_libraries(ezcalib_gui_core PUBLIC "-Wl,--as-needed")
  endif()

  add_executable(ezcalib_gui gui/main.cpp)
  target_link_libraries(ezcalib_gui PRIVATE ezcalib_gui_core)
  set_target_properties(ezcalib_gui PROPERTIES
      INSTALL_RPATH "$ORIGIN/../lib"
      INSTALL_RPATH_USE_LINK_PATH FALSE
  )
  install(TARGETS ezcalib_gui DESTINATION ${CMAKE_INSTALL_PREFIX}/bin)
  install(DIRECTORY scripts/ DESTINATION ${CMAKE_INSTALL_PREFIX}/share/ezcalib/scripts
          USE_SOURCE_PERMISSIONS FILES_MATCHING PATTERN "*.py")
endif()

###########
## Tests ##
###########

include(CTest)
if(BUILD_TESTING)
  add_executable(test_synthetic_calib tests/test_synthetic_calib.cpp)
  target_link_libraries(test_synthetic_calib PRIVATE ezcalib_core)
  add_test(NAME synthetic_calib COMMAND test_synthetic_calib)

  if(EZCALIB_BUILD_GUI)
    add_executable(test_gui tests/test_gui.cpp)
    target_link_libraries(test_gui PRIVATE ezcalib_gui_core)
    add_test(NAME gui_matches_cli COMMAND test_gui)
    set_tests_properties(gui_matches_cli PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen")

    find_program(UV_EXECUTABLE uv)
    if(UV_EXECUTABLE)
      add_executable(test_gui_ros_bags tests/test_gui_ros_bags.cpp)
      target_link_libraries(test_gui_ros_bags PRIVATE ezcalib_gui_core)
      add_test(NAME gui_ros_bags
               COMMAND test_gui_ros_bags ${UV_EXECUTABLE} ${PROJECT_SOURCE_DIR}/tests/make_test_bags.py)
      set_tests_properties(gui_ros_bags PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen")
    else()
      message(STATUS "uv not found: the extraction of the images of ROS bags will not be tested")
    endif()
  endif()
endif()


# --- Installation Configuration ---

# --- RPATH Configuration for the Executable ---
# Tells the linker that the executable will look for shared libraries 
# in the 'lib' folder sibling to the 'bin' folder where the executable resides.
set_target_properties(${PROJECT_NAME} PROPERTIES
    INSTALL_RPATH "$ORIGIN/../lib"
    INSTALL_RPATH_USE_LINK_PATH FALSE 
    # Use $ORIGIN which is the directory of the executable at runtime.
)

# --- Installation Rules ---
message(STATUS ${PROJECT_NAME} " install path: " ${CMAKE_INSTALL_PREFIX})

# 1. Install the Executable to the 'bin' folder of the staging directory
install(TARGETS ${PROJECT_NAME} DESTINATION ${CMAKE_INSTALL_PREFIX}/bin)

install(FILES
        $<TARGET_FILE:opencv_core>
        $<TARGET_FILE:opencv_core>
        $<TARGET_FILE:opencv_imgproc>
        $<TARGET_FILE:opencv_calib3d>
        $<TARGET_FILE:opencv_imgcodecs>
        $<TARGET_FILE:opencv_highgui>
        # Add all other OpenCV modules used (e.g., highgui, features2d, etc.)
        DESTINATION lib
    )
# 2. Install the Dependent Libraries
# This is where you list all non-system shared libraries needed by your executable.
# They go into the 'lib' directory, which is the path defined in your RPATH.

# Optional: Install any necessary resource files (e.g., images, configs)
# install(DIRECTORY ${CMAKE_SOURCE_DIR}/settings 
#     DESTINATION ${CMAKE_INSTALL_PREFIX}
# )
# install(DIRECTORY ${CMAKE_SOURCE_DIR}/resources 
#     DESTINATION ${CMAKE_INSTALL_PREFIX}
# )
