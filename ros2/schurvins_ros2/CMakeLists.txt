cmake_minimum_required(VERSION 3.22)
project(schurvins_ros2 LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
find_package(ament_cmake REQUIRED)
find_path(OPENGV_INCLUDE_DIR opengv/types.hpp REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(glog REQUIRED)
find_package(gflags REQUIRED)
find_package(Boost REQUIRED COMPONENTS filesystem system thread)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_library(OPENGV_LIBRARY opengv REQUIRED)
get_filename_component(WS "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(UP "${WS}")
set(SCHURVINS_DEPS "${WS}/ros2/deps" CACHE PATH "Dependency checkout directory")
set(GEN "${CMAKE_CURRENT_BINARY_DIR}/generated")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/prepare_sources.py")
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/prepare_sources.py"
  "${UP}" "${GEN}" COMMAND_ERROR_IS_FATAL ANY)

set(CORE_SOURCES)
foreach(module svo svo_common svo_direct svo_tracker)
  file(GLOB sources CONFIGURE_DEPENDS "${UP}/${module}/src/*.cpp")
  list(APPEND CORE_SOURCES ${sources})
endforeach()
list(REMOVE_ITEM CORE_SOURCES "${UP}/svo_direct/src/feature_detection_utils.cpp")
list(APPEND CORE_SOURCES "${GEN}/feature_detection_utils.cpp")
foreach(name homography math_utils performance_monitor sample user_input_thread vision)
  list(APPEND CORE_SOURCES "${UP}/vikit/vikit_common/src/${name}.cpp")
endforeach()
file(GLOB cameras CONFIGURE_DEPENDS "${UP}/vikit/vikit_cameras/src/*.cpp")
list(APPEND CORE_SOURCES ${cameras}
  "${UP}/vikit/vikit_solver/src/robust_cost.cpp"
  "${UP}/rpg_common/src/fs.cpp"
  "${UP}/svo_img_align/src/sparse_img_align.cpp"
  "${UP}/svo_img_align/src/sparse_img_align_base.cpp"
  "${GEN}/svo_factory.cpp")
set(FAST "${SCHURVINS_DEPS}/fast_neon")
foreach(name fast_9 fast_10 fast_10_score nonmax_3x3)
  list(APPEND CORE_SOURCES "${FAST}/src/${name}.cpp")
endforeach()
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64)$")
  list(APPEND CORE_SOURCES "${FAST}/src/faster_corner_10_sse.cpp")
endif()
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
  set_source_files_properties("${GEN}/feature_detection_utils.cpp" "${UP}/svo_direct/src/fast10_neon.cpp"
    PROPERTIES COMPILE_DEFINITIONS SCHUR_OPT_FAST10_NEON=1)
  set_source_files_properties("${UP}/vikit/vikit_common/src/vision.cpp"
    PROPERTIES COMPILE_DEFINITIONS SCHUR_OPT_HALFSAMPLE_NEON=1)
endif()
add_library(schurvins_core SHARED src/session.cpp ${CORE_SOURCES})
target_compile_definitions(schurvins_core PUBLIC SVO_USE_OPENGV SVO_DEPTHFILTER_IN_REPROJECTOR)
target_compile_options(schurvins_core PRIVATE -Wno-deprecated-declarations
  -include "${CMAKE_CURRENT_SOURCE_DIR}/include/hexbot_vio/compat.hpp")
target_include_directories(schurvins_core PUBLIC
  "${OPENGV_INCLUDE_DIR}" "${GEN}/include" "${CMAKE_CURRENT_SOURCE_DIR}/include"
  "${SCHURVINS_DEPS}/minkindr/minkindr/include"
  "${SCHURVINS_DEPS}/eigen_checks/include" "${FAST}/include"
  "${UP}/svo/include" "${UP}/svo_common/include" "${UP}/svo_direct/include"
  "${UP}/svo_img_align/include" "${UP}/svo_tracker/include"
  "${UP}/svo_vio_common/include" "${UP}/rpg_common/include"
  "${UP}/vikit/vikit_common/include" "${UP}/vikit/vikit_cameras/include"
  "${UP}/vikit/vikit_solver/include" ${OpenCV_INCLUDE_DIRS})
target_link_libraries(schurvins_core PUBLIC Eigen3::Eigen yaml-cpp glog::glog
  gflags ${OpenCV_LIBS} ${OPENGV_LIBRARY} Boost::filesystem Boost::system Boost::thread)
install(TARGETS schurvins_core LIBRARY DESTINATION lib)
install(DIRECTORY include/schurvins DESTINATION include)
ament_export_include_directories(include)
ament_export_dependencies(OpenCV)
ament_export_libraries(schurvins_core)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(CAMERA REQUIRED IMPORTED_TARGET rkrobot-camera-api>=0.3 gstreamer-video-1.0 gstreamer-app-1.0)
add_executable(stereo_vio src/unixfd/unixfd.cpp src/unixfd/input.cpp)
target_include_directories(stereo_vio PRIVATE src/unixfd/include)
target_link_libraries(stereo_vio schurvins_core PkgConfig::CAMERA)
ament_target_dependencies(stereo_vio rclcpp sensor_msgs geometry_msgs)
install(TARGETS stereo_vio DESTINATION lib/${PROJECT_NAME})
find_path(RGA_INCLUDE_DIR im2d.h PATH_SUFFIXES rga REQUIRED)
find_library(RGA_LIBRARY rga REQUIRED)
pkg_check_modules(ALLOCATORS REQUIRED IMPORTED_TARGET gstreamer-allocators-1.0)
target_include_directories(stereo_vio PRIVATE "${RGA_INCLUDE_DIR}")
target_link_libraries(stereo_vio "${RGA_LIBRARY}" PkgConfig::ALLOCATORS)
add_executable(schur_euroc src/euroc.cpp)
target_link_libraries(schur_euroc schurvins_core)
install(TARGETS schur_euroc DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/schur-profile DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  enable_testing()
  add_executable(equidistant_roundtrip test/equidistant_roundtrip.cpp)
  target_include_directories(equidistant_roundtrip PRIVATE "${UP}/vikit/vikit_cameras/include")
  target_link_libraries(equidistant_roundtrip Eigen3::Eigen yaml-cpp glog::glog)
  add_test(NAME online_equidistant_roundtrip COMMAND equidistant_roundtrip
    "${CMAKE_CURRENT_SOURCE_DIR}/config/online/stereo.yaml")
endif()
ament_package()
