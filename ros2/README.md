# SchurVINS on Ubuntu 22.04 and ROS 2 Humble

From the repository root, source Humble and build the stereo core with GCC, Eigen 3, OpenCV 4, Boost, yaml-cpp, glog and gflags installed. Build only the ament package to exclude the upstream ROS 1 packages.

```bash
source /opt/ros/humble/setup.bash
mkdir -p ros2/deps
vcs import ros2/deps < ros2/dependencies.repos
cmake -S ros2/deps/opengv -B build/opengv -DBUILD_SHARED_LIBS=ON \
  '-DCMAKE_CXX_FLAGS=-I/usr/include/eigen3 -I/usr/include/eigen3/unsupported'
cmake --build build/opengv --target opengv -j2
colcon build --paths ros2/schurvins_ros2 --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DOPENGV_INCLUDE_DIR="$PWD/ros2/deps/opengv/include" \
  -DOPENGV_LIBRARY="$PWD/build/opengv/libopengv.so"
```

Keep the OpenGV shared library available at runtime. The Humble core branch contains the upstream stereo estimator and a build-time adaptation of the ROS 1 factory.
