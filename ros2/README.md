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

## Relative stereo VIO

```bash
source install/setup.bash
ros2 run schurvins_ros2 stereo_vio --ros-args \
  -p config_file:="$PWD/svo_ros/param/vio_stereo.yaml" \
  -p calibration_file:="$PWD/svo_ros/param/calib/euroc_stereo.yaml"
```

Use the EuRoC calibration only for EuRoC input. Remap /cam0/image_raw and /cam1/image_raw to equally timestamped left and right images and /imu0 to the module IMU (rad/s and m/s²). The producer must unwrap device timestamps into the same ROS time domain before publication. The adapter rejects non-increasing IMU stamps, waits for IMU coverage, and publishes fresh tracking poses on /vio/pose in vio_world. /vio/status reports estimator stage. The reference frame is local to this run.
