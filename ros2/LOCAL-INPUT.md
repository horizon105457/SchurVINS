# RK native UnixFD input

Build the ament package on ARM64 with ROS 2 Jazzy, the public rkrobot-camera-api (0.3 or later), and GStreamer 1.24 UnixFD support. The main loop pulls a native side-by-side NV12 group, copies luma and the embedded IMU, releases the native sample, and synchronously advances SchurVINS. The embedded device clock is unwrapped before SI conversion. At most one stereo observation can wait for IMU coverage. A missing group or unprovable IMU interval ends the session. The camera owner and its installed receiver policy govern upstream buffering.

Launch stereo_vio with ROS parameters config_file, calibration_file, site_file and trace_dir. site_file is the site estimator YAML under /schurvins/ros__parameters. The core and calibration come from the explicit file arguments. Set max_groups for a bounded test. Only fresh tracking poses are published. The optional debug_preview worker sends quarter-size side-by-side JPEGs; its one-slot mailbox can discard snapshots. It does not retain native samples.

groups.csv reports nanoseconds in the sensor clock, stage durations in milliseconds and frame age derived from GStreamer running time/PTS. NaN denotes unavailable PTS. receipt_to_output_ms uses a single host monotonic clock and includes waiting for the next IMU packet. The final image of a bounded run may lack subsequent IMU coverage.

The CM5 native install uses `ros2/run-board` with independent online and EuRoC profiles.
The workspace next to the source checkout holds dependencies in deps, the installation
in install-formal, and external EuRoC sequences in datasets. Each run requires a new
output directory under /runs. Camera calibration is in the profile directory.
The online sensor scale and control socket are read from /etc/camera-vio/estimator.yaml.

    ros2/run-board euroc --dataset /datasets/MH_01_easy/mav0 --output /runs/mh01
    ros2/run-board online --max-groups 1800 --diagnostics --output /runs/static

AArch64 builds enable the TideSense FAST-10 detector/scorer and exact half-sample
implementation from HumpbackLab/tidesense commit 599426d285f5cc0c8053b32ce329b9e070788ec2.
The RK online target needs librga and im2d headers. Build-time dependencies and
datasets are external to the source checkout. Diagnostics add IMU and frontend trace
files and preserve per-frame processing and the original module IMU measurements.

For the native board build, bind the workspace at /work in the Jazzy build
container, provide the board librga.so at /usr/local/lib/librga.so, and run:

    source /opt/ros/jazzy/setup.bash
    cmake -S /work/source/ros2/schurvins_ros2 -B /work/build -DCMAKE_BUILD_TYPE=Release -DSCHURVINS_DEPS=/work/deps -DRGA_INCLUDE_DIR=/work/deps/librga/include -DRGA_LIBRARY=/usr/local/lib/librga.so -DCMAKE_INSTALL_PREFIX=/work/install-formal
    cmake --build /work/build -j3
    ctest --test-dir /work/build -R online_equidistant_roundtrip --output-on-failure
    cmake --install /work/build

The module's equidistant calibration enables bracket_inverse. This inverts
its monotone forward lens polynomial in the front hemisphere. Revalidate
pixel round-trip error if the lens coefficients or resolution change.

## Fixed Tag map initialization

The local ros2-jazzy-tag-init branch builds into /work/install-tag. Use the same
native build command with that install prefix, then run:

    ros2/run-board tag --output /runs/tag-trial --max-groups 1800 --diagnostics

Tag mode uses the board bridge's local DDS domain 87. The online and EuRoC
profiles retain isolated DDS networking. In Lichtblick select map as the 3D
fixed frame, enable TF, and display /vio/tag_pose. Observe /vio/tag_status
while waiting. /vio/pose is the unanchored pose in vio_world and can appear
before the map exists. Use a new output directory on each start.

The tag profile reuses the online calibration and defines MIP 36h12 ID 0
with printed outer marker side 0.200 m. The module IMU is the body origin.
map is gravity-level with its origin at the fixed tag center, +X along the
horizontal projection of the tag front normal and +Y completing the right-handed
frame. The transforms are map -> vio_world -> camera_imu_frame.

Initialization requires five consecutive healthy VIO frames (at least 20 edges
in the actual current visual update). Up to five latest-frame observations per
second use both eyes, IPPE hypotheses, stereo reprojection and a confidence
gate. Three accepted consistent observations confirm alignment. Frames with
nearly identical viewpoints do not independently tighten the covariance.
If status remains insufficient_information, keep both eyes on the tag and
translate gently to provide a second view. Once ready, hiding the tag preserves
the map alignment. A visible tag is checked again at most once per second;
its reprojection residual is logged without changing the alignment. A new
process must reacquire the anchor. Real-time visual-inertial odometry remains
subject to drift during occlusion.
