# RK native UnixFD input

Build the ament package on ARM64 with ROS 2 Jazzy, the public rkrobot-camera-api (0.3 or later), and GStreamer 1.24 UnixFD support. The main loop pulls a native side-by-side NV12 group, copies luma and the embedded IMU, releases the native sample, and synchronously advances SchurVINS. The embedded device clock is unwrapped before SI conversion. At most one stereo observation can wait for IMU coverage. A missing group or unprovable IMU interval ends the session. The camera owner and its installed receiver policy govern upstream buffering.

Launch stereo_vio with ROS parameters config_file, calibration_file, site_file and trace_dir. site_file is the site estimator YAML under /schurvins/ros__parameters. The core and calibration come from the explicit file arguments. Set max_groups for a bounded test. Only fresh tracking poses are published. The optional debug_preview worker sends quarter-size side-by-side JPEGs; its one-slot mailbox can discard snapshots. It does not retain native samples.

groups.csv reports nanoseconds in the sensor clock, stage durations in milliseconds and frame age derived from GStreamer running time/PTS. NaN denotes unavailable PTS. receipt_to_output_ms uses a single host monotonic clock and includes waiting for the next IMU packet. The final image of a bounded run may lack subsequent IMU coverage.
