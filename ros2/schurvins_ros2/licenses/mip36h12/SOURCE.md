# ArUco MIP 36h12 codebook

The 250 IDs and four rotations in `include/camera_vio/detail/mip36h12_bytes.inc` are copied as numeric data from `DICT_ARUCO_MIP_36h12_BYTES` in OpenCV 4.11.0. Row order and byte values are preserved. The build uses the target OpenCV 4.6 dictionary API, with a five-bit correction ceiling rather than the newer preset's advertised value of 12.

- OpenCV commit `31b0eeea0b44b370fd0712312df4214d4ae1b158`
- [Dictionary source](https://github.com/opencv/opencv/blob/31b0eeea0b44b370fd0712312df4214d4ae1b158/modules/objdetect/src/aruco/predefined_dictionaries.hpp), Git blob `2f22e38655a206ba68f35506c97672aed6c1e1d9`
- [License](https://github.com/opencv/opencv/blob/31b0eeea0b44b370fd0712312df4214d4ae1b158/LICENSE), Git blob `d645695673349e3947e8e5ae42332d0ac3164cd7`
- Independent oracle [AprilRobotics codebook](https://github.com/AprilRobotics/apriltag/blob/master/aruco/tagArucoMIP36h12.c), Git blob `672a681f07e27791cabe914dcccb5e7f8a9b86b5`. All 250 decoded 8×8 grids matched OpenCV's generated tag images in the same orientation.
