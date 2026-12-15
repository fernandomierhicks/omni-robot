"""omni_vio (design.md 4.15, proposal): stereo visual-inertial odometry, OpenVINS run as a black box and watched.
ROS-free cores: frames, config (OpenVINS's files from TF and camera_info), monitor (health, the EKF's gate, drift, slip,
odometry factors). The node: vio_node (vio_monitor)."""
