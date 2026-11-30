"""omni-robot landmark SLAM and localization health (design.md 10): AprilTags on the walls as unknown landmarks in a
factor graph with the odometry and the lidar's poses; how sure the robot is of where it is, and what it does about
it. ROS-free cores (tags, graph, tagmap, health); tag_slam_node.py is the ROS node.

Nov 28: the lidar against the saved map, no tags needed (loc_monitor_node.py, on in the robot / arm steps): the
localization's health from the share of the scan the map explains (scanmatch, lochealth), global relocalization when
lost, and the house's doors as known objects with their state from the lidar (doors)."""
