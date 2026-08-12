#!/usr/bin/env python3

import os

import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path


def parse_tum_file(tum_file, frame_id):
    poses = []
    with open(tum_file, "r", encoding="utf-8") as f:
        for line_num, raw in enumerate(f, start=1):
            line = raw.strip()
            if not line or line.startswith("#"):
                continue

            parts = line.split()
            if len(parts) < 8:
                rospy.logwarn("Skipping malformed TUM line %d: '%s'", line_num, line)
                continue

            try:
                t = float(parts[0])
                tx = float(parts[1])
                ty = float(parts[2])
                tz = float(parts[3])
                qx = float(parts[4])
                qy = float(parts[5])
                qz = float(parts[6])
                qw = float(parts[7])
            except ValueError:
                rospy.logwarn("Skipping non-numeric TUM line %d: '%s'", line_num, line)
                continue

            pose = PoseStamped()
            pose.header.frame_id = frame_id
            if t > 0.0:
                pose.header.stamp = rospy.Time.from_sec(t)
            pose.pose.position.x = tx
            pose.pose.position.y = ty
            pose.pose.position.z = tz
            pose.pose.orientation.x = qx
            pose.pose.orientation.y = qy
            pose.pose.orientation.z = qz
            pose.pose.orientation.w = qw
            poses.append(pose)

    return poses


def main():
    rospy.init_node("publish_ground_truth_tum")

    tum_file = rospy.get_param("~tum_file", "")
    frame_id = rospy.get_param("~frame_id", "radar_map")
    topic = rospy.get_param("~topic", "/ground_truth_path")
    publish_rate = float(rospy.get_param("~publish_rate", 1.0))

    if not tum_file:
        rospy.logfatal("Parameter ~tum_file is empty.")
        return

    if not os.path.isfile(tum_file):
        rospy.logfatal("Ground-truth TUM file not found: %s", tum_file)
        return

    poses = parse_tum_file(tum_file, frame_id)
    if not poses:
        rospy.logfatal("No valid poses parsed from TUM file: %s", tum_file)
        return

    path_msg = Path()
    path_msg.header.frame_id = frame_id
    path_msg.poses = poses

    pub = rospy.Publisher(topic, Path, queue_size=1, latch=True)

    rospy.loginfo(
        "Publishing ground-truth path from '%s' (%d poses) on %s in frame %s",
        tum_file,
        len(poses),
        topic,
        frame_id,
    )

    rate_hz = max(publish_rate, 0.1)
    rate = rospy.Rate(rate_hz)
    while not rospy.is_shutdown():
        path_msg.header.stamp = rospy.Time.now()
        pub.publish(path_msg)
        rate.sleep()


if __name__ == "__main__":
    main()
