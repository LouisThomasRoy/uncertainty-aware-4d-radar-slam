#!/usr/bin/env python3
"""
save_xrio_extrinsics.py
=======================
Subscribes to /rio/state and continuously writes the estimated radar extrinsic
calibrations to a CSV file so their evolution over the trajectory can be plotted.

Output: <output_dir>/xrio_extrinsics.csv

CSV columns:
  t                    ROS timestamp [s]
  radar_id             radar index (0, 1, 2, ...)
  l_b_r_x, l_b_r_y, l_b_r_z   lever arm translation in body frame [m]
  q_b_r_w, q_b_r_x, q_b_r_y, q_b_r_z   quaternion body->radar (Hamilton)
  eul_roll_deg, eul_pitch_deg, eul_yaw_deg   Euler angles [deg], ZYX intrinsic

The file is flushed after every row so data survives a hard kill (Ctrl-C).
"""

import os
import sys

import rospy
from x_rio.msg import XRioState


class ExtrinsicsLogger:
    def __init__(self):
        output_dir = rospy.get_param("~output_dir", "")
        if not output_dir:
            rospy.logfatal("save_xrio_extrinsics: ~output_dir parameter is empty!")
            sys.exit(1)

        self.csv_path = os.path.join(output_dir, "xrio_extrinsics.csv")
        self._file = None
        self._n_written = 0

        try:
            self._file = open(self.csv_path, "w", encoding="utf-8")
        except IOError as e:
            rospy.logfatal("save_xrio_extrinsics: cannot open '%s': %s", self.csv_path, e)
            sys.exit(1)

        # Write header
        header = (
            "t,radar_id,"
            "l_b_r_x,l_b_r_y,l_b_r_z,"
            "q_b_r_w,q_b_r_x,q_b_r_y,q_b_r_z,"
            "eul_roll_deg,eul_pitch_deg,eul_yaw_deg\n"
        )
        self._file.write(header)
        self._file.flush()

        self._warned_empty = False

        self.sub = rospy.Subscriber("/rio/state", XRioState, self._callback, queue_size=10)

        rospy.on_shutdown(self._on_shutdown)
        rospy.loginfo("save_xrio_extrinsics: logging to '%s'", self.csv_path)

    def _callback(self, msg):
        """Append one row per radar to the CSV."""
        if len(msg.l_b_r) == 0:
            if not self._warned_empty:
                rospy.logwarn(
                    "save_xrio_extrinsics: /rio/state has no extrinsics arrays. "
                    "Is estimate_extrinsics:=true? No data will be logged."
                )
                self._warned_empty = True
            return

        t = msg.header.stamp.to_sec()

        for i in range(len(msg.l_b_r)):
            l_vec = msg.l_b_r[i]
            q_msg = msg.q_b_r[i]
            eul_vec = msg.eul_b_r_deg[i]

            row = (
                f"{t:.6f},{i},"
                f"{l_vec.x:.6f},{l_vec.y:.6f},{l_vec.z:.6f},"
                f"{q_msg.w:.9f},{q_msg.x:.9f},{q_msg.y:.9f},{q_msg.z:.9f},"
                f"{eul_vec.x:.6f},{eul_vec.y:.6f},{eul_vec.z:.6f}\n"
            )
            self._file.write(row)
            self._n_written += 1

        self._file.flush()

    def _on_shutdown(self):
        if self._file is not None:
            self._file.close()
            self._file = None
        rospy.loginfo("save_xrio_extrinsics: wrote %d rows to '%s'", self._n_written, self.csv_path)


def main():
    rospy.init_node("save_xrio_extrinsics")
    ExtrinsicsLogger()
    rospy.spin()


if __name__ == "__main__":
    main()
