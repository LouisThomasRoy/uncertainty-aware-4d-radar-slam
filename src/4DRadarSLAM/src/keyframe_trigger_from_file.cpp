// keyframeTriggerFromFile.cpp
// Standalone ROS node that reads keyframe timestamps from a text file
// (one Unix timestamp per line, e.g. the times.txt produced by a previous
// SC-LIO-SAM or 4DRadarSLAM run) and publishes a std_msgs/Header on
// /keyframe_trigger at each of those simulation-time moments.
//
// This allows the 4DRadarSLAM pipeline to run *without* the LiDAR pipeline,
// while still producing keyframes at the exact same timestamps that SC-LIO-SAM
// would have triggered.
//
// Parameters
// ----------
//   ~times_file  (string)  – path to a text file with one timestamp per line
//   ~lookahead   (double)  – how far ahead of the current sim-time to schedule
//                            the next timer callback [seconds, default 0.05]

#include <ros/ros.h>
#include <std_msgs/Header.h>

#include <fstream>
#include <string>
#include <vector>
#include <algorithm>
#include <iomanip>
#include <limits>

class KeyframeTriggerFromFile
{
public:
    KeyframeTriggerFromFile(ros::NodeHandle& nh, ros::NodeHandle& pnh)
        : next_idx_(0)
    {
        // Read parameters
        std::string times_file;
        if (!pnh.getParam("times_file", times_file))
        {
            ROS_FATAL("[keyframeTriggerFromFile] Missing required parameter ~times_file");
            ros::shutdown();
            return;
        }
        lookahead_ = pnh.param<double>("lookahead", 0.05);

        // Load timestamps from file
        if (!loadTimestamps(times_file))
        {
            ROS_FATAL("[keyframeTriggerFromFile] Failed to load timestamps from %s",
                      times_file.c_str());
            ros::shutdown();
            return;
        }

        // Sort timestamps (should already be sorted, but be safe)
        std::sort(timestamps_.begin(), timestamps_.end());

        ROS_INFO("[keyframeTriggerFromFile] Loaded %zu keyframe timestamps from %s",
                 timestamps_.size(), times_file.c_str());
        ROS_INFO("[keyframeTriggerFromFile]   first = %.6f, last = %.6f",
                 timestamps_.front(), timestamps_.back());

        trigger_pub_ = nh.advertise<std_msgs::Header>("/keyframe_trigger", 10);

        // Use a repeating wall timer to poll sim-time and publish triggers.
        // We use a wall timer because sim-time may not be advancing yet at
        // startup (waiting for /clock from rosbag play).
        poll_timer_ = nh.createWallTimer(ros::WallDuration(0.01),
                                         &KeyframeTriggerFromFile::pollCallback, this);
    }

private:
    bool loadTimestamps(const std::string& path)
    {
        std::ifstream ifs(path);
        if (!ifs.is_open())
        {
            ROS_ERROR("[keyframeTriggerFromFile] Cannot open file: %s", path.c_str());
            return false;
        }

        std::string line;
        while (std::getline(ifs, line))
        {
            // Skip empty lines and comments
            if (line.empty() || line[0] == '#')
                continue;

            try
            {
                double t = std::stod(line);
                timestamps_.push_back(t);
            }
            catch (const std::exception& e)
            {
                ROS_WARN("[keyframeTriggerFromFile] Skipping unparseable line: '%s'",
                         line.c_str());
            }
        }

        return !timestamps_.empty();
    }

    void pollCallback(const ros::WallTimerEvent& /*event*/)
    {
        // Don't do anything until sim-time is live
        ros::Time now = ros::Time::now();
        if (now.isZero())
            return;

        double t_now = now.toSec();

        // Publish all triggers whose timestamps have been reached
        while (next_idx_ < timestamps_.size() && timestamps_[next_idx_] <= t_now + lookahead_)
        {
            std_msgs::Header h;
            h.stamp.fromSec(timestamps_[next_idx_]);
            h.frame_id = "keyframe_trigger";
            trigger_pub_.publish(h);

            ROS_DEBUG("[keyframeTriggerFromFile] Trigger %zu / %zu at t=%.6f (sim=%.6f)",
                      next_idx_ + 1, timestamps_.size(),
                      timestamps_[next_idx_], t_now);
            next_idx_++;
        }

        // Shut down once all triggers have been published
        if (next_idx_ >= timestamps_.size())
        {
            ROS_INFO("[keyframeTriggerFromFile] All %zu triggers published. Node will stay alive.",
                     timestamps_.size());
            poll_timer_.stop();
        }
    }

    ros::Publisher trigger_pub_;
    ros::WallTimer poll_timer_;

    std::vector<double> timestamps_;
    size_t next_idx_;
    double lookahead_;
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "keyframe_trigger_from_file");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");
    KeyframeTriggerFromFile node(nh, pnh);
    ros::spin();
    return 0;
}
