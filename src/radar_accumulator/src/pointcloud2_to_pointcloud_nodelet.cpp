/**
 * pointcloud2_to_pointcloud_nodelet.cpp
 *
 * Converts accumulated PointCloud2 (from OnlineRadarAccumulatorNodelet) to the
 * legacy sensor_msgs/PointCloud format expected by 4DRadarSLAM's
 * PreprocessingNodelet.
 *
 * Field mapping:
 *   PointCloud2 "x","y","z"       -> PointCloud.points + channels "x","y","z" (implicit)
 *   PointCloud2 "velocity"        -> channel "doppler"
 *   PointCloud2 "intensity"       -> channel "intensity"
 *   PointCloud2 "cov_xx".."cov_zz"-> channels "cov_xx","cov_xy","cov_xz","cov_yy","cov_yz","cov_zz"
 *
 * Parameters:
 *   input_topic   (string) default "/radar/accumulated"
 *   output_topic  (string) default "/radar_converted"
 */

#include <ros/ros.h>
#include <nodelet/nodelet.h>
#include <pluginlib/class_list_macros.h>

#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/PointCloud.h>
#include <sensor_msgs/ChannelFloat32.h>
#include <geometry_msgs/Point32.h>

#include <cstring>

namespace radar_accumulator {

class PointCloud2ToPointCloudNodelet : public nodelet::Nodelet {
public:
  virtual void onInit() {
    nh_  = getNodeHandle();
    pnh_ = getPrivateNodeHandle();

    const std::string in_topic  = pnh_.param<std::string>("input_topic",  "/radar/accumulated");
    const std::string out_topic = pnh_.param<std::string>("output_topic", "/radar_converted");

    sub_ = nh_.subscribe(in_topic, 10,
                         &PointCloud2ToPointCloudNodelet::cloudCb, this);
    pub_ = nh_.advertise<sensor_msgs::PointCloud>(out_topic, 10);

    // Offset added to the raw intensity (cross-section) field when writing the
    // "Power" channel.  The offline convert_bag_4dradarslam.py applies
    // snr = intensity + 30  so that raw cross-section values (often negative
    // dBsm) become positive SNR values that pass the PreprocessingNodelet
    // power_threshold (default 0) and the ego-velocity min_db filter (default 5).
    power_offset_ = pnh_.param<double>("power_offset", 30.0);

    NODELET_INFO("[PC2ToPC] %s -> %s  power_offset=%.1f",
                 in_topic.c_str(), out_topic.c_str(), power_offset_);
  }

private:
  void cloudCb(const sensor_msgs::PointCloud2ConstPtr& in) {
    if (pub_.getNumSubscribers() == 0) return;

    // --- locate field byte offsets in PointCloud2 ---
    int off_x = -1, off_y = -1, off_z = -1;
    int off_vel = -1, off_inten = -1;
    int off_cxx = -1, off_cxy = -1, off_cxz = -1;
    int off_cyy = -1, off_cyz = -1, off_czz = -1;

    for (const auto& f : in->fields) {
      if      (f.name == "x")       off_x   = static_cast<int>(f.offset);
      else if (f.name == "y")       off_y   = static_cast<int>(f.offset);
      else if (f.name == "z")       off_z   = static_cast<int>(f.offset);
      else if (f.name == "velocity")  off_vel  = static_cast<int>(f.offset);
      else if (f.name == "intensity") off_inten = static_cast<int>(f.offset);
      else if (f.name == "cov_xx")  off_cxx = static_cast<int>(f.offset);
      else if (f.name == "cov_xy")  off_cxy = static_cast<int>(f.offset);
      else if (f.name == "cov_xz")  off_cxz = static_cast<int>(f.offset);
      else if (f.name == "cov_yy")  off_cyy = static_cast<int>(f.offset);
      else if (f.name == "cov_yz")  off_cyz = static_cast<int>(f.offset);
      else if (f.name == "cov_zz")  off_czz = static_cast<int>(f.offset);
    }

    if (off_x < 0 || off_y < 0 || off_z < 0) {
      NODELET_WARN_ONCE("[PC2ToPC] input cloud missing x/y/z fields");
      return;
    }

    const int n_pts   = static_cast<int>(in->width * in->height);
    const uint32_t ps = in->point_step;

    const bool has_cov = (off_cxx >= 0);

    sensor_msgs::PointCloud out;
    out.header = in->header;
    out.points.resize(static_cast<size_t>(n_pts));

    // Always provide at least Doppler and Power channels (capitalised to match
    // 4DRadarSLAM PreprocessingNodelet's find_channel_idx("Doppler") / ("Power"))
    sensor_msgs::ChannelFloat32 ch_doppler, ch_power;
    ch_doppler.name = "Doppler";  ch_doppler.values.resize(static_cast<size_t>(n_pts), 0.f);
    ch_power.name   = "Power";    ch_power.values.resize(static_cast<size_t>(n_pts), 0.f);

    sensor_msgs::ChannelFloat32 ch_cxx, ch_cxy, ch_cxz, ch_cyy, ch_cyz, ch_czz;
    if (has_cov) {
      ch_cxx.name = "cov_xx"; ch_cxx.values.resize(static_cast<size_t>(n_pts), 0.f);
      ch_cxy.name = "cov_xy"; ch_cxy.values.resize(static_cast<size_t>(n_pts), 0.f);
      ch_cxz.name = "cov_xz"; ch_cxz.values.resize(static_cast<size_t>(n_pts), 0.f);
      ch_cyy.name = "cov_yy"; ch_cyy.values.resize(static_cast<size_t>(n_pts), 0.f);
      ch_cyz.name = "cov_yz"; ch_cyz.values.resize(static_cast<size_t>(n_pts), 0.f);
      ch_czz.name = "cov_zz"; ch_czz.values.resize(static_cast<size_t>(n_pts), 0.f);
    }

    for (int i = 0; i < n_pts; ++i) {
      const uint8_t* src = &in->data[static_cast<size_t>(i) * ps];
      auto readF = [&](int off) -> float {
        float v; std::memcpy(&v, src + off, sizeof(float)); return v;
      };
      out.points[static_cast<size_t>(i)].x = readF(off_x);
      out.points[static_cast<size_t>(i)].y = readF(off_y);
      out.points[static_cast<size_t>(i)].z = readF(off_z);
      if (off_vel   >= 0) ch_doppler.values[static_cast<size_t>(i)] = readF(off_vel);
      if (off_inten >= 0) ch_power.values[static_cast<size_t>(i)]   =
          readF(off_inten) + static_cast<float>(power_offset_);
      if (has_cov) {
        ch_cxx.values[static_cast<size_t>(i)] = readF(off_cxx);
        ch_cxy.values[static_cast<size_t>(i)] = readF(off_cxy);
        ch_cxz.values[static_cast<size_t>(i)] = readF(off_cxz);
        ch_cyy.values[static_cast<size_t>(i)] = readF(off_cyy);
        ch_cyz.values[static_cast<size_t>(i)] = readF(off_cyz);
        ch_czz.values[static_cast<size_t>(i)] = readF(off_czz);
      }
    }

    out.channels.push_back(ch_doppler);
    out.channels.push_back(ch_power);
    if (has_cov) {
      out.channels.push_back(ch_cxx);
      out.channels.push_back(ch_cxy);
      out.channels.push_back(ch_cxz);
      out.channels.push_back(ch_cyy);
      out.channels.push_back(ch_cyz);
      out.channels.push_back(ch_czz);
    }

    pub_.publish(out);
  }

  ros::NodeHandle nh_, pnh_;
  ros::Subscriber sub_;
  ros::Publisher  pub_;
  double power_offset_ = 30.0;
};

}  // namespace radar_accumulator

PLUGINLIB_EXPORT_CLASS(radar_accumulator::PointCloud2ToPointCloudNodelet,
                       nodelet::Nodelet)
