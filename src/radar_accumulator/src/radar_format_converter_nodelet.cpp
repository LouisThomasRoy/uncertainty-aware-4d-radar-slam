/**
 * radar_format_converter_nodelet.cpp
 *
 * Converts raw radar PointCloud2 messages (fields: x, y, z, velocity,
 * cross_section) to x_rio's expected RadarPointCloudType format (fields:
 * x, y, z, snr_db, v_doppler_mps, noise_db, range; stride 32 bytes) and
 * simultaneously publishes a per-scan trigger Header.
 *
 * This replaces the offline convert_bag_xrio.py format-conversion step,
 * allowing the online pipeline to feed data_ros1.bag directly into x_rio.
 *
 * Parameters (private):
 *   radar_topics       (vector<string>)  raw input topics, default ["/radar0","/radar1","/radar2"]
 *   noise_floor_offset (double)          SNR = cross_section + noise_floor_offset, default 30.0
 *   fixed_noise_db     (double)          constant noise_db value written to every point, default -1.0
 */

#include <ros/ros.h>
#include <nodelet/nodelet.h>
#include <pluginlib/class_list_macros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/PointField.h>
#include <std_msgs/Header.h>

#include <cmath>
#include <cstring>
#include <map>
#include <string>
#include <vector>

namespace radar_accumulator {

class RadarFormatConverterNodelet : public nodelet::Nodelet {
public:
  virtual void onInit() {
    nh_  = getNodeHandle();
    pnh_ = getPrivateNodeHandle();

    noise_floor_offset_ = pnh_.param<double>("noise_floor_offset", 30.0);
    fixed_noise_db_     = pnh_.param<double>("fixed_noise_db",     -1.0);

    std::vector<std::string> topics;
    pnh_.param("radar_topics", topics,
               std::vector<std::string>{"/radar0", "/radar1", "/radar2"});

    for (const auto& topic : topics) {
      // Derive a clean name for output topic prefix, e.g. "/radar0" → "radar0"
      std::string name = topic;
      if (!name.empty() && name[0] == '/') name = name.substr(1);

      scan_pubs_[topic]    = nh_.advertise<sensor_msgs::PointCloud2>("/" + name + "/scan",    32);
      trigger_pubs_[topic] = nh_.advertise<std_msgs::Header>        ("/" + name + "/trigger", 32);
      seq_counters_[topic] = 0u;

      subs_.push_back(
        nh_.subscribe<sensor_msgs::PointCloud2>(
          topic, 32,
          boost::bind(&RadarFormatConverterNodelet::cloudCb, this, _1, topic)));

      NODELET_INFO("[RadarFormatConverter] %s → /%s/scan + /%s/trigger",
                   topic.c_str(), name.c_str(), name.c_str());
    }
  }

private:
  // ---------------------------------------------------------------------------
  void cloudCb(const sensor_msgs::PointCloud2ConstPtr& msg,
               const std::string& topic) {
    // Locate required field byte offsets
    int off_x = -1, off_y = -1, off_z = -1, off_vel = -1, off_rcs = -1;
    for (const auto& f : msg->fields) {
      if      (f.name == "x")             off_x   = static_cast<int>(f.offset);
      else if (f.name == "y")             off_y   = static_cast<int>(f.offset);
      else if (f.name == "z")             off_z   = static_cast<int>(f.offset);
      else if (f.name == "velocity")      off_vel = static_cast<int>(f.offset);
      else if (f.name == "cross_section") off_rcs = static_cast<int>(f.offset);
    }

    if (off_x < 0 || off_y < 0 || off_z < 0 || off_vel < 0) {
      NODELET_WARN_THROTTLE(5.0,
        "[RadarFormatConverter] Missing required fields (x/y/z/velocity) in %s",
        topic.c_str());
      return;
    }

    const int      n_pts  = static_cast<int>(msg->width * msg->height);
    const uint32_t in_ps  = msg->point_step;

    // x_rio RadarPointCloudType layout (stride = 32 bytes):
    //   offset  0 : float x
    //   offset  4 : float y
    //   offset  8 : float z
    //   offset 12 : float data[3] = 1.0f  (PCL homogeneous padding)
    //   offset 16 : float snr_db
    //   offset 20 : float v_doppler_mps
    //   offset 24 : float noise_db
    //   offset 28 : float range
    constexpr uint32_t OUT_PS = 32u;

    sensor_msgs::PointCloud2 out;
    out.header       = msg->header;
    out.height       = 1;
    out.is_bigendian = false;
    out.is_dense     = true;
    out.point_step   = OUT_PS;

    auto addField = [&](const std::string& name, uint32_t off) {
      sensor_msgs::PointField pf;
      pf.name     = name;
      pf.offset   = off;
      pf.datatype = sensor_msgs::PointField::FLOAT32;
      pf.count    = 1;
      out.fields.push_back(pf);
    };
    addField("x",             0u);
    addField("y",             4u);
    addField("z",             8u);
    addField("snr_db",       16u);
    addField("v_doppler_mps",20u);
    addField("noise_db",     24u);
    addField("range",        28u);

    out.data.resize(static_cast<size_t>(n_pts) * OUT_PS, 0u);

    int valid = 0;
    for (int i = 0; i < n_pts; ++i) {
      const uint8_t* src = &msg->data[static_cast<size_t>(i) * in_ps];

      float x, y, z, vel, rcs = 0.f;
      std::memcpy(&x,   src + off_x,   sizeof(float));
      std::memcpy(&y,   src + off_y,   sizeof(float));
      std::memcpy(&z,   src + off_z,   sizeof(float));
      std::memcpy(&vel, src + off_vel, sizeof(float));
      if (off_rcs >= 0) std::memcpy(&rcs, src + off_rcs, sizeof(float));

      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;

      const float snr   = rcs + static_cast<float>(noise_floor_offset_);
      const float noise = static_cast<float>(fixed_noise_db_);
      const float range = std::sqrt(x * x + y * y + z * z);
      const float pad   = 1.0f;   // PCL homogeneous

      uint8_t* dst = &out.data[static_cast<size_t>(valid) * OUT_PS];
      std::memset(dst, 0, OUT_PS);
      std::memcpy(dst +  0, &x,     sizeof(float));
      std::memcpy(dst +  4, &y,     sizeof(float));
      std::memcpy(dst +  8, &z,     sizeof(float));
      std::memcpy(dst + 12, &pad,   sizeof(float));
      std::memcpy(dst + 16, &snr,   sizeof(float));
      std::memcpy(dst + 20, &vel,   sizeof(float));
      std::memcpy(dst + 24, &noise, sizeof(float));
      std::memcpy(dst + 28, &range, sizeof(float));
      ++valid;
    }

    out.width    = static_cast<uint32_t>(valid);
    out.row_step = OUT_PS * out.width;
    out.data.resize(static_cast<size_t>(valid) * OUT_PS);

    uint32_t& seq = seq_counters_[topic];
    out.header.seq = seq;
    scan_pubs_[topic].publish(out);

    // Trigger header: seq = seq + 1 (matches convert_bag_xrio.py convention)
    std_msgs::Header trig;
    trig.stamp    = msg->header.stamp;
    trig.frame_id = msg->header.frame_id;
    trig.seq      = seq + 1u;
    trigger_pubs_[topic].publish(trig);

    ++seq;
  }

  // ---------------------------------------------------------------------------
  ros::NodeHandle nh_, pnh_;
  std::vector<ros::Subscriber>            subs_;
  std::map<std::string, ros::Publisher>   scan_pubs_;
  std::map<std::string, ros::Publisher>   trigger_pubs_;
  std::map<std::string, uint32_t>         seq_counters_;
  double noise_floor_offset_;
  double fixed_noise_db_;
};

}  // namespace radar_accumulator

PLUGINLIB_EXPORT_CLASS(radar_accumulator::RadarFormatConverterNodelet,
                       nodelet::Nodelet)
