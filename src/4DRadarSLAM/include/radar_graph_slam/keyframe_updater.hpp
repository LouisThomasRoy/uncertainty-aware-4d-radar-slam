// SPDX-License-Identifier: BSD-2-Clause

#ifndef KEYFRAME_UPDATER_HPP
#define KEYFRAME_UPDATER_HPP

#include <atomic>
#include <cmath>

#include <ros/ros.h>
#include <Eigen/Dense>
#include <boost/optional.hpp>

#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Header.h>

namespace radar_graph_slam {

/**
 * @brief this class decides if a new frame should be registered to the pose graph as a keyframe.
 *
 * Two modes of operation (controlled by the ~use_external_trigger parameter):
 *
 *   1. **External trigger mode** (use_external_trigger = true, default)
 *      Decision is driven by an external /keyframe_trigger topic (std_msgs/Header) published by
 *      either the keyframeTrigger node (live LIO-SAM odometry) or keyframeTriggerFromFile node
 *      (replaying timestamps from a file).  Using a shared trigger ensures that SC-LIO-SAM and
 *      4DRadarSLAM produce keyframes at geometrically identical robot positions.
 *
 *   2. **Self-trigger mode** (use_external_trigger = false)
 *      The radar pipeline decides on its own when to create keyframes, using the
 *      keyframe_delta_trans (metres) and keyframe_delta_angle (radians) thresholds.
 *      This mode is fully deterministic (no timing dependency on an external trigger)
 *      and produces repeatable results across runs.
 */
class KeyframeUpdater {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  /**
   * @brief constructor
   * @param pnh  private NodeHandle used to read parameters and create the subscriber
   */
  KeyframeUpdater(ros::NodeHandle& pnh) : is_first(true), prev_keypose(Eigen::Isometry3d::Identity()) {
    keyframe_delta_trans = pnh.param<double>("keyframe_delta_trans", 2.0);
    keyframe_delta_angle = pnh.param<double>("keyframe_delta_angle", 2.0);
    keyframe_delta_time  = pnh.param<double>("keyframe_delta_time",  0.2);
    keyframe_min_size    = pnh.param<int>   ("keyframe_min_size",    1000);

    use_external_trigger_ = pnh.param<bool>("use_external_trigger", true);
    xrio_only_trigger_ = pnh.param<bool>("xrio_only_vertex_trigger", false);

    accum_distance = 0.0;

    if (xrio_only_trigger_) {
      ROS_INFO("[KeyframeUpdater] xrio_only vertex trigger enabled: "
               "only x_rio odometry may create new vertices.");
    }

    if (use_external_trigger_) {
      // Subscribe to the shared keyframe trigger.
      // The trigger is published by the keyframeTrigger node (watching
      // /lio_sam/mapping/odometry_incremental) or keyframeTriggerFromFile.
      trigger_sub_ = pnh.subscribe("/keyframe_trigger", 10,
                                   &KeyframeUpdater::triggerCallback, this);
      ROS_INFO("[KeyframeUpdater] External trigger mode: "
               "listening on /keyframe_trigger");
    } else {
      ROS_INFO("[KeyframeUpdater] Self-trigger mode: "
               "delta_trans=%.2f m, delta_angle=%.3f rad (%.1f deg)",
               keyframe_delta_trans, keyframe_delta_angle,
               keyframe_delta_angle * 180.0 / M_PI);
    }
  }

  /**
   * @brief decide if a new frame should be registered to the graph
   * @param pose            current scan-matching pose
   * @param stamp           timestamp of the frame
   * @param secondary_pose  optional secondary odometry pose (e.g. x_rio).
   *                        In self-trigger mode a keyframe is accepted when
   *                        EITHER pose exceeds the configured thresholds.
   *                        Ignored in external-trigger mode.
   * @return true if this frame should become a keyframe
   */
  bool decide(const Eigen::Isometry3d& pose, const ros::Time& /*stamp*/,
              const boost::optional<Eigen::Isometry3d>& secondary_pose = boost::none) {
    // The very first frame is always accepted so the graph is initialised.
    if (is_first) {
      is_first = false;
      prev_keypose = pose;
      // Initialise secondary tracker from the xrio pose if available so that
      // subsequent delta checks stay within the xrio coordinate frame.
      // If no xrio pose is available yet, leave it unset — the secondary check
      // is skipped until we have a valid reference point.
      if (secondary_pose)
        prev_keypose_secondary = *secondary_pose;
      return true;
    }

    // ── Secondary (xrio) trigger — runs in BOTH trigger modes ──
    // Always evaluated first so that, regardless of whether external or
    // self-trigger mode is active, a keyframe is inserted as soon as xrio has
    // moved past the threshold from the last accepted keyframe.
    // This is the key fix for the case where scan-matching is stuck but xrio
    // continues moving: external trigger mode would normally wait for a
    // /keyframe_trigger message that never arrives.
    bool sec_triggered = false;
    if (secondary_pose) {
      if (!prev_keypose_secondary) {
        // First valid secondary pose: store as reference, don't trigger yet.
        prev_keypose_secondary = *secondary_pose;
      } else {
        sec_triggered = poseExceedsThreshold(*secondary_pose, *prev_keypose_secondary);
      }
    }

    if (!sec_triggered) {
      if (xrio_only_trigger_) {
        // Only x_rio may create vertices — discard any queued scan-match triggers
        // and reject this frame.
        trigger_count_.store(0, std::memory_order_release);
        return false;
      }
      if (use_external_trigger_) {
        // ── External trigger mode ──
        // Consume one pending trigger atomically.  Returns false if no trigger is queued.
        if (trigger_count_.fetch_sub(1, std::memory_order_acq_rel) <= 0) {
          // Restore: we decremented below zero, bring it back to 0.
          trigger_count_.fetch_add(1, std::memory_order_relaxed);
          return false;
        }
      } else {
        // ── Self-trigger mode ──
        if (!poseExceedsThreshold(pose, prev_keypose)) {
          return false;
        }
      }
    }

    // A vertex is being accepted.  In external-trigger mode, discard any
    // additional queued triggers that arrived simultaneously (e.g. a
    // scan-match trigger that raced with the xrio trigger in the same frame,
    // or multiple triggers that piled up while the radar pipeline was briefly
    // behind).  Keeping stale triggers would produce back-to-back vertices
    // at the same position.  The feedback loop (vertex_accepted topic) will
    // cause scan_matching_odometry to re-arm from this vertex position, so
    // any motion that actually occurs after this point will re-trigger cleanly.
    if (use_external_trigger_) {
      trigger_count_.store(0, std::memory_order_release);
    }

    // Accumulate travel distance for diagnostics / loop-closure distance checks.
    Eigen::Isometry3d delta = prev_keypose.inverse() * pose;
    accum_distance += delta.translation().norm();
    prev_keypose = pose;

    // Advance secondary tracker so the next decision is relative to this keyframe.
    // Only update when we actually have an xrio pose — don't mix frames by
    // falling back to the scan-match pose.
    if (secondary_pose) {
      prev_keypose_secondary = *secondary_pose;
    }

    return true;
  }

  /**
   * @brief Force-reset the scan-match keypose reference to @p pose without
   *        creating a keyframe.  Called by the front-end when it learns that
   *        the back-end created a vertex from a secondary source (e.g. xrio)
   *        so that the next scan-match trigger is measured from this vertex.
   */
  void resetKeypose(const Eigen::Isometry3d& pose) {
    prev_keypose = pose;
    // Do NOT reset prev_keypose_secondary here — that lives in a different
    // coordinate frame and is managed solely by decide().
    // Also discard any queued external triggers since the reference just moved.
    trigger_count_.store(0, std::memory_order_release);
  }

  /**
   * @brief the last keyframe's accumulated distance from the first keyframe
   * @return accumulated distance
   */
  double get_accum_distance() const {
    return accum_distance;
  }

private:
  /**
   * @brief returns true if @p pose has moved beyond either threshold relative to @p reference
   */
  bool poseExceedsThreshold(const Eigen::Isometry3d& pose,
                             const Eigen::Isometry3d& reference) const {  // NOLINT
    Eigen::Isometry3d delta = reference.inverse() * pose;
    double dx = delta.translation().norm();
    Eigen::Quaterniond dq(delta.linear());
    dq.normalize();
    double da = 2.0 * std::acos(std::min(1.0, std::abs(dq.w())));
    return (dx >= keyframe_delta_trans || da >= keyframe_delta_angle);
  }

  void triggerCallback(const std_msgs::Header::ConstPtr& /*msg*/)
  {
    trigger_count_.fetch_add(1, std::memory_order_relaxed);
  }

  // Parameters
  double keyframe_delta_trans;
  double keyframe_delta_angle;
  double keyframe_delta_time;
  std::size_t keyframe_min_size;

  // Mode selection
  bool use_external_trigger_;
  bool xrio_only_trigger_;

  bool is_first;
  double accum_distance;
  Eigen::Isometry3d prev_keypose;
  boost::optional<Eigen::Isometry3d> prev_keypose_secondary;  // xrio pose at last keyframe; none until first xrio msg arrives

  // Trigger-based keyframe selection (only used when use_external_trigger_ == true).
  // Using an atomic counter (not a bool) so that triggers that arrive while
  // the radar pipeline is lagging are queued rather than silently dropped.
  // Each call to decide() consumes exactly one pending trigger, ensuring the
  // radar vertex count matches the LiDAR trigger count even under lag.
  std::atomic<int>  trigger_count_{0};
  ros::Subscriber   trigger_sub_;
};

}  // namespace radar_graph_slam

#endif  // KEYFRAME_UPDATER_HPP
