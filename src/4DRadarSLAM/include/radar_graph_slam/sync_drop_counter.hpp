// SPDX-License-Identifier: BSD-2-Clause
//
// Detects messages of one input of a message_filters synchronizer that never
// reach the synchronized callback (dropped by a full queue).  Register
// arrived() on the input's subscriber and call used() with the stamp of that
// input's message in the synchronized callback: every message that arrived
// before it and is older was dropped.  Assumes the input arrives in stamp
// order, as the radar clouds and everything derived from them do.
#pragma once

#include <cstddef>
#include <deque>
#include <mutex>
#include <ros/time.h>

namespace radar_graph_slam {

// Synchronizer queue per input for the cloud pipelines (the subscribers
// themselves are unbounded): far above the backlog a burst of large clouds
// builds while registration runs behind (tens of clouds at 1x).
constexpr unsigned kInputSyncQueue = 1000;

class SyncDropCounter {
public:
  void arrived(const ros::Time& stamp) {
    std::lock_guard<std::mutex> lock(mutex_);
    pending_.push_back(stamp);
  }

  /** @return the number of messages older than @p stamp that were never used. */
  size_t used(const ros::Time& stamp) {
    std::lock_guard<std::mutex> lock(mutex_);
    size_t n = 0;
    while (!pending_.empty() && pending_.front() <= stamp) {
      if (pending_.front() < stamp) ++n;
      pending_.pop_front();
    }
    total_ += n;
    return n;
  }

  size_t total() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return total_;
  }

private:
  mutable std::mutex mutex_;
  std::deque<ros::Time> pending_;
  size_t total_ = 0;
};

}  // namespace radar_graph_slam
