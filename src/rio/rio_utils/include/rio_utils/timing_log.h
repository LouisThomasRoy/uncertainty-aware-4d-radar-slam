// Per-event wall-clock timing of processing stages.
//
// Each event is one call of a stage (a scan, a registration, a graph update, ...). Its duration is measured with
// std::chrono::steady_clock and appended to <log dir>/timing_<name>.csv, where <log dir> is the ROS log directory of
// the run (ros::file_log::getLogDirectory(), e.g. ~/.ros/log/<run_id>). Columns:
//   key      stage name
//   wall_s   ros::WallTime at the end of the event [s]
//   stamp    data stamp the event belongs to (sim time or message stamp) [s]
//   ms       duration [ms]
//   count    stage-specific size (points, keyframes, iterations, ...), -1 if none
// The file is flushed every 256 events, at least once per second of events, and by flush(). summary() gives n, mean,
// median, p95 and max per stage; it is printed at destruction. Timing reads the clock only and never changes what a stage
// computes.
#pragma once

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <map>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <ros/file_log.h>
#include <ros/time.h>

namespace rio
{
class TimingLog
{
public:
  using Clock = std::chrono::steady_clock;

  explicit TimingLog(const std::string& name) : name_(name) {}

  ~TimingLog()
  {
    const std::string s = summary();
    if (!s.empty())
      std::printf("%s", s.c_str());
    std::fflush(stdout);
  }

  TimingLog(const TimingLog&) = delete;
  TimingLog& operator=(const TimingLog&) = delete;

  static Clock::time_point now() { return Clock::now(); }

  /**
   * @brief Records one event of stage key that started at t0 and ends now; returns its duration [ms]
   */
  double record(const char* key, const Clock::time_point& t0, const double stamp, const long count = -1)
  {
    const double ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
    const double wall = ros::WallTime::now().toSec();
    std::lock_guard<std::mutex> lock(mutex_);
    if (!opened_)
      open();
    if (file_.is_open())
    {
      char line[160];
      std::snprintf(line, sizeof(line), "%s,%.6f,%.6f,%.4f,%ld\n", key, wall, stamp, ms, count);
      file_ << line;
      if (++unflushed_ >= 256 || wall - last_flush_wall_ >= 1.0)
      {
        file_.flush();
        unflushed_ = 0;
        last_flush_wall_ = wall;
      }
    }
    samples_[key].push_back(static_cast<float>(ms));
    return ms;
  }

  /**
   * @brief Records the enclosing scope as one event of stage key, unless cancelled
   */
  class Scope
  {
  public:
    Scope(TimingLog& log, const char* key, const double stamp, const long count = -1)
      : log_(log), key_(key), stamp_(stamp), count_(count), t0_(Clock::now())
    {
    }
    ~Scope()
    {
      if (active_)
        log_.record(key_, t0_, stamp_, count_);
    }
    void cancel() { active_ = false; }
    void setCount(const long count) { count_ = count; }

  private:
    TimingLog& log_;
    const char* key_;
    double stamp_;
    long count_;
    Clock::time_point t0_;
    bool active_ = true;
  };

  /**
   * @brief Writes the buffered events to the CSV file
   */
  void flush()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    flushUnlocked();
  }

  /**
   * @brief n, mean, median, p95 and max [ms] of every stage, one line per stage
   */
  std::string summary()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    flushUnlocked();
    std::ostringstream ss;
    for (const auto& kv : samples_)
    {
      std::vector<float> v = kv.second;
      if (v.empty())
        continue;
      std::sort(v.begin(), v.end());
      double sum = 0.0;
      for (const float x : v)
        sum += x;
      const auto rank = [&v](const double q) {
        const size_t i = static_cast<size_t>(q * static_cast<double>(v.size()));
        return v[std::min(i, v.size() - 1)];
      };
      char line[256];
      std::snprintf(line, sizeof(line),
                    "[timing] %s/%s n=%zu mean_ms=%.3f median_ms=%.3f p95_ms=%.3f max_ms=%.3f total_s=%.3f\n",
                    name_.c_str(), kv.first.c_str(), v.size(), sum / static_cast<double>(v.size()), rank(0.5),
                    rank(0.95), v.back(), sum / 1.0e3);
      ss << line;
    }
    return ss.str();
  }

private:
  void flushUnlocked()
  {
    if (file_.is_open())
      file_.flush();
    unflushed_ = 0;
  }

  void open()
  {
    opened_ = true;
    const std::string dir = ros::file_log::getLogDirectory();
    if (dir.empty())
      return;
    const std::string path = dir + "/timing_" + name_ + ".csv";
    std::ifstream exists(path);
    const bool write_header = !exists.good();
    file_.open(path, std::ios::app);
    if (file_.is_open() && write_header)
      file_ << "key,wall_s,stamp,ms,count\n";
  }

  const std::string name_;
  std::mutex mutex_;
  std::ofstream file_;
  bool opened_ = false;
  int unflushed_ = 0;
  double last_flush_wall_ = 0.0;
  std::map<std::string, std::vector<float>> samples_;
};

}  // namespace rio
