// SPDX-License-Identifier: Apache-2.0
#ifndef NEUPAN_ROS__TF_FRAME_FILTER_HPP_
#define NEUPAN_ROS__TF_FRAME_FILTER_HPP_

#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace neupan_ros
{
// Keep every ancestor needed by navigation, including intermediates discovered
// from /tf_static. Never infer a pose, alter a stamp, or refresh an old transform.
class TfFrameFilter
{
public:
  explicit TfFrameFilter(const std::vector<std::string> & targets)
  {
    for (const auto & frame : targets) {
      const auto normalized = normalize(frame);
      if (normalized.empty()) {
        throw std::invalid_argument("target_frames must not contain empty frames");
      }
      targets_.insert(normalized);
    }
    if (targets_.empty()) {
      throw std::invalid_argument("target_frames must not be empty");
    }
  }

  void observe(const std::string & parent, const std::string & child)
  {
    const auto p = normalize(parent);
    const auto c = normalize(child);
    if (p.empty() || c.empty()) {return;}
    const auto it = parents_.find(c);
    if (it == parents_.end() || it->second != p) {
      parents_[c] = p;
      dirty_ = true;
    }
  }

  bool required(const std::string & child)
  {
    if (dirty_) {
      needed_.clear();
      for (const auto & target : targets_) {
        auto frame = target;
        std::unordered_set<std::string> visited;
        while (visited.insert(frame).second) {
          needed_.insert(frame);
          const auto parent = parents_.find(frame);
          if (parent == parents_.end()) {break;}
          frame = parent->second;
        }
      }
      dirty_ = false;
    }
    return needed_.count(normalize(child)) != 0;
  }

private:
  static std::string normalize(const std::string & frame)
  {
    const auto begin = frame.find_first_not_of('/');
    return begin == std::string::npos ? std::string{} : frame.substr(begin);
  }

  std::unordered_set<std::string> targets_;
  std::unordered_map<std::string, std::string> parents_;
  std::unordered_set<std::string> needed_;
  bool dirty_{true};
};
}  // namespace neupan_ros
#endif
