#pragma once

#include <Eigen/Geometry>

#include <optional>
#include <vector>

namespace lh::runtime {

// Where a body device sits against its reference (the waist), for each way it was turned against it, learned while
// both are lit. Covered, its gyro still knows the turn, and the poses a body takes in bed keep coming back: a turn
// seen before puts it where it was then.
class CoveredPoseMemory {
 public:
  static constexpr size_t kMax = 3000;       // minutes of distinct poses at the spacing below
  static constexpr double kSpacing = 0.0005;  // 1 - |q.q'|: about 3.6 deg between kept poses, or 1 cm apart
  static constexpr double kMatch = 0.02;     // a nearest pose within about 23 deg, else it isn't known
  static constexpr int kNeighbors = 10;

  // device and reference world poses, both lit
  void Learn(const Eigen::Isometry3d& reference, const Eigen::Isometry3d& device) {
    const Eigen::Quaterniond q(reference.linear().transpose() * device.linear());
    const Eigen::Vector3d offset = reference.linear().transpose() * (device.translation() - reference.translation());
    if (!poses_.empty()) {
      const Entry& last = poses_.back();
      if (1 - std::abs(last.q.dot(q)) < kSpacing && (last.offset - offset).norm() < 0.01) return;
    }
    if (poses_.size() >= kMax) poses_.erase(poses_.begin());
    poses_.push_back({q.normalized(), offset});
  }

  // Where the device is with this turn, if it was seen turned so: the nearest poses, weighted by closeness.
  std::optional<Eigen::Vector3d> Recall(const Eigen::Isometry3d& reference, const Eigen::Matrix3d& device) const {
    if (poses_.size() < size_t(kNeighbors)) return std::nullopt;
    const Eigen::Quaterniond q = Eigen::Quaterniond(reference.linear().transpose() * device).normalized();
    std::vector<std::pair<double, size_t>> nearest;
    nearest.reserve(poses_.size());
    for (size_t i = 0; i < poses_.size(); ++i) nearest.emplace_back(1 - std::abs(poses_[i].q.dot(q)), i);
    std::partial_sort(nearest.begin(), nearest.begin() + kNeighbors, nearest.end());
    if (nearest.front().first > kMatch) return std::nullopt;
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    double weights = 0;
    for (int k = 0; k < kNeighbors; ++k) {
      const double w = 1 / (nearest[k].first + 1e-4);
      sum += w * poses_[nearest[k].second].offset;
      weights += w;
    }
    return reference * Eigen::Vector3d(sum / weights);
  }

  size_t Size() const { return poses_.size(); }
  void Clear() { poses_.clear(); }

 private:
  struct Entry {
    Eigen::Quaterniond q;
    Eigen::Vector3d offset;
  };
  std::vector<Entry> poses_;
};

}  // namespace lh::runtime
