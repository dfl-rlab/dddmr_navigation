/*
* BSD 3-Clause License

* Copyright (c) 2024, DDDMobileRobot

* Redistribution and use in source and binary forms, with or without
* modification, are permitted provided that the following conditions are met:

* 1. Redistributions of source code must retain the above copyright notice, this
*    list of conditions and the following disclaimer.

* 2. Redistributions in binary form must reproduce the above copyright notice,
*    this list of conditions and the following disclaimer in the documentation
*    and/or other materials provided with the distribution.

* 3. Neither the name of the copyright holder nor the names of its
*    contributors may be used to endorse or promote products derived from
*    this software without specific prior written permission.

* THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
* AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
* IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
* DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
* FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
* DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
* SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
* CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
* OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
* OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/

#include <local_planner/trajectory_arbiter.h>
#include <local_planner/local_planner.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>

namespace local_planner {

namespace {

bool isCollisionCriticName(const std::string& name) {
  std::string lower;
  lower.reserve(name.size());
  for (unsigned char ch : name) {
    lower.push_back(static_cast<char>(std::tolower(ch)));
  }
  return lower.find("collision") != std::string::npos;
}

double euclideanDistance3D(
    double x1, double y1, double z1,
    double x2, double y2, double z2) {
  const double dx = x1 - x2;
  const double dy = y1 - y2;
  const double dz = z1 - z2;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

}  // namespace

std::vector<float> ArbitrationObservation::toFlatFeatureVector() const {
  constexpr size_t kGlobalFeatures = 7;
  constexpr size_t kPerCandidateFeatures = 11;
  std::vector<float> vec;
  vec.reserve(kGlobalFeatures + candidates.size() * kPerCandidateFeatures);

  // Global robot & environment state features
  vec.push_back(static_cast<float>(current_vx));
  vec.push_back(static_cast<float>(current_vy));
  vec.push_back(static_cast<float>(current_thetav));
  vec.push_back(static_cast<float>(heading_deviation));
  vec.push_back(static_cast<float>(allowed_max_linear_speed));
  vec.push_back(static_cast<float>(prune_plan_length));
  vec.push_back(static_cast<float>(min_obstacle_distance));

  // Per-candidate pair features in deterministic pair order
  for (const auto& c : candidates) {
    vec.push_back(c.valid ? 1.0f : 0.0f);
    vec.push_back(static_cast<float>(c.acceptance_ratio));
    vec.push_back(static_cast<float>(c.rejection_ratio));
    vec.push_back(static_cast<float>(c.collision_rejection_ratio));
    vec.push_back(static_cast<float>(c.best_cost));
    vec.push_back(static_cast<float>(c.best_vx));
    vec.push_back(static_cast<float>(c.best_vy));
    vec.push_back(static_cast<float>(c.best_thetav));
    vec.push_back(static_cast<float>(c.endpoint_travel_distance));
    vec.push_back(static_cast<float>(c.endpoint_to_plan_end_dist));
    vec.push_back(c.was_selected_prev_step ? 1.0f : 0.0f);
  }

  return vec;
}

std::vector<bool> ArbitrationObservation::getActionMask() const {
  std::vector<bool> mask;
  mask.reserve(candidates.size());
  for (const auto& c : candidates) {
    mask.push_back(c.valid);
  }
  return mask;
}

ArbitrationObservation buildArbitrationObservation(
    const PlanningContext& ctx,
    const std::vector<PairEvaluationResult>& results,
    int prev_selected_index,
    const std::string& prev_selected_pair_name) {
  ArbitrationObservation obs;
  obs.current_vx = ctx.robot_state.twist.twist.linear.x;
  obs.current_vy = ctx.robot_state.twist.twist.linear.y;
  obs.current_thetav = ctx.robot_state.twist.twist.angular.z;
  obs.heading_deviation = ctx.heading_deviation;
  obs.allowed_max_linear_speed = ctx.current_allowed_max_linear_speed;
  obs.prev_selected_index = prev_selected_index;
  obs.prev_selected_pair_name = prev_selected_pair_name;

  // Pruned plan arc length
  double plan_len = 0.0;
  for (size_t i = 1; i < ctx.prune_plan.poses.size(); ++i) {
    const auto& p0 = ctx.prune_plan.poses[i - 1].pose.position;
    const auto& p1 = ctx.prune_plan.poses[i].pose.position;
    plan_len += euclideanDistance3D(p0.x, p0.y, p0.z, p1.x, p1.y, p1.z);
  }
  obs.prune_plan_length = plan_len;

  // Nearest obstacle distance to current robot pose (using already-built KD-tree)
  const double rx = ctx.robot_pose.transform.translation.x;
  const double ry = ctx.robot_pose.transform.translation.y;
  const double rz = ctx.robot_pose.transform.translation.z;
  if (ctx.pcl_perception && ctx.pcl_perception->points.size() >= 5 && ctx.pcl_perception_kdtree) {
    pcl::PointXYZI query;
    query.x = static_cast<float>(rx);
    query.y = static_cast<float>(ry);
    query.z = static_cast<float>(rz);
    query.intensity = 0.0f;
    std::vector<int> idx(1);
    std::vector<float> sq_dist(1);
    if (ctx.pcl_perception_kdtree->nearestKSearch(query, 1, idx, sq_dist) > 0) {
      obs.min_obstacle_distance = std::sqrt(static_cast<double>(sq_dist[0]));
    }
  } else if (ctx.pcl_perception && !ctx.pcl_perception->points.empty()) {
    double best_d = std::numeric_limits<double>::max();
    for (const auto& pt : ctx.pcl_perception->points) {
      best_d = std::min(best_d, euclideanDistance3D(rx, ry, rz, pt.x, pt.y, pt.z));
    }
    obs.min_obstacle_distance = best_d;
  }

  const bool has_plan_end = !ctx.prune_plan.poses.empty();
  const auto plan_end = has_plan_end
      ? ctx.prune_plan.poses.back().pose.position
      : geometry_msgs::msg::Point();

  obs.candidates.reserve(results.size());
  for (const auto& res : results) {
    PairFeatures feat;
    feat.pair_name = res.pair_name;
    feat.valid = res.valid;
    feat.was_selected_prev_step = (!prev_selected_pair_name.empty() &&
                                   res.pair_name == prev_selected_pair_name);

    const size_t total = res.all_trajectories.size();
    const size_t accepted = res.accepted_trajectories.size();
    if (total > 0) {
      feat.acceptance_ratio = static_cast<double>(accepted) / static_cast<double>(total);
      feat.rejection_ratio = 1.0 - feat.acceptance_ratio;

      size_t collision_rejects = 0;
      for (const auto& kv : res.reject_counts) {
        if (isCollisionCriticName(kv.first)) {
          collision_rejects += kv.second;
        }
      }
      feat.collision_rejection_ratio =
          static_cast<double>(collision_rejects) / static_cast<double>(total);
    } else {
      feat.acceptance_ratio = 0.0;
      feat.rejection_ratio = 1.0;
      feat.collision_rejection_ratio = 0.0;
    }

    if (res.valid) {
      feat.best_cost = res.best_traj.cost_;
      feat.best_vx = res.best_traj.xv_;
      feat.best_vy = res.best_traj.yv_;
      feat.best_thetav = res.best_traj.thetav_;
      if (res.best_traj.getPosesSize() > 0) {
        const auto ep = res.best_traj.getPose(res.best_traj.getPosesSize() - 1).pose.position;
        feat.endpoint_travel_distance = euclideanDistance3D(rx, ry, rz, ep.x, ep.y, ep.z);
        if (has_plan_end) {
          feat.endpoint_to_plan_end_dist =
              euclideanDistance3D(ep.x, ep.y, ep.z, plan_end.x, plan_end.y, plan_end.z);
        }
      }
    }

    obs.candidates.push_back(std::move(feat));
  }

  return obs;
}

RejectionThresholdArbiter::RejectionThresholdArbiter(
    double rejection_threshold,
    bool allow_fallback_to_lowest_rejection)
  : rejection_threshold_(std::clamp(rejection_threshold, 0.0, 1.0)),
    allow_fallback_to_lowest_rejection_(allow_fallback_to_lowest_rejection) {}

ArbitrationDecision RejectionThresholdArbiter::arbitrate(
    const ArbitrationObservation& obs,
    const std::vector<PairEvaluationResult>& results) {
  ArbitrationDecision decision;
  decision.selected_traj.cost_ = -1.0;
  decision.pair_scores.resize(results.size(), -1.0);

  if (results.empty() || obs.candidates.size() != results.size()) {
    decision.reason = "empty_or_mismatched_candidates";
    return decision;
  }

  // Record per-pair acceptance ratio as interpretable arbiter score
  for (size_t i = 0; i < obs.candidates.size(); ++i) {
    if (obs.candidates[i].valid) {
      decision.pair_scores[i] = obs.candidates[i].acceptance_ratio;
    }
  }

  // Pass 1: select the first valid pair whose rejection_ratio is within threshold
  for (size_t i = 0; i < obs.candidates.size(); ++i) {
    const auto& c = obs.candidates[i];
    if (c.valid && c.rejection_ratio <= rejection_threshold_) {
      decision.success = true;
      decision.selected_index = i;
      decision.selected_pair_name = results[i].pair_name;
      decision.selected_traj = results[i].best_traj;
      decision.reason = "below_rejection_threshold";
      return decision;
    }
  }

  // Pass 2: optional fallback to the valid pair with the lowest rejection_ratio
  if (allow_fallback_to_lowest_rejection_) {
    bool found = false;
    size_t best_idx = 0;
    double best_rej = std::numeric_limits<double>::max();
    for (size_t i = 0; i < obs.candidates.size(); ++i) {
      const auto& c = obs.candidates[i];
      if (c.valid && c.rejection_ratio < best_rej) {
        found = true;
        best_idx = i;
        best_rej = c.rejection_ratio;
      }
    }
    if (found) {
      decision.success = true;
      decision.selected_index = best_idx;
      decision.selected_pair_name = results[best_idx].pair_name;
      decision.selected_traj = results[best_idx].best_traj;
      decision.reason = "fallback_lowest_rejection_ratio";
      return decision;
    }
  }

  decision.reason = "all_pairs_rejected_or_above_threshold";
  return decision;
}

ThreeModeRejectionArbiter::ThreeModeRejectionArbiter(const ThreeModeArbiterConfig& config) {
  setConfig(config);
}

void ThreeModeRejectionArbiter::setConfig(const ThreeModeArbiterConfig& config) {
  config_ = config;
  config_.short_rejection_threshold = std::clamp(config_.short_rejection_threshold, 0.0, 1.0);
  config_.long_rejection_threshold = std::clamp(config_.long_rejection_threshold, 0.0, 1.0);
  config_.backward_rejection_threshold = std::clamp(config_.backward_rejection_threshold, 0.0, 1.0);
}

ArbitrationDecision ThreeModeRejectionArbiter::arbitrate(
    const ArbitrationObservation& obs,
    const std::vector<PairEvaluationResult>& results) {
  ArbitrationDecision decision;
  decision.selected_traj.xv_ = 0.0;
  decision.selected_traj.yv_ = 0.0;
  decision.selected_traj.thetav_ = 0.0;
  decision.selected_traj.cost_ = -1.0;
  decision.pair_scores.resize(results.size(), -1.0);

  if (results.empty() || obs.candidates.size() != results.size()) {
    decision.reason = "empty_or_mismatched_candidates";
    return decision;
  }

  for (size_t i = 0; i < obs.candidates.size(); ++i) {
    if (obs.candidates[i].valid) {
      decision.pair_scores[i] = obs.candidates[i].acceptance_ratio;
    }
  }

  auto findPairIndex = [&](const std::string& name) -> int {
    for (size_t i = 0; i < results.size(); ++i) {
      if (results[i].pair_name == name) {
        return static_cast<int>(i);
      }
    }
    return -1;
  };

  const int short_idx = findPairIndex(config_.short_pair_name);
  const int long_idx = findPairIndex(config_.long_pair_name);
  const int back_idx = findPairIndex(config_.backward_pair_name);

  auto isValid = [&](int idx) -> bool {
    return idx >= 0 && obs.candidates[static_cast<size_t>(idx)].valid;
  };
  auto isHigh = [&](int idx, double threshold) -> bool {
    if (!isValid(idx)) {
      return true;
    }
    return obs.candidates[static_cast<size_t>(idx)].rejection_ratio > threshold;
  };

  auto selectIndex = [&](int idx, const std::string& reason) -> ArbitrationDecision {
    decision.success = true;
    decision.selected_index = static_cast<size_t>(idx);
    decision.selected_pair_name = results[static_cast<size_t>(idx)].pair_name;
    decision.selected_traj = results[static_cast<size_t>(idx)].best_traj;
    decision.reason = reason;
    return decision;
  };

  auto commandZero = [&](const std::string& reason) -> ArbitrationDecision {
    decision.success = false;
    decision.selected_pair_name = "zero";
    decision.selected_traj.xv_ = 0.0;
    decision.selected_traj.yv_ = 0.0;
    decision.selected_traj.thetav_ = 0.0;
    decision.selected_traj.cost_ = -1.0;
    decision.reason = reason;
    return decision;
  };

  const bool short_high = isHigh(short_idx, config_.short_rejection_threshold);
  const bool long_high = isHigh(long_idx, config_.long_rejection_threshold);
  const bool back_high = isHigh(back_idx, config_.backward_rejection_threshold);

  // Primary factor: evaluate long (sim5) rejection threshold first
  if (long_high) {
    // 1. If sim5 rejection > threshold and still has valid collision-free trajectories -> use sim5
    if (isValid(long_idx)) {
      return selectIndex(long_idx, "long_above_threshold_use_long");
    }
    // 2. sim5 has no valid trajectory -> try short if below threshold
    if (!short_high) {
      return selectIndex(short_idx, "long_invalid_short_low_use_short");
    }
    // 3. Both forward modes blocked -> fall back to backward if below threshold
    if (!back_high) {
      return selectIndex(back_idx, "long_invalid_short_high_back_low_use_backward");
    }
    // 4. All three are high and sim5 has no valid path -> surrounded -> command zero
    return commandZero("all_high_surrounded_command_zero");
  }

  // long (sim5) rejection <= threshold (open space / clear ahead)
  if (!short_high) {
    return selectIndex(short_idx, "long_low_short_low_open_space_use_short");
  }
  // short is high while long is low and valid -> use long
  return selectIndex(long_idx, "long_low_short_high_use_long");
}

}  // namespace local_planner
