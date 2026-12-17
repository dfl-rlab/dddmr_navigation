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

#ifndef DDDMR_LOCAL_PLANNER_TRAJECTORY_ARBITER_H_
#define DDDMR_LOCAL_PLANNER_TRAJECTORY_ARBITER_H_

#include <map>
#include <memory>
#include <string>
#include <vector>

#include <base_trajectory/trajectory.h>

namespace local_planner {

struct PlanningContext;
struct PairEvaluationResult;

/**
 * @brief Fixed-schema numerical features for one (Generator, CriticSet) candidate pair.
 * Designed so both rule-based POC arbiters and future RL policies consume identical inputs.
 */
struct PairFeatures {
  std::string pair_name;
  bool valid{false};                      ///< Action mask for RL (true = feasible action)
  double acceptance_ratio{0.0};           ///< accepted / total in [0, 1]
  double rejection_ratio{1.0};            ///< 1.0 - acceptance_ratio in [0, 1]
  double collision_rejection_ratio{0.0};  ///< fraction rejected by collision critics
  double best_cost{-1.0};                 ///< raw cost from pair's critic set (-1 if invalid)
  double best_vx{0.0};
  double best_vy{0.0};
  double best_thetav{0.0};
  double endpoint_travel_distance{0.0};   ///< distance from robot_pose to best_traj endpoint
  double endpoint_to_plan_end_dist{-1.0}; ///< distance from best_traj endpoint to prune_plan end
  bool was_selected_prev_step{false};     ///< 1-step action history for switching/hysteresis
};

/**
 * @brief RL-ready observation snapshot built from PlanningContext + PairEvaluationResults.
 */
struct ArbitrationObservation {
  double current_vx{0.0};
  double current_vy{0.0};
  double current_thetav{0.0};
  double heading_deviation{0.0};
  double allowed_max_linear_speed{-1.0};
  double prune_plan_length{0.0};
  double min_obstacle_distance{-1.0};  ///< nearest obstacle to robot_pose (-1 if none)
  int prev_selected_index{-1};
  std::string prev_selected_pair_name;
  std::vector<PairFeatures> candidates;

  /**
   * @brief Flatten global + per-candidate features into a fixed-order float tensor
   *        for future RL policy inference (e.g. TensorRT / ONNX / LibTorch) or dataset logging.
   */
  std::vector<float> toFlatFeatureVector() const;

  /**
   * @brief Boolean action mask aligned with candidates (true = valid action).
   */
  std::vector<bool> getActionMask() const;
};

/**
 * @brief Output of arbitrateTrajectories(): chosen pair, trajectory, diagnostics, and scores.
 */
struct ArbitrationDecision {
  bool success{false};
  size_t selected_index{0};
  std::string selected_pair_name;
  base_trajectory::Trajectory selected_traj;
  std::string reason;
  std::vector<double> pair_scores;  ///< Per-pair arbiter scores (e.g., acceptance ratio or RL Q-values/logits)
};

/**
 * @brief Extract RL-ready numerical features from PlanningContext and PairEvaluationResults.
 */
ArbitrationObservation buildArbitrationObservation(
    const PlanningContext& ctx,
    const std::vector<PairEvaluationResult>& results,
    int prev_selected_index,
    const std::string& prev_selected_pair_name);

/**
 * @brief Abstract strategy interface for cross-pair ("best among best") arbitration.
 * Implement this interface to plug in rule-based, heuristic, or RL-based arbiters.
 */
class TrajectoryArbiter {
public:
  virtual ~TrajectoryArbiter() = default;

  virtual std::string getName() const = 0;

  virtual ArbitrationDecision arbitrate(
      const ArbitrationObservation& obs,
      const std::vector<PairEvaluationResult>& results) = 0;
};

/**
 * @brief POC v1 arbiter: picks the first valid pair whose rejection_ratio <= rejection_threshold.
 * Optionally falls back to the valid pair with the lowest rejection_ratio if all exceed the threshold.
 */
class RejectionThresholdArbiter : public TrajectoryArbiter {
public:
  explicit RejectionThresholdArbiter(
      double rejection_threshold = 0.5,
      bool allow_fallback_to_lowest_rejection = true);

  std::string getName() const override { return "rejection_threshold"; }

  void setRejectionThreshold(double threshold) { rejection_threshold_ = threshold; }
  double getRejectionThreshold() const { return rejection_threshold_; }

  ArbitrationDecision arbitrate(
      const ArbitrationObservation& obs,
      const std::vector<PairEvaluationResult>& results) override;

private:
  double rejection_threshold_;
  bool allow_fallback_to_lowest_rejection_;
};

/**
 * @brief Configuration for ThreeModeRejectionArbiter (short, long, backward pairs).
 */
struct ThreeModeArbiterConfig {
  std::string short_pair_name{"dd_simple_sim2"};
  std::string long_pair_name{"dd_simple_sim5"};
  std::string backward_pair_name{"dd_simple_backward"};
  double short_rejection_threshold{0.5};
  double long_rejection_threshold{0.5};
  double backward_rejection_threshold{0.5};
};

/**
 * @brief Three-mode rejection-threshold arbiter for (short, long, backward) trajectory pairs.
 * Primary factor is long (sim5) rejection_ratio vs long_rejection_threshold (default 0.5):
 *  - If long is HIGH (> threshold) and valid -> use long (sim5) first to avoid obstacles early
 *  - If long is LOW (<= threshold)           -> use short (sim2) in open space (or long if short is HIGH)
 *  - If long has no valid trajectory         -> use short if LOW, else backward if LOW, else command zero
 */
class ThreeModeRejectionArbiter : public TrajectoryArbiter {
public:
  explicit ThreeModeRejectionArbiter(const ThreeModeArbiterConfig& config = ThreeModeArbiterConfig());

  std::string getName() const override { return "three_mode_rejection"; }

  const ThreeModeArbiterConfig& getConfig() const { return config_; }
  void setConfig(const ThreeModeArbiterConfig& config);

  ArbitrationDecision arbitrate(
      const ArbitrationObservation& obs,
      const std::vector<PairEvaluationResult>& results) override;

private:
  ThreeModeArbiterConfig config_;
};

}  // namespace local_planner

#endif  // DDDMR_LOCAL_PLANNER_TRAJECTORY_ARBITER_H_
