#pragma once

#include "../rsg_anymal_terrain/Environment.hpp"

namespace raisim {

class TransformerEnvironment {
 public:
  static constexpr bool kStaticSchedule = ENVIRONMENT::kStaticSchedule;
  static constexpr bool kParallelizeVisualEnvironment = ENVIRONMENT::kParallelizeVisualEnvironment;

  TransformerEnvironment(const std::string& resourceDir, const Yaml::Node& cfg, bool visualizable)
      : terrain_(resourceDir, cfg, visualizable), observation_(terrain_.getObDim()) {}

  int getObDim() const { return terrain_.getObDim() - kLinearVelocityDim; }
  int getCriticObDim() const { return terrain_.getObDim(); }

  void observe(Eigen::Ref<EigenVec> ob) {
    terrain_.observe(observation_);
    ob.head(kGravityAndJointAngles) = observation_.head(kGravityAndJointAngles);
    const int remaining = getObDim() - kGravityAndJointAngles;
    ob.tail(remaining) = observation_.tail(remaining);
  }

  void observeCritic(Eigen::Ref<EigenVec> ob) { terrain_.observe(ob); }

  void init() { terrain_.init(); }
  void reset() { terrain_.reset(); }
  void close() { terrain_.close(); }
  void setSeed(int seed) { terrain_.setSeed(seed); }
  void setSimulationTimeStep(double dt) { terrain_.setSimulationTimeStep(dt); }
  void setControlTimeStep(double dt) { terrain_.setControlTimeStep(dt); }
  int getActionDim() const { return terrain_.getActionDim(); }
  World* getWorld() const { return terrain_.getWorld(); }
  Reward& getRewards() { return terrain_.getRewards(); }
  size_t stepCost() const { return terrain_.stepCost(); }
  float step(const Eigen::Ref<EigenVec>& action) { return terrain_.step(action); }
  bool isTerminalState(float& reward) { return terrain_.isTerminalState(reward); }
  void turnOnVisualization() { terrain_.turnOnVisualization(); }
  void turnOffVisualization() { terrain_.turnOffVisualization(); }
  bool isVisualizerConnected() const { return terrain_.isVisualizerConnected(); }
  static auto statisticNames() { return ENVIRONMENT::statisticNames(); }
  void statistics(Eigen::Ref<EigenVec> values) const { terrain_.statistics(values); }
  void curriculumUpdate() { terrain_.curriculumUpdate(); }

  static void updateSharedCurriculum(const std::vector<TransformerEnvironment*>& environments) {
    std::vector<ENVIRONMENT*> terrains;
    terrains.reserve(environments.size());
    for (auto* env : environments) terrains.push_back(&env->terrain_);
    ENVIRONMENT::updateSharedCurriculum(terrains);
  }

 private:
  static constexpr int kGravityAndJointAngles = 3 + 12;
  static constexpr int kLinearVelocityDim = 3;
  ENVIRONMENT terrain_;
  EigenVec observation_;
};

}  // namespace raisim
