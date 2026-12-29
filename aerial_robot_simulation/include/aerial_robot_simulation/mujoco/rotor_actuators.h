#pragma once

#include <mujoco_ros/mujoco_env.hpp>
#include <ros/console.h>
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace mujoco_ros::control
{
// A nonzero ctrlrange minimum applies even when ctrl is zero. Keep rotors
// off until the first nonzero rotor command, independently of joint control.
class RotorActuators
{
public:
  bool init(const mjModel* model, MujocoEnv* env, const std::vector<std::string>& names)
  {
    ids_.clear();
    switch_group_ = false;
    env_ = env;
    model_ = model;
    bool needs_stop = false;
    for (const auto& name : names)
    {
      const int id = mj_name2id(model, mjOBJ_ACTUATOR, name.c_str());
      if (id < 0)
      {
        ROS_ERROR_STREAM("Missing rotor actuator " << name);
        return false;
      }
      ids_.push_back(id);
      if (model->actuator_ctrllimited[id] &&
          (model->actuator_ctrlrange[2 * id] > 0 || model->actuator_ctrlrange[2 * id + 1] < 0))
        needs_stop = true;
    }

    // Legacy models whose controls include zero need no group switching.
    if (!needs_stop)
      return true;
    if (!env)
    {
      ROS_ERROR("MuJoCo environment required to switch the rotor group");
      return false;
    }
    for (int id = 0; id < model->nu; ++id)
    {
      const bool rotor = std::find(ids_.begin(), ids_.end(), id) != ids_.end();
      if (rotor != (model->actuator_group[id] == rotor_group))
      {
        ROS_ERROR("Nonzero rotor idle thrust requires a dedicated MuJoCo rotor group 1. Regenerate the MJCF.");
        return false;
      }
    }
    switch_group_ = true;
    setEnabled(false);
    return true;
  }

  template <class Command>
  void write(mjData* data, bool emergency_stop, Command command)
  {
    bool running = false;
    for (size_t i = 0; i < ids_.size(); ++i)
    {
      const double force = command(i);
      if (!std::isfinite(force))
        emergency_stop = true;
      data->ctrl[ids_[i]] = force;
      running |= force != 0;
    }
    if (emergency_stop)
      for (const int id : ids_)
        data->ctrl[id] = 0;
    if (switch_group_)
      setEnabled(running && !emergency_stop);
  }

private:
  static constexpr int rotor_group = 1;
  const mjModel* model_ = nullptr;
  MujocoEnv* env_ = nullptr;
  std::vector<int> ids_;
  bool switch_group_ = false;

  void setEnabled(bool enabled)
  {
    constexpr int mask = 1 << rotor_group;
    if (enabled == ((model_->opt.disableactuator & mask) == 0))
      return;
    mjOption opt = model_->opt;
    if (enabled)
      opt.disableactuator &= ~mask;
    else
      opt.disableactuator |= mask;
    env_->UpdateModelFlags(&opt);
  }
};
}  // namespace mujoco_ros::control
