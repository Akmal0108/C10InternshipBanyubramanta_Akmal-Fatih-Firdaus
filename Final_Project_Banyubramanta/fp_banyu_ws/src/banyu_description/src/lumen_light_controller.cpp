#include <atomic>
#include <cstdint>
#include <string>

#include <gz/math/Pose3.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Light.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/Node.hh>

namespace banyu_description
{

class LumenLightController
  : public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const gz::sim::Entity & _entity,
    const std::shared_ptr<const sdf::Element> & _sdf,
    gz::sim::EntityComponentManager & _ecm,
    gz::sim::EventManager & /*_eventMgr*/) override
  {
    model_ = gz::sim::Model(_entity);
    if (!model_.Valid(_ecm)) {
      gzerr << "[LumenLightController] Must be attached to a model entity.\n";
      return;
    }

    if (_sdf->HasElement("link_name")) {
      link_name_ = _sdf->Get<std::string>("link_name");
    }
    if (_sdf->HasElement("topic")) {
      topic_ = _sdf->Get<std::string>("topic");
    }
    if (_sdf->HasElement("left_light_name")) {
      left_light_name_ = _sdf->Get<std::string>("left_light_name");
    }
    if (_sdf->HasElement("right_light_name")) {
      right_light_name_ = _sdf->Get<std::string>("right_light_name");
    }
    if (_sdf->HasElement("initial_state")) {
      desired_on_.store(_sdf->Get<bool>("initial_state"));
    }

    node_.Subscribe(topic_, &LumenLightController::OnLightCmd, this);
    state_changed_.store(true);
  }

  void PreUpdate(
    const gz::sim::UpdateInfo & _info,
    gz::sim::EntityComponentManager & _ecm) override
  {
    if (_info.paused) {
      return;
    }

    const auto link_entity = model_.LinkByName(_ecm, link_name_);
    if (link_entity == gz::sim::kNullEntity) {
      return;
    }

    // Update pose at ~25 Hz (every 40 steps at 1ms step) or immediately on ON/OFF toggle.
    // Updating Pose directly (without LightCmd) avoids Gazebo Harmonic's SceneManager
    // "Could not find visual for entity: 0" error spam while smoothly tracking 6-DOF
    // and moving the lights far out of range when turned OFF.
    const bool toggled = state_changed_.exchange(false);
    ++step_counter_;
    if (!toggled && (step_counter_ % 40 != 0)) {
      return;
    }

    const gz::math::Pose3d base_pose = gz::sim::worldPose(link_entity, _ecm);
    const bool turn_on = desired_on_.load();

    const gz::math::Pose3d left_offset(0.185, 0.203, -0.121, 0.0, -1.35, 0.0);
    const gz::math::Pose3d right_offset(0.185, -0.198, -0.129, 0.0, -1.35, 0.0);
    const gz::math::Pose3d hidden_pose(0.0, 0.0, -50.0, 0.0, 0.0, 0.0);

    const gz::math::Pose3d left_world = turn_on ? (base_pose * left_offset) : hidden_pose;
    const gz::math::Pose3d right_world = turn_on ? (base_pose * right_offset) : hidden_pose;

    _ecm.Each<gz::sim::components::Light, gz::sim::components::Name>(
      [&](const gz::sim::Entity & _light_entity,
          gz::sim::components::Light * _light_comp,
          const gz::sim::components::Name * _name_comp) -> bool
      {
        const bool is_left = (_name_comp->Data() == left_light_name_);
        const bool is_right = (_name_comp->Data() == right_light_name_);
        if (!is_left && !is_right) {
          return true;
        }

        const gz::math::Pose3d & target_pose = is_left ? left_world : right_world;

        sdf::Light sdf_light = _light_comp->Data();
        sdf_light.SetRawPose(target_pose);
        _light_comp->Data() = sdf_light;

        _ecm.SetComponentData<gz::sim::components::Pose>(_light_entity, target_pose);
        _ecm.SetChanged(
          _light_entity, gz::sim::components::Pose::typeId,
          gz::sim::ComponentState::PeriodicChange);

        return true;
      });
  }

private:
  void OnLightCmd(const gz::msgs::Boolean & _msg)
  {
    desired_on_.store(_msg.data());
    state_changed_.store(true);
  }

  gz::sim::Model model_{gz::sim::kNullEntity};
  gz::transport::Node node_;
  std::string link_name_{"base_link"};
  std::string topic_{"/model/vaquita/lights_cmd"};
  std::string left_light_name_{"vaquita_lumen_left"};
  std::string right_light_name_{"vaquita_lumen_right"};
  std::atomic<bool> desired_on_{true};
  std::atomic<bool> state_changed_{false};
  uint64_t step_counter_{0};
};

}  // namespace banyu_description

GZ_ADD_PLUGIN(
  banyu_description::LumenLightController,
  gz::sim::System,
  banyu_description::LumenLightController::ISystemConfigure,
  banyu_description::LumenLightController::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(
  banyu_description::LumenLightController,
  "banyu_description::LumenLightController")
