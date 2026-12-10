#include <atomic>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <std_srvs/srv/set_bool.hpp>

namespace gazebo {
class FactorySuction : public WorldPlugin {
 public:
  void Load(physics::WorldPtr world, sdf::ElementPtr sdf) override {
    world_ = world;
    node_ = gazebo_ros::Node::Get(sdf);
    service_ = node_->create_service<std_srvs::srv::SetBool>(
        "suction", [this](std_srvs::srv::SetBool::Request::SharedPtr request,
                           std_srvs::srv::SetBool::Response::SharedPtr response) {
          enabled_ = request->data;
          response->success = true;
        });
    update_ = event::Events::ConnectWorldUpdateBegin(
        [this](const common::UpdateInfo &) { Update(); });
  }

 private:
  void Update() {
    if (!enabled_) {
      if (joint_) {
        joint_->Detach();
        joint_->Fini();
        joint_.reset();
      }
      return;
    }
    if (joint_) return;
    const auto robot = world_->ModelByName("wpb_home_mani");
    const auto box = world_->ModelByName("factory_sample");
    if (!robot || !box) return;
    const auto palm = robot->GetLink("mani_forearm");
    const auto payload = box->GetLink("box");
    if (!palm || !payload) return;
    const auto pose = palm->WorldPose();
    const auto pad = pose.Pos() + pose.Rot().RotateVector({0.43, 0, 0});
    if (pad.Distance(payload->WorldPose().Pos()) > 0.16) return;
    joint_ = world_->Physics()->CreateJoint("fixed", robot);
    joint_->SetName("factory_sample_suction");
    joint_->Load(palm, payload, ignition::math::Pose3d::Zero);
    joint_->Init();
    RCLCPP_INFO(node_->get_logger(), "Suction joint attached");
  }

  physics::WorldPtr world_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr service_;
  physics::JointPtr joint_;
  std::atomic<bool> enabled_{false};
  event::ConnectionPtr update_;
};
GZ_REGISTER_WORLD_PLUGIN(FactorySuction)
}
