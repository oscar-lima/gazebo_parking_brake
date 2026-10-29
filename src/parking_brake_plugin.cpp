// A parking brake for a wheeled base in Gazebo: while the base gets no drive command and stands still, one link of
// the model is held in place by a fixed joint to the world, as the brakes of a real mobile base hold it.
//
// In ODE the wheel contacts are soft: a parked base slowly creeps under a constant sideways load (an arm reaching out)
// and moves a little with every reaction force of the arm, however high the wheel friction is. A real base brakes
// when idle and does not move.
//
// The brake engages once the last drive command that was not zero is <brake_after_s> of sim time ago and the link has
// moved on average no faster than <rest_speed> over the last <brake_after_s> (an average, so the jitter of a resting
// model does not keep it off, while a base still settling onto its wheels after the spawn is not held in the air); it
// holds the link where it stands then. It releases the moment a command that is not zero arrives. The drive commands come as geometry_msgs/Twist on <command_topic>
// (relative to <robotNamespace>, which gazebo_ros's spawn_model sets to the spawning node's namespace). The state
// goes out on <state_topic> (std_msgs/Bool, latched, true = holding) on every change and is logged.
//
// A held link that jumps (a teleport, e.g. /gazebo/set_model_state) is held again where it landed instead of being
// pulled back; a world reset releases the brake and starts the wait afresh.
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <geometry_msgs/Twist.h>
#include <ignition/math/Pose3.hh>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <sdf/sdf.hh>
#include <std_msgs/Bool.h>

namespace gazebo
{
namespace
{
template <typename T>
T param(const sdf::ElementPtr &sdf, const std::string &key, const T &fallback)
{
  return sdf->HasElement(key) ? sdf->Get<T>(key) : fallback;
}
}  // namespace

class ParkingBrakePlugin : public ModelPlugin
{
public:
  ~ParkingBrakePlugin() override
  {
    update_.reset();
    if (ros_)
    {
      ros_->shutdown();
    }
  }

  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;
    world_ = model->GetWorld();
    const std::string link_name = param<std::string>(sdf, "link", "");
    link_ = link_name.empty() ? model->GetLink() : model->GetLink(link_name);
    if (!link_)
    {
      gzerr << "parking brake of " << model->GetName() << ": no link '" << link_name << "', the brake is off\n";
      return;
    }
    brake_after_s_ = param<double>(sdf, "brake_after_s", 0.5);
    zero_command_ = param<double>(sdf, "zero_command", 1e-3);
    rest_speed_ = param<double>(sdf, "rest_speed", 0.001);
    jump_distance_ = param<double>(sdf, "jump_distance", 0.02);
    const std::string ns = param<std::string>(sdf, "robotNamespace", "");
    const std::string command_topic = param<std::string>(sdf, "command_topic", "cmd_vel");
    const std::string state_topic = param<std::string>(sdf, "state_topic", "parking_brake/state");

    if (!ros::isInitialized())
    {
      gzerr << "parking brake of " << model->GetName() << ": ROS is not initialized (load gazebo_ros's "
            << "libgazebo_ros_api_plugin.so), the brake is off\n";
      return;
    }
    // own callback queue, served from the world update: the commands are handled in the physics thread, in sim time
    ros_.reset(new ros::NodeHandle(ns));
    ros_->setCallbackQueue(&queue_);
    command_sub_ = ros_->subscribe(command_topic, 10, &ParkingBrakePlugin::onCommand, this);
    state_pub_ = ros_->advertise<std_msgs::Bool>(state_topic, 1, true);
    publishState();

    restartWait();
    update_ = event::Events::ConnectWorldUpdateBegin(std::bind(&ParkingBrakePlugin::onUpdate, this));
    gzmsg << "parking brake of " << model->GetName() << " on link " << link_->GetName() << ": commands on "
          << command_sub_.getTopic() << ", holds after " << brake_after_s_ << " s without command and motion\n";
  }

  // Called from the thread of gazebo_ros's reset service, after the model was put back to its initial pose: a physics
  // step in between may already have pulled it towards the old hold. Under the physics update mutex (no step runs) the
  // joint goes and the model is put back again.
  void Reset() override
  {
    if (!link_ || !update_)
    {
      return;
    }
    boost::recursive_mutex::scoped_lock physics(*world_->Physics()->GetPhysicsUpdateMutex());
    std::lock_guard<std::mutex> lock(mutex_);
    if (held_)
    {
      dropJoint();
      held_ = false;
      // each link to its own initial pose: a pull may have moved the held link inside the model frame
      for (const physics::LinkPtr &link : model_->GetLinks())
      {
        link->SetWorldPose(link->InitialRelativePose() + model_->InitialRelativePose());
      }
      model_->ResetPhysicsStates();
      gzmsg << "parking brake of " << model_->GetName() << ": released (world reset)\n";
      publishState();
    }
    restartWait();
  }

private:
  void onCommand(const geometry_msgs::Twist::ConstPtr &msg)
  {
    const bool zero = std::abs(msg->linear.x) < zero_command_ && std::abs(msg->linear.y) < zero_command_ &&
                      std::abs(msg->angular.z) < zero_command_;
    if (zero)
    {
      return;
    }
    restartWait();
    release("drive command");
  }

  void onUpdate()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    queue_.callAvailable();
    const double now = world_->SimTime().Double();
    if (now < last_command_ || now < window_start_)
    {
      restartWait();  // sim time went back (a reset)
    }
    if (held_)
    {
      const ignition::math::Pose3d pose = link_->WorldPose();
      if (pose.Pos().Distance(anchor_.Pos()) > jump_distance_)
      {
        // moved by a teleport, not by the physics: hold it where it landed
        dropJoint();
        hold();
        gzmsg << "parking brake of " << model_->GetName() << ": moved by a teleport, holding at " << anchor_.Pos()
              << "\n";
      }
      return;
    }
    if (now - window_start_ < brake_after_s_)
    {
      return;
    }
    const double moved = link_->WorldPose().Pos().Distance(window_pos_);
    if (now - last_command_ >= brake_after_s_ && moved <= rest_speed_ * (now - window_start_))
    {
      hold();
      gzmsg << "parking brake of " << model_->GetName() << ": holding at " << anchor_.Pos() << "\n";
      publishState();
      return;
    }
    window_start_ = now;
    window_pos_ = link_->WorldPose().Pos();
  }

  // the time without command and the rest window start now
  void restartWait()
  {
    last_command_ = window_start_ = world_->SimTime().Double();
    window_pos_ = link_->WorldPose().Pos();
  }

  void hold()
  {
    anchor_ = link_->WorldPose();
    link_->SetLinearVel(ignition::math::Vector3d::Zero);
    link_->SetAngularVel(ignition::math::Vector3d::Zero);
    // no parent link = the world (the runtime-joint technique of gazebo_grasp_fix)
    joint_ = world_->Physics()->CreateJoint("fixed", model_);
    joint_->Load(physics::LinkPtr(), link_, ignition::math::Pose3d());
    joint_->Init();
    held_ = true;
  }

  void release(const std::string &why)
  {
    if (!held_)
    {
      return;
    }
    dropJoint();
    held_ = false;
    gzmsg << "parking brake of " << model_->GetName() << ": released (" << why << ")\n";
    publishState();
  }

  // Detach() alone leaves the ODE joint holding the link (seen in gazebo 11): destroy it, hold() makes a new one
  void dropJoint()
  {
    joint_->Detach();
    joint_->Fini();
    joint_.reset();
  }

  void publishState()
  {
    std_msgs::Bool msg;
    msg.data = held_;
    state_pub_.publish(msg);
  }

  physics::ModelPtr model_;
  physics::WorldPtr world_;
  physics::LinkPtr link_;
  physics::JointPtr joint_;
  event::ConnectionPtr update_;
  std::unique_ptr<ros::NodeHandle> ros_;
  ros::CallbackQueue queue_;
  ros::Subscriber command_sub_;
  ros::Publisher state_pub_;
  double brake_after_s_ = 0.5;
  double zero_command_ = 1e-3;
  double rest_speed_ = 0.001;
  double jump_distance_ = 0.02;
  double last_command_ = 0.0;
  double window_start_ = 0.0;
  ignition::math::Vector3d window_pos_;
  bool held_ = false;
  std::mutex mutex_;  // the world update against Reset()
  ignition::math::Pose3d anchor_;
};

GZ_REGISTER_MODEL_PLUGIN(ParkingBrakePlugin)
}  // namespace gazebo
