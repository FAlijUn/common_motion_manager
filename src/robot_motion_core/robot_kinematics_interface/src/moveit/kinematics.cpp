#include <robot_kinematics_interface/moveit/kinematics.hpp>
#include <robot_model_interface/moveit/robot_model.hpp>
#include <moveit/robot_state/robot_state.h>
#include <moveit/robot_model/prismatic_joint_model.h>
#include <moveit/robot_model/revolute_joint_model.h>

#include <algorithm>
#include <map>
#include <stdexcept>
#include <utility>

namespace robot_kinematics_interface
{
namespace
{
using namespace moveit::core;

std::vector<std::string> independent_joints(const RobotModel& model)
{
  for(const auto* joint : model.getActiveJointModels())
  {
    if(joint->getType() != JointModel::PRISMATIC && joint->getType() != JointModel::REVOLUTE)
    {
      throw std::invalid_argument("Differential kinematics requires scalar joints: " + joint->getName());
    }
  }
  auto names = model.getActiveJointModelNames();
  std::sort(names.begin(), names.end());
  return names;
}

std::vector<std::string> leaves(const RobotModel& model)
{
  std::vector<std::string> names;
  for(const auto* link : model.getLinkModels())
  {
    const auto& children = link->getChildJointModels();
    // A gripper mounting frame remains a TCP when its fingers are movable.
    if(children.empty() || std::any_of(children.begin(), children.end(), [link](const auto* joint) {
         return joint->getMimic() && joint->getMimic()->getParentLinkModel() == link;
       }))
    {
      names.push_back(link->getName());
    }
  }
  return names;
}

// A finger can consist entirely of mimics driven from a different branch.
// Evaluate each physical coordinate using q_physical = A*q + b and apply the
// same mapping to its Jacobian column. The caller's RobotModel stays intact.
RobotModelConstPtr state_model(const RobotModelConstPtr& model)
{
  if(model->getMimicJointModels().empty())
  {
    return model;
  }
  auto tree = std::make_shared<urdf::ModelInterface>();
  tree->name_ = model->getName();
  for(const auto& [name, link] : model->getURDF()->links_)
  {
    auto frame = std::make_shared<urdf::Link>();
    frame->name = name;
    tree->links_.emplace(name, std::move(frame));
  }
  for(const auto& [name, joint] : model->getURDF()->joints_)
  {
    auto physical = std::make_shared<urdf::Joint>(*joint);
    physical->mimic.reset();
    tree->joints_.emplace(name, std::move(physical));
  }
  std::map<std::string, std::string> parents;
  tree->initTree(parents);
  tree->initRoot(parents);
  return std::make_shared<RobotModel>(tree, model->getSRDF());
}

struct Coordinate
{
  const JointModel* joint;
  Eigen::Index input;
  double scale;
  double offset;
};

struct Column
{
  const LinkModel* link;
  Eigen::Index output;
  Eigen::Vector3d axis;  // Joint-local axis including the mimic multiplier.
  bool revolute;
};

struct Tcp
{
  const LinkModel* link;
  std::vector<Column> columns;
};

class MoveItKinematics final : public KinematicsInterface
{
public:
  MoveItKinematics(const RobotModelConstPtr& model, KinematicsSelection selection)
    : KinematicsInterface(independent_joints(*model), leaves(*model), std::move(selection)),
      source_model_(model), state_(state_model(model))
  {
    state_.setToDefaultValues();
    const auto& native = *state_.getRobotModel();
    std::map<std::string, Coordinate> coordinates;
    for(const auto* joint : native.getActiveJointModels())
    {
      const auto* original = model->getJointModel(joint->getName());
      const auto* driver = original->getMimic();
      const auto& names = full_joint_names();
      const auto& source = driver ? driver->getName() : joint->getName();
      const auto it = std::lower_bound(names.begin(), names.end(), source);
      if(it == names.end() || *it != source)
      {
        throw std::invalid_argument("Unknown joint driver: " + source);
      }
      const Coordinate coord{joint, it - names.begin(),
                              driver ? original->getMimicFactor() : 1., driver ? original->getMimicOffset() : 0.};
      inputs_.push_back(coord);
      coordinates.emplace(joint->getName(), coord);
    }
    for(const auto& name : tool_frames())
    {
      auto* tip = native.getLinkModel(name);
      if(!tip)
      {
        throw std::invalid_argument("Unknown MoveIt TCP: " + name);
      }
      auto& tcp = tcps_.emplace_back();
      tcp.link = tip;
      // Cache just the selected ancestors. No group lookup or full-chain
      // Jacobian is needed when projecting the current MoveIt transforms.
      for(auto* link = tip; link->getParentLinkModel(); link = link->getParentLinkModel())
      {
        const auto* joint = link->getParentJointModel();
        if(!joint->getVariableCount())
        {
          continue;
        }
        const auto& coord = coordinates.at(joint->getName());
        const auto& active = active_indices();
        const auto it = std::find(active.begin(), active.end(), coord.input);
        if(it == active.end())
        {
          continue;
        }
        const bool revolute = joint->getType() == JointModel::REVOLUTE;
        if(!revolute && joint->getType() != JointModel::PRISMATIC)
        {
          throw std::invalid_argument("Unsupported Jacobian joint: " + joint->getName());
        }
        const auto& axis = revolute ? static_cast<const RevoluteJointModel*>(joint)->getAxis() :
                                      static_cast<const PrismaticJointModel*>(joint)->getAxis();
        tcp.columns.push_back({ link, it - active.begin(), coord.scale * axis, revolute });
      }
    }
  }

private:
  void compute(Eigen::Ref<const Eigen::VectorXd> q, std::span<FrameKinematics> out) override
  {
    for(const auto& coord : inputs_)
    {
      const double value = coord.scale * q[coord.input] + coord.offset;
      if(*state_.getJointPositions(coord.joint) != value)
      {
        state_.setJointPositions(coord.joint, &value);
      }
    }
    state_.updateLinkTransforms();
    const auto root_T_model = state_.getGlobalLinkTransform(state_.getRobotModel()->getRootLink()).inverse();
    for(std::size_t i = 0; i < tcps_.size(); ++i)
    {
      const auto& tcp = tcps_[i];
      const auto& tip = state_.getGlobalLinkTransform(tcp.link);
      out[i].root_T_tcp = root_T_model * tip;
      auto& jac = out[i].jacobian;
      jac.setZero();
      for(const auto& col : tcp.columns)
      {
        const auto& joint = state_.getGlobalLinkTransform(col.link);
        const Eigen::Vector3d axis = joint.linear() * col.axis;
        // Several physical joints can share a single active driver.
        if(col.revolute)
        {
          jac.col(col.output).head<3>() += root_T_model.linear() * axis.cross(tip.translation() - joint.translation());
          jac.col(col.output).tail<3>() += root_T_model.linear() * axis;
        }
        else
        {
          jac.col(col.output).head<3>() += root_T_model.linear() * axis;
        }
      }
    }
  }

  // The expanded mimic tree shares URDF joint data with the source. Destroy it first.
  RobotModelConstPtr source_model_;
  RobotState state_;
  std::vector<Coordinate> inputs_;
  std::vector<Tcp> tcps_;
};
}  // namespace

std::unique_ptr<KinematicsInterface> make_moveit_kinematics(
    const robot_model_interface::MoveItRobotModel& model, KinematicsSelection selection)
{
  return std::make_unique<MoveItKinematics>(model.native_model_ptr(), std::move(selection));
}
}  // namespace robot_kinematics_interface
