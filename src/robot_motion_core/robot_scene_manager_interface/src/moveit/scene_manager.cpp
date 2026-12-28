#include <robot_scene_manager_interface/moveit/scene_manager.hpp>
#include <robot_model_interface/moveit/robot_model.hpp>
#include <robot_scene_manager_interface/validation.hpp>
#include <moveit_msgs/msg/attached_collision_object.hpp>

namespace robot_scene_manager_interface
{
MoveItSceneManager::MoveItSceneManager(const robot_model_interface::MoveItRobotModel& model)
  : scene_(std::make_shared<planning_scene::PlanningScene>(model.native_model_ptr())), query_(scene_)
{
}

void MoveItSceneManager::add_object(const SceneObject& object)
{
  detail::validate(object);
  auto world = scene_->getWorldNonConst();
  if(world->hasObject(object.id) || scene_->getCurrentState().hasAttachedBody(object.id) ||
     scene_->getRobotModel()->hasLinkModel(object.id))
  {
    throw std::invalid_argument("ID already exists: " + object.id);
  }
  auto shape = std::visit([](const auto& value) -> shapes::ShapeConstPtr {
    using T = std::decay_t<decltype(value)>;
    if constexpr (std::is_same_v<T, Sphere>)
    {
      return std::make_shared<shapes::Sphere>(value.radius);
    }
    else if constexpr (std::is_same_v<T, Cylinder>)
    {
      return std::make_shared<shapes::Cylinder>(value.radius, value.height);
    }
    else
    {
      return std::make_shared<shapes::Box>(value.dimensions.x(), value.dimensions.y(), value.dimensions.z());
    }
  }, object.geometry);
  world->addToObject(object.id, object.pose, shape, Eigen::Isometry3d::Identity());
  scene_changed();
}

void MoveItSceneManager::move_object(const std::string& id, const Eigen::Isometry3d& pose)
{
  detail::validate_pose(pose);
  if(!scene_->getWorld()->hasObject(id) || !scene_->getWorldNonConst()->setObjectPose(id, pose))
  {
    throw std::invalid_argument("Unknown world object: " + id);
  }
  scene_changed();
}

void MoveItSceneManager::remove_object(const std::string& id)
{
  if(!scene_->getWorldNonConst()->removeObject(id))
  {
    throw std::invalid_argument("Unknown world object: " + id);
  }
  scene_changed();
}

Eigen::Isometry3d MoveItSceneManager::object_pose(const std::string& id) const
{
  if(auto object = scene_->getWorld()->getObject(id))
  {
    return object->pose_;
  }
  if(scene_->getCurrentState().hasAttachedBody(id))
  {
    auto& state = scene_->getCurrentStateNonConst();
    state.update();
    return state.getAttachedBody(id)->getGlobalPose();
  }
  throw std::invalid_argument("Unknown object: " + id);
}

void MoveItSceneManager::attach_object(const std::string& id, const std::string& link,
                                      const std::vector<std::string>& touch_links)
{
  if(!scene_->getWorld()->hasObject(id) || !scene_->getRobotModel()->hasLinkModel(link))
  {
    throw std::invalid_argument("Unknown world object or attachment link");
  }
  for(const auto& name : touch_links)
  {
    if(!scene_->getRobotModel()->hasLinkModel(name))
    {
      throw std::invalid_argument("Unknown touch link: " + name);
    }
  }
  moveit_msgs::msg::AttachedCollisionObject attachment;
  attachment.link_name = link;
  attachment.touch_links = touch_links;
  attachment.touch_links.push_back(link);
  attachment.object.id = id;
  attachment.object.operation = moveit_msgs::msg::CollisionObject::ADD;
  scene_->getCurrentStateNonConst().update();
  if(!scene_->processAttachedCollisionObjectMsg(attachment))
  {
    throw std::runtime_error("Cannot attach " + id);
  }
  scene_changed();
}

void MoveItSceneManager::detach_object(const std::string& id)
{
  if(!scene_->getCurrentState().hasAttachedBody(id))
  {
    throw std::invalid_argument("Unknown attachment: " + id);
  }
  moveit_msgs::msg::AttachedCollisionObject attachment;
  attachment.object.id = id;
  attachment.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
  scene_->getCurrentStateNonConst().update();
  if(!scene_->processAttachedCollisionObjectMsg(attachment))
  {
    throw std::runtime_error("Cannot detach " + id);
  }
  scene_changed();
}

namespace
{
void apply_positions(moveit::core::RobotState& state, const robot_collision_interface::JointPositions& positions)
{
  const auto& model = *state.getRobotModel();
  for(const auto& [name, value] : positions)
  {
    const auto& variables = model.getVariableNames();
    if(!std::isfinite(value) || std::find(variables.begin(), variables.end(), name) == variables.end() ||
       model.getJointOfVariable(name)->getMimic())
    {
      throw std::invalid_argument("Invalid independent position: " + name);
    }
  }
  state.setVariablePositions(positions);
}
}  // namespace

void MoveItSceneManager::set_joint_positions(const std::map<std::string, double>& positions)
{
  apply_positions(scene_->getCurrentStateNonConst(), positions);
}

bool MoveItSceneManager::StateQuery::in_collision_at(const robot_collision_interface::JointPositions& positions) const
{
  auto state = scene_->getCurrentState();
  apply_positions(state, positions);
  for(const auto& [name, _] : positions)
  {
    if(state.getRobotModel()->getJointOfVariable(name)->getVariableCount() != 1)
    {
      throw std::invalid_argument("Sampled collision checks require single-DOF joints: " + name);
    }
  }
  return scene_->isStateColliding(state);
}

bool MoveItSceneManager::StateQuery::violates_clearance(const robot_collision_interface::JointPositions& positions,
                                                       double metres) const
{
  if(!std::isfinite(metres) || metres < 0.)
  {
    throw std::invalid_argument("Invalid clearance");
  }
  auto state = scene_->getCurrentState();
  apply_positions(state, positions);
  state.update();
  if(scene_->isStateColliding(state))
  {
    return true;
  }
  if(metres == 0.)
  {
    return false;
  }
  const auto& acm = scene_->getAllowedCollisionMatrix();
  return scene_->getCollisionEnvUnpadded()->distanceSelf(state, acm) <= metres ||
         scene_->getCollisionEnv()->distanceRobot(state, acm) <= metres;
}

robot_collision_interface::ClearanceViolations MoveItSceneManager::StateQuery::clearance_violations(
    const robot_collision_interface::JointPositions& positions, double metres) const
{
  if(!std::isfinite(metres) || metres < 0.)
  {
    throw std::invalid_argument("Invalid clearance");
  }
  auto state = scene_->getCurrentState();
  apply_positions(state, positions);
  state.update();
  collision_detection::DistanceRequest request;
  request.type = collision_detection::DistanceRequestType::ALL;
  request.enable_signed_distance = true;
  request.distance_threshold = std::nextafter(metres, std::numeric_limits<double>::infinity());
  request.acm = &scene_->getAllowedCollisionMatrix();
  collision_detection::DistanceResult result;
  scene_->getCollisionEnvUnpadded()->distanceSelf(request, result, state);
  scene_->getCollisionEnv()->distanceRobot(request, result, state);
  robot_collision_interface::ClearanceViolations violations;
  for(const auto& [pair, distances] : result.distances)
  {
    for(const auto& sample : distances)
    {
      if(!std::isfinite(sample.distance))
      {
        throw std::runtime_error("Invalid collision distance");
      }
      if(sample.distance <= metres)
      {
        violations[pair] = std::max(violations[pair], metres - sample.distance);
      }
    }
  }
  return violations;
}

bool MoveItSceneManager::StateQuery::in_collision_except(const robot_collision_interface::JointPositions& positions,
                                                         const robot_collision_interface::ContactPairs& pairs) const
{
  auto state = scene_->getCurrentState();
  apply_positions(state, positions);
  auto acm = scene_->getAllowedCollisionMatrix();
  for(const auto& [link, object] : pairs)
  {
    acm.setEntry(link, object, true);
  }
  collision_detection::CollisionResult result;
  scene_->checkCollision(collision_detection::CollisionRequest{}, result, state, acm);
  return result.collision;
}

void MoveItSceneManager::set_collision_allowed(const std::string& first, const std::string& second, bool allowed)
{
  if(first.empty() || second.empty())
  {
    throw std::invalid_argument("Empty collision pair name");
  }
  scene_->getAllowedCollisionMatrixNonConst().setEntry(first, second, allowed);
  scene_changed();
}

std::vector<SceneBox> MoveItSceneManager::world_boxes() const
{
  std::vector<SceneBox> surfaces;
  for(const auto& [id, object] : *scene_->getWorld())
  {
    if(object->shapes_.size() != 1 || object->shapes_.front()->type != shapes::BOX)
    {
      continue;
    }
    const auto& box = static_cast<const shapes::Box&>(*object->shapes_.front());
    surfaces.push_back({object->global_shape_poses_.front(), 0.5 * Eigen::Vector3d(box.size), id});
  }
  return surfaces;
}

bool MoveItSceneManager::in_collision()
{
  return scene_->isStateColliding();
}
}  // namespace robot_scene_manager_interface
