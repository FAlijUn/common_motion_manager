#include <robot_scene_manager_interface/curobo/scene_manager.hpp>
#include <robot_model_interface/curobo/robot_model.hpp>
#include <robot_kinematics_interface/curobo/kinematics.hpp>
#include <robot_scene_manager_interface/curobo/robot_geometry.hpp>
#include <robot_scene_manager_interface/validation.hpp>
#include <ccd/ccd.h>
#include <fcl/narrowphase/collision.h>
#include <fcl/geometry/shape/box.h>
#include <fcl/geometry/shape/cylinder.h>
#include <optional>

namespace robot_scene_manager_interface
{
namespace
{
namespace cr = curobo::robot;
using Transform = Eigen::Isometry3d;

float as_float(double value)
{
  const float converted = static_cast<float>(value);
  if(!std::isfinite(converted))
  {
    throw std::invalid_argument("Value outside cuRobo float range");
  }
  return converted;
}

cr::Pose to_native(const Transform& transform)
{
  Eigen::Quaterniond q(transform.linear());
  const auto& p = transform.translation();
  return {{as_float(p.x()),as_float(p.y()),as_float(p.z())},
          {as_float(q.w()),as_float(q.x()),as_float(q.y()),as_float(q.z())}};
}

cr::ObstacleHandle insert(cr::Scene& scene, const SceneObject& object)
{
  const auto pose = to_native(object.pose);
  return std::visit([&](const auto& s) {
    using T = std::decay_t<decltype(s)>;
    if constexpr (std::is_same_v<T, Sphere>)
    {
      return scene.add_sphere({object.id, pose, as_float(s.radius)});
    }
    else if constexpr (std::is_same_v<T, Cylinder>)
    {
      return scene.add_cylinder({object.id, pose, as_float(s.radius), as_float(s.height)});
    }
    else
    {
      return scene.add_cuboid({object.id, pose, {as_float(s.dimensions.x()), as_float(s.dimensions.y()),
                                                 as_float(s.dimensions.z())}});
    }
  }, object.geometry);
}

double enclosing_radius(const Geometry& geometry)
{
  return std::visit([](const auto& s) {
    using T = std::decay_t<decltype(s)>;
    if constexpr (std::is_same_v<T, Sphere>)
    {
      return s.radius;
    }
    else if constexpr (std::is_same_v<T, Cylinder>)
    {
      return std::hypot(s.radius, 0.5 * s.height);
    }
    else
    {
      return 0.5 * s.dimensions.norm();
    }
  }, geometry);
}

struct WorldCylinder
{
  Transform world_T_cylinder;
  Cylinder shape;

  bool intersects(const Eigen::Vector3d& center, double radius) const
  {
    const Eigen::Vector3d local = world_T_cylinder.inverse() * center;
    const double radial = std::max(0.0, local.head<2>().norm() - shape.radius);
    const double axial = std::max(0.0, std::abs(local.z()) - 0.5 * shape.height);
    return std::hypot(radial, axial) <= radius;
  }

  // Furthest point on the solid cylinder along a world-frame search direction.
  static void support(const void* object, const ccd_vec3_t* direction, ccd_vec3_t* point)
  {
    const auto& c = *static_cast<const WorldCylinder*>(object);
    const auto& pose = c.world_T_cylinder;
    const Eigen::Vector3d local = pose.linear().transpose() *
        Eigen::Vector3d(ccdVec3X(direction), ccdVec3Y(direction), ccdVec3Z(direction));
    Eigen::Vector3d tip = Eigen::Vector3d::Zero();
    const double radial = local.head<2>().norm();
    if(radial > 0)
    {
      tip.head<2>() = local.head<2>() * (c.shape.radius / radial);
    }
    if(local.z() != 0)
    {
      tip.z() = std::copysign(0.5 * c.shape.height, local.z());
    }
    const Eigen::Vector3d world = pose * tip;
    ccdVec3Set(point, world.x(), world.y(), world.z());
  }

  bool intersects(const WorldCylinder& other) const
  {
    // Parallel or antiparallel axes reduce to overlapping disks and axial intervals.
    const Eigen::Vector3d axis = world_T_cylinder.linear().col(2);
    if(axis.cross(other.world_T_cylinder.linear().col(2)).squaredNorm() == 0)
    {
      const Eigen::Vector3d delta = other.world_T_cylinder.translation() - world_T_cylinder.translation();
      return std::abs(delta.dot(axis)) <= 0.5 * (shape.height + other.shape.height) &&
             delta.cross(axis).norm() <= shape.radius + other.shape.radius;
    }

    ccd_t solver;
    CCD_INIT(&solver);
    solver.support1 = solver.support2 = support;
    solver.max_iterations = 256;
    return ccdGJKIntersect(this, &other, &solver) != 0;
  }
};

struct WorldBox
{
  Transform pose;
  Box shape;

  bool intersects(const Eigen::Vector3d& center, double radius) const
  {
    const Eigen::Vector3d outside = (pose.inverse() * center).cwiseAbs() - 0.5 * shape.dimensions;
    return outside.cwiseMax(0.).squaredNorm() <= radius * radius;
  }

  static void support(const void* object, const ccd_vec3_t* direction, ccd_vec3_t* point)
  {
    const auto& box = *static_cast<const WorldBox*>(object);
    const Eigen::Vector3d local = box.pose.linear().transpose() *
        Eigen::Vector3d(ccdVec3X(direction), ccdVec3Y(direction), ccdVec3Z(direction));
    const Eigen::Vector3d corner = 0.5 * box.shape.dimensions.cwiseProduct(local.cwiseSign());
    const Eigen::Vector3d world = box.pose * corner;
    ccdVec3Set(point, world.x(), world.y(), world.z());
  }

  template<class Primitive>
  bool intersects(const Primitive& other) const
  {
    ccd_t solver;
    CCD_INIT(&solver);
    solver.support1 = support;
    solver.support2 = Primitive::support;
    solver.max_iterations = 256;
    return ccdGJKIntersect(this, &other, &solver) != 0;
  }

  bool intersects(const SceneObject& object) const
  {
    return std::visit([&](const auto& other) {
      using T = std::decay_t<decltype(other)>;
      if constexpr (std::is_same_v<T, Box>)
      {
        return intersects(WorldBox{object.pose, other});
      }
      else if constexpr (std::is_same_v<T, Cylinder>)
      {
        return intersects(WorldCylinder{object.pose, other});
      }
      else
      {
        return intersects(object.pose.translation(), other.radius);
      }
    }, object.geometry);
  }
};

// Positive inside the padded geometry. Use the signed solid distance even when
// a sphere centre is inside the obstacle, where an unsigned distance is zero.
double sphere_depth(const Eigen::Vector3d& center, double radius, const SceneObject& other)
{
  const Eigen::Vector3d local = other.pose.inverse() * center;
  return std::visit([&](const auto& shape) -> double {
    using T = std::decay_t<decltype(shape)>;
    if constexpr (std::is_same_v<T, Sphere>)
    {
      return radius + shape.radius - local.norm();
    }
    else if constexpr (std::is_same_v<T, Box>)
    {
      const Eigen::Vector3d delta = local.cwiseAbs() - 0.5 * shape.dimensions;
      return radius - delta.cwiseMax(0.).norm() - std::min(0., delta.maxCoeff());
    }
    else
    {
      const Eigen::Vector2d delta(local.head<2>().norm() - shape.radius, std::abs(local.z()) - 0.5 * shape.height);
      return radius - delta.cwiseMax(0.).norm() - std::min(0., delta.maxCoeff());
    }
  }, other.geometry);
}

double penetration(const SceneObject& a, const SceneObject& b)
{
  if(const auto* sphere = std::get_if<Sphere>(&a.geometry))
  {
    return sphere_depth(a.pose.translation(), sphere->radius, b);
  }
  if(const auto* sphere = std::get_if<Sphere>(&b.geometry))
  {
    return sphere_depth(b.pose.translation(), sphere->radius, a);
  }
  auto solid = [](const Geometry& shape) -> std::unique_ptr<fcl::CollisionGeometryd> {
    if(const auto* box = std::get_if<Box>(&shape))
    {
      return std::make_unique<fcl::Boxd>(box->dimensions);
    }
    const auto& cylinder = std::get<Cylinder>(shape);
    return std::make_unique<fcl::Cylinderd>(cylinder.radius, cylinder.height);
  };
  const auto first = solid(a.geometry), second = solid(b.geometry);
  fcl::CollisionResultd result;
  fcl::collide(first.get(), a.pose, second.get(), b.pose, fcl::CollisionRequestd(16, true), result);
  if(!result.numContacts())
  {
    throw std::runtime_error("Cannot measure collision recovery depth");
  }
  double depth = 0.;
  for(size_t i = 0; i < result.numContacts(); ++i)
  {
    const double d = result.getContact(i).penetration_depth;
    if(!std::isfinite(d))
    {
      throw std::runtime_error("Invalid collision recovery depth");
    }
    depth = std::max(depth, d);
  }
  return depth;
}

struct Attachment
{
  std::size_t frame;
  Transform link_T_object;
  std::set<std::string> touch;
};

struct Entry
{
  SceneObject object;
  cr::ObstacleHandle handle;
  std::optional<Attachment> attachment;
};
}  // namespace

struct CuRoboSceneManager::Impl final : public robot_collision_interface::CollisionStateQuery
{
  detail::RobotGeometry geometry;
  robot_model_interface::CuRoboRobotModel model;
  std::unique_ptr<robot_kinematics_interface::KinematicsInterface> fk;
  Eigen::VectorXd q;
  std::vector<Transform> poses;
  std::map<std::string, Entry> objects;
  cr::Scene scene;

  Impl(const robot_model_interface::RobotDescription& description, const cr::SceneConfig& config)
    : geometry(description), model(geometry.frames, config.device_ordinal), scene(config)
  {
    model.load(description);
    fk = robot_kinematics_interface::make_curobo_kinematics(model, {{}, geometry.frames});
    q.resize(fk->full_joint_names().size());
    for(Eigen::Index i = 0; i < q.size(); ++i)
    {
      q[i] = geometry.initial_positions.at(fk->full_joint_names()[i]);
    }
    poses = evaluate_poses(q);
  }

  std::vector<Transform> evaluate_poses(const Eigen::VectorXd& next) const
  {
    const auto frames = fk->evaluate(next);
    std::vector<Transform> result;
    result.reserve(frames.size());
    for(const auto& frame : frames)
    {
      if(!frame.root_T_tcp.matrix().allFinite())
      {
        throw std::runtime_error("Non-finite cuRobo FK");
      }
      result.push_back(frame.root_T_tcp);
    }
    return result;
  }

  Eigen::VectorXd with_positions(const robot_collision_interface::JointPositions& positions) const
  {
    auto next = q;
    const auto& names = fk->full_joint_names();
    for(const auto& [name, value] : positions)
    {
      const auto it = std::find(names.begin(), names.end(), name);
      if(it == names.end())
      {
        throw std::invalid_argument("Unknown independent joint: " + name);
      }
      next[it - names.begin()] = value;
    }
    return next;
  }

  bool collides(const std::vector<Transform>& link_poses, const robot_collision_interface::ContactPairs& pairs = {},
                double margin = 0., robot_collision_interface::ClearanceViolations* depths = nullptr) const;

  bool in_collision_at(const robot_collision_interface::JointPositions& positions) const override
  {
    return collides(evaluate_poses(with_positions(positions)));
  }

  bool violates_clearance(const robot_collision_interface::JointPositions& positions, double metres) const override
  {
    if(!std::isfinite(metres) || metres < 0.)
    {
      throw std::invalid_argument("Invalid clearance");
    }
    return collides(evaluate_poses(with_positions(positions)), {}, metres);
  }

  robot_collision_interface::ClearanceViolations clearance_violations(
      const robot_collision_interface::JointPositions& positions, double metres) const override
  {
    if(!std::isfinite(metres) || metres < 0.)
    {
      throw std::invalid_argument("Invalid clearance");
    }
    robot_collision_interface::ClearanceViolations depths;
    collides(evaluate_poses(with_positions(positions)), {}, metres, &depths);
    return depths;
  }

  bool in_collision_except(const robot_collision_interface::JointPositions& positions,
                           const robot_collision_interface::ContactPairs& pairs) const override
  {
    return collides(evaluate_poses(with_positions(positions)), pairs);
  }

  std::size_t frame(const std::string& name) const
  {
    const auto it = std::find(geometry.frames.begin(), geometry.frames.end(), name);
    if(it == geometry.frames.end())
    {
      throw std::invalid_argument("Unknown link: " + name);
    }
    return it - geometry.frames.begin();
  }

  Entry& world_object(const std::string& id)
  {
    auto it = objects.find(id);
    if(it == objects.end() || it->second.attachment)
    {
      throw std::invalid_argument("Unknown world object: " + id);
    }
    return it->second;
  }

  Transform pose(const Entry& e) const
  {
    if(e.attachment)
    {
      return poses[e.attachment->frame] * e.attachment->link_T_object;
    }
    return e.object.pose;
  }
};

CuRoboSceneManager::CuRoboSceneManager(const robot_model_interface::RobotDescription& description,
                                       const cr::SceneConfig& config)
  : impl_(std::make_unique<Impl>(description, config)) {}
CuRoboSceneManager::~CuRoboSceneManager() = default;
const cr::Scene& CuRoboSceneManager::native_scene() const { return impl_->scene; }

void CuRoboSceneManager::set_joint_positions(const std::map<std::string, double>& positions)
{
  auto next = impl_->with_positions(positions);
  impl_->poses = impl_->evaluate_poses(next);
  impl_->q.swap(next);
}

void CuRoboSceneManager::add_object(const SceneObject& object)
{
  detail::validate(object);
  const auto& frames = impl_->geometry.frames;
  if(std::find(frames.begin(), frames.end(), object.id) != frames.end())
  {
    throw std::invalid_argument("ID is a robot link: " + object.id);
  }
  auto [it, added] = impl_->objects.try_emplace(object.id, Entry{object, {}, {}});
  if(!added)
  {
    throw std::invalid_argument("Duplicate object: " + object.id);
  }
  try {
    it->second.handle = insert(impl_->scene, object);
  } catch (...) {
    impl_->objects.erase(it);
    throw;
  }
  scene_changed();
}

void CuRoboSceneManager::move_object(const std::string& id, const Transform& pose)
{
  detail::validate_pose(pose);
  auto& e = impl_->world_object(id);
  impl_->scene.update_obstacle_pose(e.handle, to_native(pose));
  e.object.pose = pose;
  scene_changed();
}

void CuRoboSceneManager::remove_object(const std::string& id)
{
  auto& entry = impl_->world_object(id);
  impl_->scene.remove_primitive(entry.handle);
  impl_->objects.erase(id);
  scene_changed();
}

Transform CuRoboSceneManager::object_pose(const std::string& id) const
{
  const auto it = impl_->objects.find(id);
  if(it == impl_->objects.end())
  {
    throw std::invalid_argument("Unknown object: " + id);
  }
  return impl_->pose(it->second);
}

void CuRoboSceneManager::attach_object(const std::string& id, const std::string& link,
                                      const std::vector<std::string>& touch_links)
{
  auto& e = impl_->world_object(id);
  const auto frame = impl_->frame(link);
  Attachment attachment{frame, impl_->poses[frame].inverse() * e.object.pose, {link}};
  for(const auto& name : touch_links)
  {
    impl_->frame(name);
    attachment.touch.insert(name);
  }
  impl_->scene.set_obstacle_enabled(e.handle, false);
  e.attachment.emplace(std::move(attachment));
  scene_changed();
}

void CuRoboSceneManager::detach_object(const std::string& id)
{
  auto it = impl_->objects.find(id);
  if(it == impl_->objects.end() || !it->second.attachment)
  {
    throw std::invalid_argument("Unknown attachment: " + id);
  }
  auto& e = it->second;
  const Transform released = impl_->pose(e);
  impl_->scene.update_obstacle_pose(e.handle, to_native(released));
  impl_->scene.set_obstacle_enabled(e.handle, true);
  e.object.pose = released;
  e.attachment.reset();
  scene_changed();
}

void CuRoboSceneManager::set_collision_allowed(const std::string& first, const std::string& second, bool allowed)
{
  if(first.empty() || second.empty())
  {
    throw std::invalid_argument("Empty collision pair name");
  }
  impl_->geometry.allowed_pairs[std::minmax(first, second)] = allowed;
  scene_changed();
}

std::vector<SceneBox> CuRoboSceneManager::world_boxes() const
{
  std::vector<SceneBox> surfaces;
  for(const auto& [id, entry] : impl_->objects)
  {
    if(entry.attachment)
    {
      continue;
    }
    if(const auto* box = std::get_if<Box>(&entry.object.geometry))
    {
      surfaces.push_back({entry.object.pose, 0.5 * box->dimensions, id});
    }
  }
  return surfaces;
}

bool CuRoboSceneManager::in_collision()
{
  return impl_->collides(impl_->poses);
}

const robot_collision_interface::CollisionStateQuery& CuRoboSceneManager::collision_query() const
{
  return *impl_;
}

bool CuRoboSceneManager::Impl::collides(const std::vector<Transform>& link_poses,
                                       const robot_collision_interface::ContactPairs& pairs, double margin,
                                       robot_collision_interface::ClearanceViolations* depths) const
{
  struct Body {
    const std::string& name;
    Eigen::Vector3d center;
    double radius;
    const Attachment* attachment;
    std::optional<std::size_t> cylinder;
    std::optional<std::size_t> box;
  };
  const auto& g = geometry;
  std::vector<WorldCylinder> cylinders;
  for(const auto& c : g.cylinders)
  {
    cylinders.push_back({link_poses[c.frame] * c.link_T_cylinder, c.shape});
  }

  std::vector<WorldBox> boxes;
  for(const auto& box : g.boxes)
  {
    boxes.push_back({link_poses[box.frame] * box.link_T_box, box.shape});
  }

  std::vector<Body> bodies;
  for(const auto& s : g.spheres)
  {
    bodies.push_back({g.frames[s.frame], link_poses[s.frame] * s.center, s.radius, nullptr, s.cylinder, s.box});
  }
  for(const auto& [name, entry] : objects)
  {
    if(!entry.attachment)
    {
      continue;
    }
    const auto pose = link_poses[entry.attachment->frame] * entry.attachment->link_T_object;
    std::optional<std::size_t> cylinder;
    if(const auto* shape = std::get_if<Cylinder>(&entry.object.geometry))
    {
      cylinder = cylinders.size();
      cylinders.push_back({pose, *shape});
    }
    std::optional<std::size_t> box;
    if(const auto* shape = std::get_if<Box>(&entry.object.geometry))
    {
      box = boxes.size();
      boxes.push_back({pose, *shape});
    }
    bodies.push_back({name, pose.translation(), enclosing_radius(entry.object.geometry), &*entry.attachment, cylinder, box});
  }

  // Dilate each self body by half the requested separation. The expanded
  // boxes/cylinders conservatively enclose the rounded offset geometry.
  for(auto& box : boxes)
  {
    box.shape.dimensions.array() += margin;
  }
  for(auto& c : cylinders)
  {
    c.shape.radius += 0.5 * margin;
    c.shape.height += margin;
  }
  auto primitive = [&](const Body& body, double sphere_padding) -> SceneObject {
    if(body.box)
    {
      return {body.name, boxes[*body.box].shape, boxes[*body.box].pose};
    }
    if(body.cylinder)
    {
      return {body.name, cylinders[*body.cylinder].shape, cylinders[*body.cylinder].world_T_cylinder};
    }
    Transform pose = Transform::Identity();
    pose.translation() = body.center;
    return {body.name, Sphere{body.radius + sphere_padding}, pose};
  };
  auto record = [&](const SceneObject& a, const SceneObject& b) {
    auto& depth = (*depths)[std::minmax(a.id, b.id)];
    depth = std::max(depth, penetration(a, b));
  };
  const auto allowed = [&](const std::string& a, const std::string& b) {
    const auto rule = g.allowed_pairs.find(std::minmax(a, b));
    if(rule != g.allowed_pairs.end())
    {
      return rule->second;
    }
    return g.default_allowed.contains(a) || g.default_allowed.contains(b);
  };
  // Several overlapping slice spheres can refer to the same primitive pair.
  std::set<std::pair<std::size_t, std::size_t>> tested_cylinders;
  for(std::size_t i = 0; i < bodies.size(); ++i)
  {
    const auto& b = bodies[i];
    for(std::size_t j = 0; j < i; ++j)
    {
      const auto& a = bodies[j];
      if(a.name == b.name || (a.attachment && b.attachment && a.attachment->frame == b.attachment->frame) || (b.attachment && b.attachment->touch.contains(a.name)) ||
         (a.attachment && a.attachment->touch.contains(b.name)))
      {
        continue;
      }
      if(allowed(a.name, b.name) || (a.center - b.center).norm() > a.radius + b.radius + margin)
      {
        continue;
      }
      if(a.box || b.box)
      {
        const auto& box = boxes[a.box ? *a.box : *b.box];
        const auto& other = a.box ? b : a;
        if(!(other.box ? box.intersects(boxes[*other.box]) :
             other.cylinder ? box.intersects(cylinders[*other.cylinder]) : box.intersects(other.center, other.radius + 0.5 * margin)))
        {
          continue;
        }
      }
      else if(a.cylinder && b.cylinder)
      {
        const auto pair = std::minmax(*a.cylinder, *b.cylinder);
        if(!tested_cylinders.emplace(pair.first, pair.second).second ||
           !cylinders[pair.first].intersects(cylinders[pair.second]))
        {
          continue;
        }
      }
      else if(a.cylinder && !cylinders[*a.cylinder].intersects(b.center, b.radius + 0.5 * margin))
      {
        continue;
      }
      else if(b.cylinder && !cylinders[*b.cylinder].intersects(a.center, a.radius + 0.5 * margin))
      {
        continue;
      }
      if(!depths)
      {
        return true;
      }
      record(primitive(a, 0.5 * margin), primitive(b, 0.5 * margin));
    }
  }
  const auto world_allowed = [&](const std::string& link, const std::string& object) {
    return allowed(link, object) || (!pairs.empty() && pairs.contains({link, object}));
  };
  // The GPU world query accepts spheres. Test boxes against the actual world
  // primitives so empty space beside a thin finger or mounting plate stays clear.
  // Against world objects, the entire clearance is on the robot side.
  for(auto& box : boxes)
  {
    box.shape.dimensions.array() += margin;
  }
  for(const auto& body : bodies)
  {
    if(!body.box)
    {
      continue;
    }
    for(const auto& [name, entry] : objects)
    {
      if(entry.attachment || world_allowed(body.name, name) || !boxes[*body.box].intersects(entry.object))
      {
        continue;
      }
      if(!depths)
      {
        return true;
      }
      record(primitive(body, margin), entry.object);
    }
  }
  if(depths)
  {
    // World queries use the cylinder slice spheres (unlike self collision).
    for(const auto& b : bodies)
    {
      if(b.box)
      {
        continue;
      }
      for(const auto& [name, entry] : objects)
      {
        if(entry.attachment || world_allowed(b.name, name))
        {
          continue;
        }
        const double depth = sphere_depth(b.center, b.radius + margin, entry.object);
        if(depth >= 0.)
        {
          auto& worst = (*depths)[std::minmax(b.name, name)];
          worst = std::max(worst, depth);
        }
      }
    }
    return !depths->empty();
  }
  std::vector<std::array<float, 4>> query;
  const auto append = [&](const Body& b) {
    query.push_back({as_float(b.center.x()), as_float(b.center.y()), as_float(b.center.z()), as_float(b.radius + margin)});
  };
  const auto names_world_object = [&](const std::string& name) {
    const auto it = objects.find(name);
    return it != objects.end() && !it->second.attachment;
  };
  const bool filter_world = std::any_of(g.allowed_pairs.begin(), g.allowed_pairs.end(), [&](const auto& rule) {
    return names_world_object(rule.first.first) || names_world_object(rule.first.second);
  });
  if(!filter_world && pairs.empty())
  {
    for(const auto& b : bodies)
    {
      if(!b.box && !g.default_allowed.contains(b.name))
      {
        append(b);
      }
    }
    return !query.empty() && scene.intersects_spheres(query);
  }
  for(const auto& [name, entry] : objects)
  {
    if(entry.attachment)
    {
      continue;
    }
    query.clear();
    for(const auto& b : bodies)
    {
      if(!b.box && !world_allowed(b.name, name))
      {
        append(b);
      }
    }
    if(!query.empty() && scene.intersects_spheres(query, entry.handle))
    {
      return true;
    }
  }
  return false;
}
}  // namespace robot_scene_manager_interface
