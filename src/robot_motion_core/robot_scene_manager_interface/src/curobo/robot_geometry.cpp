#include <robot_scene_manager_interface/curobo/robot_geometry.hpp>
#include <geometric_shapes/mesh_operations.h>
#include <srdfdom/model.h>
#include <urdf/model.h>

namespace robot_scene_manager_interface::detail
{
namespace
{
void append_geometry(RobotGeometry& robot, std::size_t frame, const urdf::Collision& collision,
                           const std::filesystem::path& source)
{
  LinkSphere bound{frame, Eigen::Vector3d::Zero(), 0};
  const auto& geometry = *collision.geometry;
  const auto& p = collision.origin.position;
  const auto& r = collision.origin.rotation;
  const Eigen::Vector3d position(p.x, p.y, p.z);
  const Eigen::Quaterniond rotation(r.w, r.x, r.y, r.z);
  if(!position.allFinite() || !rotation.coeffs().allFinite())
  {
    throw std::invalid_argument("Invalid collision origin");
  }
  switch (geometry.type) {
    case urdf::Geometry::SPHERE:
      bound.radius = dynamic_cast<const urdf::Sphere&>(geometry).radius;
      break;
    case urdf::Geometry::CYLINDER: {
      const auto& c = dynamic_cast<const urdf::Cylinder&>(geometry);
      if(!std::isfinite(c.radius) || !std::isfinite(c.length) || c.radius <= 0 || c.length <= 0)
      {
        throw std::invalid_argument("Invalid URDF cylinder");
      }
      // Enclose each short axial slice separately to avoid a single wide sphere
      // around a long forearm. The cap bounds work even for very slender geometry.
      const int count = static_cast<int>(std::clamp(std::ceil(c.length / c.radius), 1.0, 64.0));
      const double step = c.length / count;
      const auto index = robot.cylinders.size();
      robot.cylinders.push_back({frame, Eigen::Translation3d(position) * rotation, {c.radius, c.length}});
      for(int i = 0; i < count; ++i)
      {
        const Eigen::Vector3d local(0, 0, (i + 0.5) * step - 0.5 * c.length);
        robot.spheres.push_back({frame, position + rotation * local, std::hypot(c.radius, 0.5 * step), {}, index});
      }
      return;
    }
    case urdf::Geometry::BOX: {
      const auto& d = dynamic_cast<const urdf::Box&>(geometry).dim;
      const Eigen::Vector3d size(d.x, d.y, d.z);
      if(!size.allFinite() || (size.array() <= 0).any())
      {
        throw std::invalid_argument("Invalid URDF box");
      }
      bound.radius = 0.5 * size.norm();
      bound.box = robot.boxes.size();
      robot.boxes.push_back({frame, Eigen::Translation3d(position) * rotation, {size}});
      break;
    }
    case urdf::Geometry::MESH: {
      const auto& m = dynamic_cast<const urdf::Mesh&>(geometry);
      std::string uri = m.filename;
      if(uri.find("://") == std::string::npos)
      {
        std::filesystem::path path(uri);
        if(path.is_relative() && source.empty())
        {
          throw std::invalid_argument("Missing base path for " + uri);
        }
        uri = "file://" + std::filesystem::absolute(source.parent_path() / path).lexically_normal().string();
      }
      std::unique_ptr<shapes::Mesh> mesh(shapes::createMeshFromResource(uri, {m.scale.x,m.scale.y,m.scale.z}));
      if(!mesh || !mesh->vertex_count)
      {
        throw std::invalid_argument("Cannot load collision mesh " + uri);
      }
      Eigen::AlignedBox3d box;
      for(unsigned i = 0; i < mesh->vertex_count; ++i)
      {
        box.extend(Eigen::Map<const Eigen::Vector3d>(mesh->vertices + 3*i));
      }
      bound.center = box.center();
      for(unsigned i = 0; i < mesh->vertex_count; ++i)
      {
        bound.radius = std::max(bound.radius, (Eigen::Map<const Eigen::Vector3d>(mesh->vertices + 3*i) - bound.center).norm());
      }
      break;
    }
    default: throw std::invalid_argument("Unsupported URDF collision geometry");
  }
  bound.center = position + rotation * bound.center;
  if(!bound.center.allFinite() || !std::isfinite(bound.radius) || bound.radius <= 0)
  {
    throw std::invalid_argument("Invalid URDF collision sphere");
  }
  robot.spheres.push_back(bound);
}
}  // namespace

RobotGeometry::RobotGeometry(const robot_model_interface::RobotDescription& description)
{
  urdf::Model model;
  if(!model.initString(description.urdf_xml))
  {
    throw std::invalid_argument("Invalid scene URDF");
  }
  for(const auto& [name, link] : model.links_)
  {
    const auto frame = frames.size();
    frames.push_back(name);
    for(const auto& collision : link->collision_array)
    {
      append_geometry(*this, frame, *collision, description.source_path);
    }
  }
  for(const auto& [name, joint] : model.joints_)
  {
    double value = 0;
    if(joint->limits && (joint->type == urdf::Joint::REVOLUTE || joint->type == urdf::Joint::PRISMATIC) &&
       (joint->limits->lower > 0 || joint->limits->upper < 0))
    {
      value = 0.5 * (joint->limits->lower + joint->limits->upper);
    }
    initial_positions.emplace(name, value);
  }
  if(description.srdf_xml.empty())
  {
    return;
  }
  srdf::Model srdf;
  if(!srdf.initString(model, description.srdf_xml))
  {
    throw std::invalid_argument("Invalid scene SRDF");
  }
  for(const auto& link : srdf.getNoDefaultCollisionLinks())
  {
    default_allowed.insert(link);
  }
  for(const auto& pair : srdf.getEnabledCollisionPairs())
  {
    allowed_pairs[std::minmax(pair.link1_, pair.link2_)] = false;
  }
  for(const auto& pair : srdf.getDisabledCollisionPairs())
  {
    allowed_pairs[std::minmax(pair.link1_, pair.link2_)] = true;
  }
}
}  // namespace robot_scene_manager_interface::detail
