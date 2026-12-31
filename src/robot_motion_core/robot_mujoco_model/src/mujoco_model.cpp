#include <robot_mujoco_model/mujoco_model.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <tinyxml2.h>

#include <cmath>
#include <stdexcept>
#include <string_view>

namespace robot_mujoco_model
{
namespace
{
std::filesystem::path mesh_path(std::string_view uri, const std::filesystem::path& directory)
{
  std::filesystem::path path;
  if(uri.starts_with("package://"))
  {
    uri.remove_prefix(10);
    const auto slash = uri.find('/');
    if(slash == 0 || slash == uri.npos)
    {
      throw std::invalid_argument("Invalid mesh package URI: " + std::string(uri));
    }
    path = ament_index_cpp::get_package_share_directory(std::string(uri.substr(0, slash)));
    path /= uri.substr(slash + 1);
  }
  else
  {
    if(uri.starts_with("file://"))
    {
      uri.remove_prefix(7);
    }
    path = directory / uri;
  }
  if(!std::filesystem::is_regular_file(path))
  {
    throw std::runtime_error("Missing MuJoCo mesh: " + path.string());
  }
  return std::filesystem::absolute(path).lexically_normal();
}

std::string prepare_urdf(const robot_model_interface::RobotDescription& description)
{
  tinyxml2::XMLDocument document;
  if(document.Parse(description.urdf_xml.c_str()) != tinyxml2::XML_SUCCESS || !document.FirstChildElement("robot"))
  {
    throw std::invalid_argument("Invalid robot URDF: " + description.source_path.string());
  }
  auto* robot = document.FirstChildElement("robot");
  auto* options = robot->FirstChildElement("mujoco");
  if(!options)
  {
    options = robot->InsertNewChildElement("mujoco");
  }
  auto* compiler = options->FirstChildElement("compiler");
  if(!compiler)
  {
    compiler = options->InsertNewChildElement("compiler");
  }
  compiler->SetAttribute("strippath", false);
  compiler->SetAttribute("discardvisual", false);
  compiler->SetAttribute("fusestatic", false);

  for(auto* link = robot->FirstChildElement("link"); link; link = link->NextSiblingElement("link"))
  {
    for(auto* item = link->FirstChildElement(); item; item = item->NextSiblingElement())
    {
      auto* geometry = item->FirstChildElement("geometry");
      auto* mesh = geometry ? geometry->FirstChildElement("mesh") : nullptr;
      if(mesh && mesh->Attribute("filename"))
      {
        const auto path = mesh_path(mesh->Attribute("filename"), description.source_path.parent_path());
        mesh->SetAttribute("filename", path.c_str());
      }
    }
  }
  tinyxml2::XMLPrinter xml;
  document.Print(&xml);
  return xml.CStr();
}

void add_imu(mjSpec* spec, const std::string& frame)
{
  auto* body = mjs_findBody(spec, frame.c_str());
  if(frame.empty() || !body || body == mjs_findBody(spec, "world"))
  {
    throw std::invalid_argument("Unknown MuJoCo IMU link: " + frame);
  }
  if(mjs_findElement(spec, mjOBJ_SITE, frame.c_str()))
  {
    throw std::invalid_argument("Duplicate MuJoCo IMU site: " + frame);
  }

  // fusestatic=false preserves the URDF link transform. An identity site inherits it exactly once.
  auto* site = mjs_addSite(body, nullptr);
  if(!site || mjs_setName(site->element, frame.c_str()) != 0)
  {
    throw std::runtime_error("Cannot create MuJoCo IMU site: " + frame);
  }
  site->rgba[3] = 0.0f;
  const auto add_sensor = [&](mjtSensor type, const char* suffix) {
    const auto name = frame + suffix;
    auto* sensor = mjs_addSensor(spec);
    if(!sensor || mjs_setName(sensor->element, name.c_str()) != 0)
    {
      throw std::runtime_error("Cannot create MuJoCo sensor: " + name);
    }
    sensor->type = type;
    sensor->objtype = mjOBJ_SITE;
    mjs_setString(sensor->objname, frame.c_str());
  };
  add_sensor(mjSENS_FRAMEQUAT, "_framequat");
  add_sensor(mjSENS_GYRO, "_gyro");
  add_sensor(mjSENS_ACCELEROMETER, "_accelerometer");
}
}  // namespace

MujocoModel::MujocoModel(const robot_model_interface::RobotDescription& description,
                         const std::vector<std::string>& imu_frames)
{
  const auto xml = prepare_urdf(description);
  char error[2048]{};
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
      mj_parseXMLString(xml.c_str(), nullptr, error, sizeof(error)), mj_deleteSpec);
  if(!spec)
  {
    throw std::runtime_error("MuJoCo URDF import failed: " + std::string(error));
  }

  auto* world = mjs_findBody(spec.get(), "world");
  if(!world)
  {
    throw std::runtime_error("MuJoCo imported no world body");
  }
  for(const auto& frame : imu_frames)
  {
    add_imu(spec.get(), frame);
  }
  // G1 Rev 1.0 at q=0: the bottom of each foot sphere is at z=-0.79186375 m.
  auto* floor = mjs_addGeom(world, nullptr);
  floor->type = mjGEOM_PLANE;
  floor->pos[2] = -0.79186;
  floor->size[0] = floor->size[1] = 0;
  floor->size[2] = 0.05;
  floor->rgba[0] = 0.22f;
  floor->rgba[1] = 0.27f;
  floor->rgba[2] = 0.32f;
  auto* light = mjs_addLight(world, nullptr);
  light->type = mjLIGHT_DIRECTIONAL;
  light->pos[0] = 1.5;
  light->pos[1] = -1;
  light->pos[2] = 2;
  light->dir[0] = -1.5;
  light->dir[1] = 1;
  light->dir[2] = -2;
  spec->visual.global.azimuth = 150;
  spec->visual.global.elevation = -10;

  model_.reset(mj_compile(spec.get(), nullptr));
  if(!model_)
  {
    throw std::runtime_error("MuJoCo compile failed: " + std::string(mjs_getError(spec.get())));
  }
  // Draw the visual meshes only. Collision geometry stays active for physics.
  for(int i = 0; i < model_->ngeom; ++i)
  {
    if(model_->geom_bodyid[i] != 0 && (model_->geom_contype[i] || model_->geom_conaffinity[i]))
    {
      model_->geom_rgba[4 * i + 3] = 0;
    }
  }
  data_.reset(mj_makeData(model_.get()));
  if(!data_)
  {
    throw std::runtime_error("MuJoCo could not allocate mjData");
  }
  mj_forward(model_.get(), data_.get());
}

void MujocoModel::set_timestep(double seconds)
{
  if(!std::isfinite(seconds) || seconds <= 0.0)
  {
    throw std::invalid_argument("MuJoCo timestep must be finite and positive");
  }
  model_->opt.timestep = seconds;
}

void MujocoModel::reset()
{
  mj_resetData(model_.get(), data_.get());
  mj_forward(model_.get(), data_.get());
}

void MujocoModel::save(const std::filesystem::path& path) const
{
  mj_saveModel(model_.get(), path.c_str(), nullptr, 0);
  if(!std::filesystem::is_regular_file(path) || std::filesystem::file_size(path) != mj_sizeModel(model_.get()))
  {
    throw std::runtime_error("Failed to write MuJoCo model: " + path.string());
  }
}
}  // namespace robot_mujoco_model
