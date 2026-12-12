#include <cstdlib>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include <kdl_parser/kdl_parser.hpp>
#include <urdf/model.h>

#include <humanoid_wheel_interface_ros/MobileManipulatorDummyVisualization.h>

namespace {

using ocs2::mobile_manipulator::MobileManipulatorDummyVisualization;

const char* kPoisonedMapUrdf = R"xml(<?xml version="1.0"?>
<robot name="map_chassis_only">
  <link name="base_footprint"/>
  <link name="base_link">
    <visual>
      <material name="dup_mat"><color rgba="0.5 0.5 0.5 1.0"/></material>
    </visual>
  </link>
  <joint name="base_footprint_to_base_link" type="fixed">
    <parent link="base_footprint"/>
    <child link="base_link"/>
    <origin xyz="0 0 0.1" rpy="0 0 0"/>
  </joint>
</robot>
)xml";

std::string readFile(const std::string& path) {
  std::ifstream ifs(path);
  std::ostringstream oss;
  oss << ifs.rdbuf();
  return oss.str();
}

void require(bool cond, const std::string& msg) {
  if (!cond) {
    std::cerr << "[FAIL] " << msg << std::endl;
    std::exit(1);
  }
}

}  // namespace

int main() {
  const std::string assetsDir = KUAVO_ASSETS_DIR;
  const std::vector<std::string> wheelModels = {
      "biped_s60",     "biped_s61",     "biped_s62",     "biped_s63",
      "biped_s200062", "biped_s200063", "biped_s210062", "biped_s300062",
      "biped_s300063", "biped_s310062", "biped_s400062", "biped_s400063",
      "biped_s410062", "biped_s410063", "biped_s500062", "biped_s500063",
      "biped_s600062",
  };
  const std::vector<std::string> requiredWheelJoints = {
      "knee_joint", "leg_joint", "waist_pitch_joint", "waist_yaw_joint",
      "zarm_l1_joint", "zarm_r1_joint",
  };

  // Case 1: Poisoned /robot_description must be ignored when preferredUrdfFile is provided.
  for (const auto& modelName : wheelModels) {
    const std::string urdfPath = assetsDir + "/models/" + modelName + "/urdf/" + modelName + ".urdf";
    std::map<std::string, std::string> fakeParams = {
        {"robot_description", kPoisonedMapUrdf},
        {"/robot_description", kPoisonedMapUrdf},
    };
    auto getter = [&fakeParams](const std::string& key, std::string& out) -> bool {
      auto it = fakeParams.find(key);
      if (it == fakeParams.end()) return false;
      out = it->second;
      return true;
    };

    urdf::Model model;
    std::string resolvedFile;
    std::string loadedSource;
    require(MobileManipulatorDummyVisualization::loadUrdfModelFromXmlOrFile(
                urdfPath, getter, requiredWheelJoints, model, resolvedFile, loadedSource),
            "loadUrdfModelFromXmlOrFile failed for " + modelName);
    require(loadedSource == "file:" + urdfPath,
            "expected file source for " + modelName + ", got " + loadedSource);
    require(model.getName() != "map_chassis_only",
            "model was poisoned by /robot_description for " + modelName);
    require(model.getJoint("knee_joint") != nullptr,
            "knee_joint missing for " + modelName);
    KDL::Tree tree;
    require(kdl_parser::treeFromUrdfModel(model, tree),
            "kdl_parser::treeFromUrdfModel failed for " + modelName);
    require(tree.getNrOfJoints() >= 20,
            "unexpectedly small KDL tree for " + modelName);
  }

  // Case 2: Empty preferredUrdfFile resolves via /urdfFile and ignores poisoned /robot_description.
  {
    const std::string urdfPath = assetsDir + "/models/biped_s400063/urdf/biped_s400063.urdf";
    std::map<std::string, std::string> fakeParams = {
        {"/urdfFile", urdfPath},
        {"robot_description", kPoisonedMapUrdf},
    };
    auto getter = [&fakeParams](const std::string& key, std::string& out) -> bool {
      auto it = fakeParams.find(key);
      if (it == fakeParams.end()) return false;
      out = it->second;
      return true;
    };
    urdf::Model model;
    std::string resolvedFile;
    std::string loadedSource;
    require(MobileManipulatorDummyVisualization::loadUrdfModelFromXmlOrFile(
                "", getter, requiredWheelJoints, model, resolvedFile, loadedSource),
            "Case 2 failed");
    require(loadedSource == "file:" + urdfPath, "Case 2 wrong source: " + loadedSource);
    require(model.getJoint("base_to_joint") != nullptr, "Case 2 missing base_to_joint");
    require(model.getJoint("knee_joint") != nullptr, "Case 2 missing knee_joint");
  }

  // Case 3: No file path -> humanoid_description wins over poisoned robot_description.
  {
    const std::string s62Xml = readFile(assetsDir + "/models/biped_s62/urdf/biped_s62.urdf");
    require(!s62Xml.empty(), "failed to read biped_s62.urdf");
    std::map<std::string, std::string> fakeParams = {
        {"humanoid_description", s62Xml},
        {"robot_description", kPoisonedMapUrdf},
    };
    auto getter = [&fakeParams](const std::string& key, std::string& out) -> bool {
      auto it = fakeParams.find(key);
      if (it == fakeParams.end()) return false;
      out = it->second;
      return true;
    };
    urdf::Model model;
    std::string resolvedFile;
    std::string loadedSource;
    require(MobileManipulatorDummyVisualization::loadUrdfModelFromXmlOrFile(
                "", getter, requiredWheelJoints, model, resolvedFile, loadedSource),
            "Case 3 failed");
    require(loadedSource == "param:humanoid_description", "Case 3 wrong source: " + loadedSource);
    require(model.getJoint("knee_joint") != nullptr, "Case 3 missing knee_joint");
  }

  // Case 4: Backwards compatibility -> falls back to robot_description if it is the only valid source.
  {
    const std::string s62Xml = readFile(assetsDir + "/models/biped_s62/urdf/biped_s62.urdf");
    std::map<std::string, std::string> fakeParams = {
        {"robot_description", s62Xml},
    };
    auto getter = [&fakeParams](const std::string& key, std::string& out) -> bool {
      auto it = fakeParams.find(key);
      if (it == fakeParams.end()) return false;
      out = it->second;
      return true;
    };
    urdf::Model model;
    std::string resolvedFile;
    std::string loadedSource;
    require(MobileManipulatorDummyVisualization::loadUrdfModelFromXmlOrFile(
                "", getter, requiredWheelJoints, model, resolvedFile, loadedSource),
            "Case 4 failed");
    require(loadedSource == "param:robot_description", "Case 4 wrong source: " + loadedSource);
    require(model.getJoint("knee_joint") != nullptr, "Case 4 missing knee_joint");
  }

  std::cout << "[PASS] tf_urdf_source_test: all 17 wheel models and fallback cases verified." << std::endl;
  return 0;
}
