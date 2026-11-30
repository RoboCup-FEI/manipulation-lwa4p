#include "manipulation_skill_server/named_pose_table.hpp"

#include <cmath>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>

namespace manipulation_skill_server
{

NamedPoseTable::NamedPoseTable(std::map<std::string, JointTarget> poses)
: poses_(std::move(poses))
{
  for (const auto & [name, joints] : poses_) {
    if (name.empty()) {
      throw std::invalid_argument("a named pose has an empty name");
    }
    if (joints.empty()) {
      throw std::invalid_argument("named pose '" + name + "' has no joints");
    }
    for (const auto & [joint, position] : joints) {
      if (joint.empty()) {
        throw std::invalid_argument("named pose '" + name + "' has a joint with an empty name");
      }
      if (!std::isfinite(position)) {
        throw std::invalid_argument(
          "named pose '" + name + "': joint '" + joint + "' has a non-finite position");
      }
    }
  }
}

const JointTarget * NamedPoseTable::find(const std::string & name) const
{
  const auto pose = poses_.find(name);
  if (pose == poses_.end()) {
    return nullptr;
  }
  return &pose->second;
}

}  // namespace manipulation_skill_server
