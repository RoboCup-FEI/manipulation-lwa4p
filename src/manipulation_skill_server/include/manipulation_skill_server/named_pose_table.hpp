#pragma once

#include <map>
#include <string>

#include "manipulation_skill_server/types.hpp"

namespace manipulation_skill_server
{

/// @brief Joint-space arm poses that callers refer to by name, such as "home".
class NamedPoseTable
{
public:
  /// @param poses Joint targets by pose name.
  /// @throws std::invalid_argument if a pose name or joint name is empty, a pose has no
  ///   joints, or a position is not finite.
  explicit NamedPoseTable(std::map<std::string, JointTarget> poses);

  /// @param name The pose name.
  /// @return The pose, or nullptr if the table has no pose with this name.
  const JointTarget * find(const std::string & name) const;

private:
  std::map<std::string, JointTarget> poses_;
};

}  // namespace manipulation_skill_server
