#pragma once

#include <stdexcept>
#include <string>

#include "rclcpp/exceptions/exceptions.hpp"
#include "rclcpp/node.hpp"

namespace manipulation_skill_server
{

/// @brief Reads a parameter, declaring it with a default if the node has not declared it.
///
/// The node may declare its parameter overrides automatically (MoveIt and MTC need that),
/// so a parameter from a YAML file may already be declared.
/// @param node The node.
/// @param name The parameter name.
/// @param default_value The value if nobody set the parameter.
/// @return The parameter value.
/// @throws rclcpp::exceptions::InvalidParameterTypeException if the value has another type.
template<typename T>
T parameter(rclcpp::Node & node, const std::string & name, const T & default_value)
{
  if (!node.has_parameter(name)) {
    return node.declare_parameter<T>(name, default_value);
  }
  return node.get_parameter(name).get_value<T>();
}

/// @brief Reads a parameter that has no sensible default.
/// @param node The node.
/// @param name The parameter name.
/// @return The parameter value.
/// @throws std::invalid_argument if the parameter is not set.
/// @throws rclcpp::exceptions::InvalidParameterTypeException if the value has another type.
template<typename T>
T required_parameter(rclcpp::Node & node, const std::string & name)
{
  if (node.has_parameter(name)) {
    return node.get_parameter(name).get_value<T>();
  }
  try {
    return node.declare_parameter<T>(name);
  } catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException &) {
    throw std::invalid_argument("the required parameter " + name + " is not set");
  }
}

}  // namespace manipulation_skill_server
