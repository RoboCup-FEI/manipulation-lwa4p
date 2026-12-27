#pragma once

#include <cstdint>
#include <string>
#include <utility>

#include "manipulation_interfaces/msg/outcome.hpp"

namespace manipulation_skill_server
{

using Outcome = manipulation_interfaces::msg::Outcome;

/// @brief An outcome with a code from `Outcome.msg` and a readable cause.
inline Outcome make_outcome(std::uint8_t code, std::string message)
{
  Outcome outcome;
  outcome.code = code;
  outcome.message = std::move(message);
  return outcome;
}

/// @brief An action result that carries only this outcome; its other fields are empty.
template<typename ResultT>
ResultT make_result(Outcome outcome)
{
  ResultT result;
  result.outcome = std::move(outcome);
  return result;
}

/// @brief An action result that carries only an outcome with this code and cause.
template<typename ResultT>
ResultT make_result(std::uint8_t code, std::string message)
{
  return make_result<ResultT>(make_outcome(code, std::move(message)));
}

}  // namespace manipulation_skill_server
