#ifndef AUTOWELD_PNEUMATIC_GUARD__PNEUMATIC_PROTOCOL_HPP_
#define AUTOWELD_PNEUMATIC_GUARD__PNEUMATIC_PROTOCOL_HPP_

#include <array>
#include <cstdint>
#include <string>

namespace autoweld_pneumatic_guard
{

using SerialFrame = std::array<std::uint8_t, 4>;

enum class GuardCommand
{
  kClose,
  kOpen,
};

const SerialFrame & request_frame(GuardCommand command);
const SerialFrame & expected_response_frame(GuardCommand command);
bool response_matches(GuardCommand command, const SerialFrame & response);
std::string frame_to_hex(const SerialFrame & frame);

}  // namespace autoweld_pneumatic_guard

#endif  // AUTOWELD_PNEUMATIC_GUARD__PNEUMATIC_PROTOCOL_HPP_
