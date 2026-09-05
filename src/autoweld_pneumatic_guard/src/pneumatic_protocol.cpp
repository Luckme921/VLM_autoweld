#include "autoweld_pneumatic_guard/pneumatic_protocol.hpp"

#include <iomanip>
#include <sstream>

namespace autoweld_pneumatic_guard
{
namespace
{

constexpr SerialFrame kOpenRequest{0xA0, 0x01, 0x03, 0xA4};
constexpr SerialFrame kOpenResponse{0xA0, 0x01, 0x01, 0xA2};
constexpr SerialFrame kCloseRequest{0xA0, 0x01, 0x02, 0xA3};
constexpr SerialFrame kCloseResponse{0xA0, 0x01, 0x00, 0xA1};

}  // namespace

const SerialFrame & request_frame(const GuardCommand command)
{
  return command == GuardCommand::kOpen ? kOpenRequest : kCloseRequest;
}

const SerialFrame & expected_response_frame(const GuardCommand command)
{
  return command == GuardCommand::kOpen ? kOpenResponse : kCloseResponse;
}

bool response_matches(const GuardCommand command, const SerialFrame & response)
{
  return response == expected_response_frame(command);
}

std::string frame_to_hex(const SerialFrame & frame)
{
  std::ostringstream stream;
  stream << std::uppercase << std::hex << std::setfill('0');

  for (std::size_t index = 0; index < frame.size(); ++index) {
    if (index != 0U) {
      stream << ' ';
    }
    stream << std::setw(2) << static_cast<unsigned int>(frame[index]);
  }

  return stream.str();
}

}  // namespace autoweld_pneumatic_guard
