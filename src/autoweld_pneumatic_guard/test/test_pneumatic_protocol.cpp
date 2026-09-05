#include <array>
#include <cstdint>

#include "autoweld_pneumatic_guard/pneumatic_protocol.hpp"
#include "gtest/gtest.h"

namespace autoweld_pneumatic_guard
{

TEST(PneumaticProtocol, OpenFramesMatchObservedProtocol)
{
  const SerialFrame expected_request{0xA0, 0x01, 0x03, 0xA4};
  const SerialFrame expected_response{0xA0, 0x01, 0x01, 0xA2};

  EXPECT_EQ(request_frame(GuardCommand::kOpen), expected_request);
  EXPECT_EQ(expected_response_frame(GuardCommand::kOpen), expected_response);
  EXPECT_TRUE(response_matches(GuardCommand::kOpen, expected_response));
}

TEST(PneumaticProtocol, CloseFramesMatchObservedProtocol)
{
  const SerialFrame expected_request{0xA0, 0x01, 0x02, 0xA3};
  const SerialFrame expected_response{0xA0, 0x01, 0x00, 0xA1};

  EXPECT_EQ(request_frame(GuardCommand::kClose), expected_request);
  EXPECT_EQ(expected_response_frame(GuardCommand::kClose), expected_response);
  EXPECT_TRUE(response_matches(GuardCommand::kClose, expected_response));
}

TEST(PneumaticProtocol, RejectsResponseForOtherCommand)
{
  EXPECT_FALSE(
    response_matches(GuardCommand::kOpen, expected_response_frame(GuardCommand::kClose)));
  EXPECT_FALSE(
    response_matches(GuardCommand::kClose, expected_response_frame(GuardCommand::kOpen)));
}

TEST(PneumaticProtocol, FormatsFrameForLogs)
{
  const SerialFrame frame{0xA0, 0x01, 0x03, 0xA4};
  EXPECT_EQ(frame_to_hex(frame), "A0 01 03 A4");
}

}  // namespace autoweld_pneumatic_guard
