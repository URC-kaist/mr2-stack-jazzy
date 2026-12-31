#include "arm_firmware.hpp"
#include <gtest/gtest.h>

using namespace mr2_rover_gazebo;
namespace {
can_frame ak(unsigned id, int32_t position) {
  can_frame in{};
  in.can_id = CAN_EFF_FLAG | (0x400 + id);
  in.can_dlc = 4;
  for (int i = 0; i < 4; ++i)
    in.data[i] = uint32_t(position) >> (24 - 8 * i);
  return in;
}
can_frame grip(unsigned base, int position, int dlc) {
  can_frame in{};
  in.can_id = base + 9;
  in.can_dlc = dlc;
  for (int i = 0; i < 4; ++i)
    in.data[i] = uint32_t(position) >> (8 * i);
  return in;
}
class Arm : public ::testing::Test {
protected:
  ArmFirmware fw;
  Angles q = home;
};
TEST_F(Arm, BootHold) { EXPECT_EQ(fw.target(q), home); }
TEST_F(Arm, UnknownMotor) { EXPECT_FALSE(fw.receive(ak(107, 1))); }
TEST_F(Arm, ShortFrame) {
  auto f = ak(101, 1);
  f.can_dlc = 3;
  EXPECT_FALSE(fw.receive(f));
}
TEST_F(Arm, LongFrame) {
  auto f = ak(101, 1);
  f.can_dlc = 8;
  EXPECT_FALSE(fw.receive(f));
}
TEST_F(Arm, WrongIdentifier) {
  auto f = ak(101, 1);
  f.can_id &= CAN_SFF_MASK;
  EXPECT_FALSE(fw.receive(f));
}
TEST_F(Arm, RemoteRequest) {
  auto f = ak(101, 1);
  f.can_id |= CAN_RTR_FLAG;
  EXPECT_FALSE(fw.receive(f));
}
TEST_F(Arm, ErrorFrame) {
  auto f = ak(101, 1);
  f.can_id |= CAN_ERR_FLAG;
  EXPECT_FALSE(fw.receive(f));
}
TEST_F(Arm, NegativeRatio) {
  fw.receive(ak(101, -900000));
  EXPECT_NEAR(fw.target(q)[0], M_PI / 4, 1e-6);
}
TEST_F(Arm, Shoulder) {
  fw.receive(ak(102, -5000000));
  fw.receive(ak(103, 5000000));
  EXPECT_NEAR(fw.target(q)[1], M_PI / 18, 1e-6);
}
TEST_F(Arm, ElbowCoupled) {
  fw.receive(ak(102, -5000000));
  fw.receive(ak(103, 0));
  EXPECT_NEAR(fw.target(q)[2], home[2] - M_PI / 18, 1e-6);
}
TEST_F(Arm, WristYaw) {
  fw.receive(ak(104, 900000));
  EXPECT_NEAR(fw.target(q)[3], M_PI / 2, 1e-6);
}
TEST_F(Arm, WristPitch) {
  fw.receive(ak(105, 900000));
  EXPECT_NEAR(fw.target(q)[4], home[4] - M_PI / 2, 1e-6);
}
TEST_F(Arm, WristRoll) {
  fw.receive(ak(106, 900000));
  EXPECT_NEAR(fw.target(q)[5], -M_PI / 2, 1e-6);
}
TEST_F(Arm, Stale) {
  fw.receive(ak(101, -900000));
  fw.tick(.6);
  q[0] = .1;
  EXPECT_EQ(fw.target(q)[0], .1);
}
TEST_F(Arm, GripDefaultsOff) { EXPECT_FALSE(fw.armed); }
TEST_F(Arm, GripWrongId) { EXPECT_FALSE(fw.receive(grip(0x231, 1, 1))); }
TEST_F(Arm, GripBadPower) { EXPECT_FALSE(fw.receive(grip(0x230, 2, 1))); }
TEST_F(Arm, GripShort) { EXPECT_FALSE(fw.receive(grip(0x200, 1, 3))); }
TEST_F(Arm, GripDisabledHold) {
  fw.receive(grip(0x200, 30000, 4));
  EXPECT_DOUBLE_EQ(fw.target(q)[6], 0);
}
TEST_F(Arm, GripAngle) {
  fw.receive(grip(0x230, 1, 1));
  fw.receive(grip(0x200, 30000, 4));
  EXPECT_NEAR(fw.target(q)[6], M_PI / 6, 1e-6);
}
TEST_F(Arm, GripDisable) {
  fw.receive(grip(0x230, 1, 1));
  fw.receive(grip(0x230, 0, 1));
  EXPECT_FALSE(fw.armed);
}
TEST_F(Arm, Config) {
  auto f = fw.config();
  EXPECT_EQ(f.can_id, 0x439U);
  EXPECT_EQ(f.data[4], 3);
}
TEST_F(Arm, Diagnostic) {
  fw.receive(grip(0x230, 1, 1));
  auto f = fw.diagnostic();
  EXPECT_EQ(f.data[0], 0xfb);
  EXPECT_EQ(f.data[7], 2);
}
TEST_F(Arm, FeedbackAddress) {
  auto f = fw.feedback(0, q, {});
  EXPECT_EQ(f.can_id, 0x2965U | CAN_EFF_FLAG);
  EXPECT_EQ(f.can_dlc, 8);
}
TEST_F(Arm, EncoderScaling) {
  q[0] = M_PI / 4;
  auto f = fw.feedback(0, q, {});
  EXPECT_EQ(f.data[0], 0xfc);
  EXPECT_EQ(f.data[1], 0x7c);
}
TEST_F(Arm, EncoderCoupled) {
  q[1] = M_PI / 180;
  auto f = fw.feedback(2, q, {});
  EXPECT_EQ(f.data[0] * 256 + f.data[1], 500);
}
TEST_F(Arm, GripFeedback) {
  q[6] = M_PI / 6;
  auto f = fw.feedback(6, q, {});
  EXPECT_EQ(f.can_id, 0x409U);
  EXPECT_EQ(f.data[0], 0x30);
  EXPECT_EQ(f.data[1], 0x75);
}
TEST_F(Arm, VelocityCap) { EXPECT_LE(armSpeed(0, 10, 0), 1.); }
TEST_F(Arm, InvalidTarget) { EXPECT_EQ(armSpeed(0, NAN, 0), 0); }
TEST_F(Arm, AtLimit) { EXPECT_EQ(armSpeed(2, 1, 0), 0); }
} // namespace
