// Wire examples use the Device's CAN frame layout, independent of the emulator codec.
#include <gtest/gtest.h>
#include "firmware.hpp"

using namespace mr2_rover_gazebo;
namespace {
can_frame packet(canid_t id, std::initializer_list<uint8_t> bytes = {}) {
  can_frame f{};
  f.can_id = id;
  f.can_dlc = bytes.size();
  std::copy(bytes.begin(), bytes.end(), f.data);
  return f;
}

struct Gim : testing::Test {
  Firmware motor{3, true};
  Gim() {
    motor.zero = -M_PI / 2;
    motor.counts = 16384;
    motor.reduction = 2;
  }
  auto send(std::initializer_list<uint8_t> bytes) { return motor.exchange(packet(0x103, bytes)); }
};
TEST_F(Gim, ColdDisable) {
  auto f = send({0xcf}).value();
  EXPECT_EQ(f.can_id, 3u);
  EXPECT_EQ(f.can_dlc, 8);
  EXPECT_EQ(f.data[6], 0);
  EXPECT_EQ(f.data[7], 0);
}
TEST_F(Gim, ZeroOffset) {
  auto f = send({0xa3}).value();
  EXPECT_EQ(f.can_dlc, 7);
  EXPECT_EQ(f.data[4], 0xf0);
  EXPECT_EQ(f.data[6], 255);
}
TEST_F(Gim, SignedVelocity) {
  motor.velocity = -M_PI;
  auto f = send({0xa2}).value();
  EXPECT_EQ(f.data[1], 0x90);
  EXPECT_EQ(f.data[2], 0xe8);
  EXPECT_EQ(f.data[4], 255);
}
TEST_F(Gim, SeparateProfiles) {
  send({0xd0, 0xb8, 11, 0, 0});
  send({0xd1, 100, 0, 0, 0});
  EXPECT_EQ(send({0xd0}).value().data[2], 11);
  EXPECT_EQ(send({0xd1}).value().data[1], 100);
  EXPECT_NEAR(motor.model.accel, M_PI, 1e-8);
}
TEST_F(Gim, InvalidProfile) { EXPECT_FALSE(send({0xd1, 0, 0, 0, 0})); }
TEST_F(Gim, Absolute) {
  send({0xda, 0, 0, 0, 0, 0});
  EXPECT_NEAR(motor.target, M_PI / 2, 1e-8);
  EXPECT_EQ(send({0xae}).value().data[6], 6);
}
TEST_F(Gim, ActualPositionAck) {
  auto f = send({0xda, 0, 0, 0, 0, 0}).value();
  EXPECT_EQ(f.data[4], 0xf0);
}
TEST_F(Gim, DisableAfterMotion) {
  send({0xda, 0, 0, 0, 0, 0});
  send({0xcf});
  EXPECT_FALSE(motor.enabled);
}
TEST_F(Gim, RelativeRejected) { EXPECT_FALSE(send({0xda, 1, 0, 0, 0, 0})); }
TEST_F(Gim, TruncatedTarget) { EXPECT_FALSE(send({0xda, 0, 0, 0, 0})); }
TEST_F(Gim, WrongMotor) { EXPECT_FALSE(motor.exchange(packet(0x101, {0xcf}))); }
TEST_F(Gim, RemoteFrame) { EXPECT_FALSE(motor.exchange(packet(CAN_RTR_FLAG | 0x103, {0xae}))); }
TEST_F(Gim, UnknownOpcode) { EXPECT_FALSE(send({0xaa})); }

struct Rs : testing::Test {
  Firmware motor{7, false};
  Rs() {
    motor.direction = -1;
    motor.velocity_range = 50;
    motor.torque_range = 36;
    motor.position_range = 12.57;
    motor.period = 8 * M_PI;
  }
  auto send(unsigned type, std::initializer_list<uint8_t> bytes = {}) {
    auto f = packet(CAN_EFF_FLAG | (type << 24) | 0xfd07, bytes);
    f.can_dlc = 8;
    return motor.exchange(f);
  }
  void mode() { send(18, {5, 0x70, 0, 0, 2}); }
};
TEST_F(Rs, StopFeedback) {
  auto f = send(4).value();
  EXPECT_EQ(f.can_id, 0x820007fdu);
  EXPECT_EQ(f.can_dlc, 8);
}
TEST_F(Rs, ModeReadback) {
  mode();
  auto f = send(17, {5, 0x70}).value();
  EXPECT_EQ(f.can_id, 0x910007fdu);
  EXPECT_EQ(f.data[4], 2);
}
TEST_F(Rs, EnableWithoutMode) {
  send(3);
  EXPECT_FALSE(motor.enabled);
}
TEST_F(Rs, ArmAtRest) {
  mode();
  send(18, {10, 0x70});
  EXPECT_EQ(send(3).value().can_id, 0x828007fdu);
}
TEST_F(Rs, MirroredWheel) {
  mode();
  send(3);
  send(18, {10, 0x70, 0, 0, 0, 0, 0x80, 0xbf});
  EXPECT_DOUBLE_EQ(motor.target, 1);
}
TEST_F(Rs, StopClearsCommand) {
  mode();
  send(3);
  send(18, {10, 0x70, 0, 0, 0, 0, 0x80, 0xbf});
  send(4);
  EXPECT_FALSE(motor.enabled);
  EXPECT_EQ(motor.target, 0);
}
TEST_F(Rs, BadFloat) {
  mode();
  send(3);
  EXPECT_FALSE(send(18, {10, 0x70, 0, 0, 0, 0, 0xc0, 0x7f}));
  EXPECT_EQ(motor.target, 0);
}
TEST_F(Rs, OutOfRange) {
  mode();
  send(3);
  EXPECT_FALSE(send(18, {10, 0x70, 0, 0, 0, 0, 0x80, 0x42}));
}
TEST_F(Rs, WrongHost) {
  auto f = packet(0x8400fe07);
  f.can_dlc = 8;
  EXPECT_FALSE(motor.exchange(f));
}
TEST_F(Rs, WrongLength) { EXPECT_FALSE(motor.exchange(packet(0x8400fd07, {0}))); }
TEST_F(Rs, UnknownRegister) { EXPECT_FALSE(send(17, {0xff, 0xff})); }
TEST_F(Rs, ReservedBits) { EXPECT_FALSE(send(18, {5, 0x70, 1, 0, 2})); }
TEST_F(Rs, EncoderWrap) {
  motor.position = 8 * M_PI - 0.01;
  auto f = send(4).value();
  EXPECT_EQ(f.data[0], 128);
  EXPECT_LT(f.data[1], 40);
}
TEST_F(Rs, VelocitySaturation) {
  motor.velocity = 64;
  auto f = send(4).value();
  EXPECT_EQ(f.data[2], 0);
  EXPECT_EQ(f.data[3], 0);
}
TEST_F(Rs, TorqueSign) {
  motor.model.torque = -18;
  auto f = send(4).value();
  EXPECT_EQ(f.data[4], 0xbf);
  EXPECT_EQ(f.data[5], 0xff);
}
TEST_F(Rs, Temperature) {
  auto f = send(4).value();
  EXPECT_EQ(f.data[6], 0);
  EXPECT_EQ(f.data[7], 250);
}
TEST_F(Rs, LostCommand) {
  mode();
  send(3);
  send(18, {10, 0x70, 0, 0, 0, 0, 0x80, 0xbf});
  motor.step(0.51);
  EXPECT_EQ(motor.target, 0);
}
} // namespace
