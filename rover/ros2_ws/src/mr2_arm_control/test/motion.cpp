#include "common.hpp"
#include "mr2_arm_control/motion_controller.hpp"
struct Control : testing::TestWithParam<int> {};
TEST_P(Control, Manual) {
  auto m = robot();
  MotionController ctl(m);
  int n = GetParam(), i = n % 6;
  Q q = (m.low + m.high) * .5;
  q[2] = M_PI / 2;
  Command cmd;
  cmd.mode = Mode::Joint;
  cmd.rate[i] = (n < 6 ? .1 : -.1);
  if (n < 12) {
    auto r = ctl.update(q, cmd, .01);
    ASSERT_GT((r.goal[i] - q[i]) * cmd.rate[i], 0) << r.status;
    r.goal[i] = q[i];
    EXPECT_TRUE(r.goal.isApprox(q));
    Q ahead = q;
    ahead[i] += std::copysign(.051 * m.speed[i], cmd.rate[i]);
    auto stopped = ctl.update(q, cmd, .01, {}, &ahead);
    EXPECT_EQ(stopped.status, "Tracking error");
    EXPECT_TRUE(stopped.goal.isApprox(q));
  } else if (n < 18) {
    cmd.mode = Mode::Cartesian;
    auto r = ctl.update(q, cmd, .01);
    ASSERT_EQ(r.status, "Moving");
    auto a = Kinematics(m).forward(q);
    auto b = Kinematics(m).forward(r.goal);
    if (i < 3)
      EXPECT_LT(b.xyz[i], a.xyz[i]);
    if (i == 3)
      EXPECT_LT(b.pitch, a.pitch);
    if (i == 4)
      EXPECT_LT(b.roll, a.roll);
    if (i == 5)
      EXPECT_LT(r.goal[5], q[5]);
  } else if (n < 24) {
    cmd.rate[i] = NAN;
    EXPECT_EQ(ctl.update(q, cmd, .01).status, "Invalid");
  } else {
    ctl.update(q, cmd, .01);
    switch (i) {
    case 0:
      cmd.mode = Mode::Stop;
      break;
    case 1:
      cmd.rate.setZero();
      break;
    case 2:
      cmd.mode = Mode::Cartesian;
      break;
    case 3:
      cmd.mode = Mode::Cartesian;
      cmd.rate[0] = INFINITY;
      break;
    case 4:
      EXPECT_EQ(ctl.update(q, cmd, 0).status, "Invalid");
      return;
    case 5:
      EXPECT_EQ(ctl.update(q, cmd, .2).status, "Invalid");
      return;
    }
    EXPECT_TRUE(ctl.update(q, cmd, .01).goal.isApprox(q));
  }
}
INSTANTIATE_TEST_SUITE_P(Controller, Control, testing::Range(0, 30));
