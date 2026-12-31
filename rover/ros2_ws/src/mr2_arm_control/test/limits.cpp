#include "common.hpp"
#include "mr2_arm_control/joint_limits.hpp"
struct Limits : testing::TestWithParam<int> {};
TEST_P(Limits, Bound) {
  auto m = robot();
  JointLimits limits(m);
  int i = GetParam() % 6;
  Q q = (m.low + m.high) * .5, v = Q::Zero(), prev = Q::Zero();
  switch (GetParam() / 6) {
  case 0:
    q[i] = m.high[i] + 1e-4;
    EXPECT_FALSE(limits.valid(q));
    break;
  case 1:
    q[i] = m.low[i] - 1e-4;
    EXPECT_FALSE(limits.valid(q));
    break;
  case 2:
    v[i] = 50;
    EXPECT_NEAR(limits.limit(q, prev, v, .01, false)[i], m.accel[i] * .01,
                1e-10);
    break;
  case 3:
    v[i] = -1;
    prev[i] = -m.speed[i];
    EXPECT_NEAR(limits.limit(q, prev, v, .01, false)[i], -m.speed[i], 1e-9);
    break;
  case 4:
    v = m.speed * .5;
    v[i] = 2 * m.speed[i];
    prev = v * (i == 5 ? 1. : .5);
    prev[5] = std::min(v[5], m.speed[5]);
    auto next = limits.limit(q, prev, v, .01, true);
    for (int j = 0; j < 5; j++)
      EXPECT_NEAR(next[j], v[j] * (i == 5 ? 1 : .5), 1e-9);
    EXPECT_NEAR(next[5], std::min(v[5], m.speed[5]), 1e-9);
  }
}
INSTANTIATE_TEST_SUITE_P(Constraints, Limits, testing::Range(0, 30));
