#include "common.hpp"
#include "mr2_arm_control/collision_checker.hpp"
struct Contact : testing::TestWithParam<int> {};
TEST_P(Contact, Sweep) {
  auto m = robot();
  CollisionChecker c(m);
  const int n = GetParam();
  Q q = initial();
  q[0] = .06 * (n % 5 - 2);
  q[5] = M_PI * (n % 5) / 8;
  Q end = q;
  switch (n / 5) {
  case 0:
    break;
  case 1:
    end[1] = 65 * M_PI / 180;
    end[3] = 25 * M_PI / 180;
    break;
  case 2:
    end[2] = M_PI;
    break;
  case 3: {
    // Back out of the first elbow fold clearance violation before penetration.
    double lo = q[2], hi = M_PI;
    for (int i = 0; i < 20; i++) {
      q[2] = (lo + hi) / 2;
      if (c.checkCollision(q).safe)
        lo = q[2];
      else
        hi = q[2];
    }
    q[2] = hi;
    end = q;
    end[2] -= .01;
    ASSERT_FALSE(c.checkCollision(q).safe);
    ASSERT_FALSE(c.checkMotion(end, q).safe);
    break;
  }
  case 4: {
    // Regression poses found by sampling the assembled rover. Include actual
    // chassis contacts as well as the rail, moving carriage and upper arm.
    struct PosePair {
      double joints[6];
      const char *a, *b;
    };
    static const PosePair examples[] = {
        {{-.03132, .77851, 2.4429, 1.46998, -.862675, .147643},
         "left_finger",
         "base_chassis"},
        {{-.113627, .880747, 2.94407, 1.0279, -.117793, 1.38332},
         "gripper_link",
         "arm_carriage"},
        {{-.020373, .0457941, 3.06294, -.376647, -1.49471, .669889},
         "gripper_link",
         "base_chassis"},
        {{.007627, -.660341, 3.12874, -.56459, -1.09028, 1.52912},
         "wrist_pitch_link",
         "link1"},
        {{.0863867, .671825, 3.02684, .196601, -.608257, 1.52928},
         "gripper_link",
         "arm_rail"}};
    const auto &example = examples[n % 5];
    const auto hit = c.checkCollision(Eigen::Map<const Q>(example.joints));
    ASSERT_FALSE(hit.safe);
    EXPECT_TRUE((hit.a == example.a && hit.b == example.b) ||
                (hit.b == example.a && hit.a == example.b))
        << hit.a << " " << hit.b;
    q[2] = M_PI;
    end = q;
    end[3] = M_PI / 2;
    break;
  }
  case 5:
    end[4] = -M_PI;
    end[5] = M_PI / 2;
    break;
  }
  const auto result = c.checkMotion(q, end);
  if (n / 5 == 2 || n / 5 == 4)
    EXPECT_FALSE(result.safe);
  else
    EXPECT_TRUE(result.safe) << result.a << " " << result.b;
}
INSTANTIATE_TEST_SUITE_P(Collision, Contact, testing::Range(0, 30));
