#include "mr2_arm_control/kinematics.hpp"
#include "common.hpp"
#include <chrono>
#include <random>
struct Chain : testing::TestWithParam<int> {};
TEST_P(Chain, Geometry) {
  const ArmModel m = robot();
  Kinematics k(m);
  Q q = initial();
  int n = GetParam();
  if (n < 24) {
    q[0] = .12 * (n % 3 - 1);
    q[1] = (n / 3 % 2) ? m.high[1] : m.low[1];
    q[2] = (n / 6 % 2) ? m.high[2] : m.low[2];
    q[3] = (n / 12) ? m.high[3] : m.low[3];
    q[4] = -n * M_PI / 23;
    q[5] = n * M_PI / 46;
    auto x = k.forward(q);
    auto r = k.inverse(x, q);
    ASSERT_TRUE(r);
    EXPECT_LT((*r - q).norm(), 1e-9);
    EXPECT_LT((k.linkTransforms(q).at("tool0").translation() - x.xyz).norm(),
              1e-10);
  } else if (n == 24) {
    q[1] = 65 * M_PI / 180;
    q[3] = 25 * M_PI / 180;
    EXPECT_NEAR(k.forward(q).xyz.z() + .453, .00286428, 1e-7);
  } else if (n == 25) {
    EXPECT_NEAR(k.forward(q).xyz.y(), -.0012809, 1e-10);
  } else {
    auto x = k.forward(q);
    if (n == 26)
      x.xyz.x() = 3;
    if (n == 27)
      x.xyz.y() = .3;
    if (n == 28)
      x.roll = NAN;
    if (n == 29)
      x.xyz.z() = INFINITY;
    EXPECT_FALSE(k.inverse(x, q));
  }
}
INSTANTIATE_TEST_SUITE_P(Geometry, Chain, testing::Range(0, 30));
TEST(Stress, RoundTrip100k) {
  const auto m = robot();
  Kinematics k(m);
  std::mt19937 rng(2027);
  std::uniform_real_distribution<> sample;
  double max_pos = 0, max_rad = 0;
  const auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < 100000; i++) {
    Q q;
    for (int j = 0; j < 6; j++)
      q[j] = m.low[j] + sample(rng) * (m.high[j] - m.low[j]);
    auto x = k.forward(q);
    auto result = k.inverse(x, initial());
    ASSERT_TRUE(result);
    max_pos = std::max(max_pos, std::abs(q[0] - (*result)[0]));
    max_rad =
        std::max(max_rad, (q - *result).segment<4>(1).cwiseAbs().maxCoeff());
    if (i % 100 == 0)
      EXPECT_LT(
          (k.linkTransforms(*result).at("tool0").translation() - x.xyz).norm(),
          1e-5);
  }
  std::cout << "Round trips: "
            << std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                             start)
                   .count()
            << " s; max error m/rad " << max_pos << " " << max_rad << std::endl;
  EXPECT_LT(max_pos, 1e-5);
  EXPECT_LT(max_rad, 1e-4);
}
