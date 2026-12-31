#include "common.hpp"

struct Model : testing::TestWithParam<int> {};
TEST_P(Model, Axis) {
  const int i = GetParam() % 6;
  const auto m = robot();
  const double lo[] = {-.12, -M_PI / 4, M_PI / 4, -M_PI / 2, -M_PI, 0};
  const double hi[] = {.12, 70 * M_PI / 180, M_PI, M_PI / 2, 0, M_PI / 2};
  switch (GetParam() / 6) {
  case 0:
    EXPECT_NEAR(m.low[i], lo[i], 1e-9);
    break;
  case 1:
    EXPECT_NEAR(m.high[i], hi[i], 1e-9);
    break;
  case 2:
    EXPECT_NEAR(m.speed[i], i == 0 ? .10 : (i == 5 ? 1 : .4), 1e-10);
    break;
  case 3: {
    auto yaml = readFile(MODEL_CONFIG);
    yaml.replace(yaml.find("J" + std::to_string(i + 1) + ":"), 2, "missing");
    EXPECT_THROW(ArmModel::load(readFile(MODEL_XML), yaml), std::exception);
    break;
  }
  case 4: {
    auto xml = readFile(MODEL_XML);
    const std::string name = "name=\"J" + std::to_string(i + 1) + "\"";
    xml.replace(xml.find(name), name.size(), "name=\"missing\"");
    EXPECT_THROW(ArmModel::load(xml, readFile(MODEL_CONFIG)), std::exception);
    break;
  }
  }
}
INSTANTIATE_TEST_SUITE_P(Description, Model, testing::Range(0, 30));
