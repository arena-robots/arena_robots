/// Every inter planner's behavior tree loads with the node plugins its configuration names.

#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/utils/shared_library.h>
#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <iterator>
#include <regex>
#include <string>
#include <vector>

namespace
{

const std::filesystem::path kInterPlanners = INTER_PLANNERS_DIR;

std::string read(const std::filesystem::path & path)
{
  std::ifstream file(path);
  return {std::istreambuf_iterator<char>(file), {}};
}

std::vector<std::string> inter_planners()
{
  std::vector<std::string> names;
  for (const auto & entry : std::filesystem::directory_iterator(kInterPlanners)) {
    if (std::filesystem::exists(entry.path() / "interplanner_behavior.xml")) {
      names.push_back(entry.path().filename().string());
    }
  }
  return names;
}

}  // namespace

class BehaviorTree : public testing::TestWithParam<std::string>
{
};

TEST_P(BehaviorTree, loads)
{
  const std::string config = read(kInterPlanners / GetParam() / "interplanner_config.yaml");
  const std::regex plugin(R"(-\s+(nav2_\w+))");
  BT::BehaviorTreeFactory factory;
  for (std::sregex_iterator it(config.begin(), config.end(), plugin), end; it != end; ++it) {
    factory.registerFromPlugin(BT::SharedLibrary::getOSName((*it)[1]));
  }
  EXPECT_NO_THROW(factory.registerBehaviorTreeFromText(read(kInterPlanners / GetParam() / "interplanner_behavior.xml")));
}

INSTANTIATE_TEST_SUITE_P(
  InterPlanners, BehaviorTree, testing::ValuesIn(inter_planners()),
  [](const auto & info) {return info.param;});
