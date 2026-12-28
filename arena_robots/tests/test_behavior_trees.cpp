/// Every inter planner's behavior tree loads with the node plugins bt_navigator registers.

#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/utils/shared_library.h>
#include <gtest/gtest.h>
#include <nav2_behavior_tree/plugins_list.hpp>

#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>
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
  BT::BehaviorTreeFactory factory;
  std::istringstream plugins(nav2::details::BT_BUILTIN_PLUGINS);
  for (std::string plugin; std::getline(plugins, plugin, ';'); ) {
    factory.registerFromPlugin(BT::SharedLibrary::getOSName(plugin));
  }
  EXPECT_NO_THROW(factory.registerBehaviorTreeFromText(read(kInterPlanners / GetParam() / "interplanner_behavior.xml")));
}

INSTANTIATE_TEST_SUITE_P(
  InterPlanners, BehaviorTree, testing::ValuesIn(inter_planners()),
  [](const auto & info) {return info.param;});
