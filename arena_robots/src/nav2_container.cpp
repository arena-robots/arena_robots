/// Component container with one executor thread per component that keeps every plugin library loaded until the process ends, and stops those threads before the components clean up.

#include <csignal>
#include <future>
#include <memory>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/component_manager_isolated.hpp"

extern "C" int dlclose(void * /*handle*/) noexcept
{
  return 0;
}

class ComponentContainer : public rclcpp_components::ComponentManagerIsolated<>
{
public:
  using rclcpp_components::ComponentManagerIsolated<>::ComponentManagerIsolated;

  /// Joins the executor thread of every component.
  void stop_components()
  {
    for (const auto & node : node_wrappers_) {
      remove_node_from_executor(node.first);
    }
  }
};

int main(int argc, char * argv[])
{
  sigset_t signals;
  sigemptyset(&signals);
  sigaddset(&signals, SIGINT);
  sigaddset(&signals, SIGTERM);
  pthread_sigmask(SIG_BLOCK, &signals, nullptr);

  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  auto manager = std::make_shared<ComponentContainer>(executor);
  executor->add_node(manager);

  std::promise<void> signalled;
  std::thread signal_thread([&]() {
      int signal = 0;
      sigwait(&signals, &signal);
      signalled.set_value();
      executor->cancel();
    });
  executor->spin_until_future_complete(signalled.get_future());
  signal_thread.join();

  executor->remove_node(manager);
  manager->stop_components();
  rclcpp::shutdown();
  manager.reset();
}
