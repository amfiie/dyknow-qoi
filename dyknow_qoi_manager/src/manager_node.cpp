#include <rclcpp/rclcpp.hpp>
#include "dyknow_qoi_manager/configuration_manager_extended.hpp"


int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions opt;
  auto                manager_node = std::make_shared<dyknow::Node>("manager_node", opt);

  auto config_manager = std::make_shared<dyknow::ConfigurationManagerExtended>(manager_node);

  rclcpp::spin(manager_node);

  rclcpp::shutdown();
  return 0;
}
