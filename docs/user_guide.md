# User Guide

## Create Custom Dyknow Package

### Create Package
Create the ROS 2 package
```bash
ros2 pkg create my_custom_pkg --build-type ament_cmake --dependencies dyknow_qoi_interfaces dyknow_qoi_manager dyknow_qoi_monitor
```

Create the required folders
```
cd my_custom_pkg && mkdir launch msg
```

### Create Custom CU

include/my_custom_pkg/my_custom_cu.hpp
```hpp
#pragma once

#include <rclcpp/rclcpp.hpp>
#include <dyknow_node/node.hpp>


namespace my_custom_pkg {

class MyCustomCU 
{
public:
    MyCustomCU(const rclcpp::NodeOptions & options);
    rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface() const;

private:
    std::shared_ptr<dyknow::Node> node;

    // Example Fields
    void timerCallback();
    void subCallback();
    dyknow::Publisher pub_;
    dyknow::Subsriber sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    // Custom Fields
};

} // namespace my_custom_pkg

```

src/my_custom_cu.cpp
```cpp
#include "my_custom_pkg/my_custom_cu.hpp"
#include <rclcpp_components/register_node_macro.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include "my_custom_interfaces/msg/my_custom_msg1.hpp"
#include "my_custom_interfaces/msg/my_custom_msg2.hpp"


namespace dyknow_qoi_experiment {

MyCustomCU::MyCustomCU(const rclcpp::NodeOptions & options)
: node(std::make_shared<dyknow::Node>("my_custom_cu", options))
{
    pub_ = node->create_publisher<
        my_custom_interfaces::msg::MyCustomMsg1>(1000);

    sub_ = node->create_subscription<
        my_custom_interfaces::msg::MyCustomMsg2>(
            1000, &MyCustomCU::subCallback, this);
    
    timer_ = node->create_wall_timer(
        66ms, std::bind(&MyCustomCU::timerCallback, this));
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr MyCustomCU::get_node_base_interface() const
{
  return node->get_node_base_interface();
}

void MyCustomCU::timerCallback()
{
    ...
}

void MyCustomCU::subCallback()
{
    ...
}

} // namespace my_custom_pkg

RCLCPP_COMPONENTS_REGISTER_NODE(my_custom_pkg::MyCustomCU)

```


### Create Custom Extractor

src/my_custom_extractor
```cpp
#pragma once

#include "dyknow_qoi_monitor/quality_extractor.hpp"
#include "my_custom_interfaces/msg/my_custom_msg.hpp" 

namespace my_custom_pkg
{
class MyCustomExtractor : public dyknow::QualityExtractor<my_custom_interfaces::msg::MyCustomMsg>
{
public:
  double extract_accuracy(const my_custom_interfaces::msg::MyCustomMsg & msg) override
  {

    ...

    return std::clamp(acc, 0.0, 1.0);
  }

  double accuracy_stddev(const my_custom_interfaces::msg::MyCustomMsg & msg) override
  {
    
    ...

    return std::max(stddev, 0.02);
  }
};
}  // namespace my_custom_pkg
```

plugins.xml
```xml
<library path="my_custom_pkg">
  <class type="MyCustomExtractorBridge"
         base_class_type="dyknow::ExtractorPluginBase">
    <description>
        Extracts ...
    </description>
  </class>
</library>
```
