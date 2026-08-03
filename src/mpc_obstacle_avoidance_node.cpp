#include "AvoidanceStateMachine.h"
#include "ParameterManager.h"
#include <rclcpp/rclcpp.hpp>
int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto nodeHandle = std::make_shared<rclcpp::Node>(
        "avoid_mpc", rclcpp::NodeOptions()
                         .allow_undeclared_parameters(true)
                         .automatically_declare_parameters_from_overrides(true));
    Param::GetInstance().init(nodeHandle);
    auto avoidanceNode = std::make_shared<AvoidanceStateMachine>(nodeHandle);
    rclcpp::spin(nodeHandle);
    rclcpp::shutdown();
    return 0;
}
