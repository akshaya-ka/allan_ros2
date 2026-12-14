#include <iostream>
#include "rclcpp/rclcpp.hpp"
#include "allan_ros2/allan_node.hpp"

int main(int argc, char * argv[]){
	rclcpp::init(argc,argv);
	// The node does all its work in the constructor; exit when it is done instead of spinning.
	const bool finished = std::make_shared<allan_ros::AllanNode>()->finished();
	rclcpp::shutdown();
	return finished ? 0 : 1;
}
