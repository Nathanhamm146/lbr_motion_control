#include <ik_solver.hpp>

int main( int argc, char** argv ){

  rclcpp::init( argc, argv );
  rclcpp::spin( std::make_shared<IKSolver>("ik_solver") );
  rclcpp::shutdown();
  
  return 0;
  
}