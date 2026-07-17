#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <rclcpp/rclcpp.hpp>

class MapStatusPublisher final : public rclcpp::Node {
 public:
  MapStatusPublisher() : Node("map_status_publisher") {
    publisher_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/mapping/status", 1);
    timer_ = create_wall_timer(std::chrono::seconds(1), [this] {
      diagnostic_msgs::msg::DiagnosticArray message; message.header.stamp = now();
      diagnostic_msgs::msg::DiagnosticStatus status; status.name = "vo_guided_mapping";
      status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      status.message = "status publisher alive; mapping is VO-guided, not full SLAM";
      message.status.push_back(status); publisher_->publish(message);
    });
  }
 private:
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc, char** argv) { rclcpp::init(argc, argv); rclcpp::spin(std::make_shared<MapStatusPublisher>()); rclcpp::shutdown(); }
