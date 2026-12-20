#include "position_buffer/buffer.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sstream>

int main(int argc, char** argv) {
  rclcpp::init(argc,argv);
  auto node = std::make_shared<rclcpp::Node>("position_receiver");
  positions::Buffer buffer(node->declare_parameter<bool>("blue",false),
                           node->declare_parameter<double>("max_age_sec",0.3));
  using Frame = positions::Frame;
  std::array<rclcpp::Subscription<Frame>::SharedPtr,positions::roles.size()> inputs;
  for (size_t i=0; i<inputs.size(); ++i) {
    inputs[i] = node->create_subscription<Frame>(positions::topic(positions::roles[i]),1,
        [&,i](Frame::ConstSharedPtr msg) {
          buffer.update(i,std::move(msg),node->now().seconds());
        });
  }
  auto timer = node->create_wall_timer(std::chrono::seconds(1),[&] {
    auto frames = buffer.snapshot(node->now().seconds());
    std::ostringstream line;
    for (size_t i=0; i<frames.size(); ++i) {
      line << positions::roles[i] << "=";
      if (!frames[i]) { line << "offline "; continue; }
      line << frames[i]->detections.size() << " ";
      for (const auto& d : frames[i]->detections) {
        if (d.results.empty()) continue;
        const auto& r = d.results.front();
        const auto& p = r.pose.pose.position;
        line << r.hypothesis.class_id << "(" << p.x << "," << p.y << "," << p.z << ") ";
      }
    }
    RCLCPP_INFO(node->get_logger(),"%s",line.str().c_str());
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
