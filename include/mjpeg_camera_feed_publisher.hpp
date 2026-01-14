#pragma once
#include <rclcpp/rclcpp.hpp>
#include "sensor_msgs/msg/compressed_image.hpp"
#include <vector>

namespace ROMUR
{
struct CameraBuffer_S
{
    void*  start;
    size_t size;
};

class MjpegCameraFeedPublisher : public rclcpp::Node
{
  public:
    MjpegCameraFeedPublisher();
    ~MjpegCameraFeedPublisher();

  private:
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr pPublisher_;
    rclcpp::TimerBase::SharedPtr                                    pTimer_;
    int                                                             camera_fd_;
    std::vector<CameraBuffer_S>                                     buffers_;

    void publishFrame();
};
}  // namespace ROMUR