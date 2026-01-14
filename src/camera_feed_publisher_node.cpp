#include "mjpeg_camera_feed_publisher.hpp"

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ROMUR::MjpegCameraFeedPublisher>());
    rclcpp::shutdown();
    return 0;
}