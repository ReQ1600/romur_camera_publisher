#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"

class MjpegCameraFeedPublisher : public rclcpp::Node
{
    MjpegCameraFeedPublisher() : Node("mjpeg_camera_feed_publisher") {};
    ~MjpegCameraFeedPublisher() {};
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MjpegCameraFeedPublisher>());
    rclcpp::shutdown();

    return 0;
}