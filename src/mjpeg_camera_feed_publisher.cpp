#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"

#include <sys/ioctl.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <sys/mman.h>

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
    MjpegCameraFeedPublisher() : Node("mjpeg_camera_feed_publisher")
    {
        rcl_interfaces::msg::ParameterDescriptor desc;

        desc.description = "camera image width";
        this->declare_parameter<int>("width", 640, desc);
        desc.description = "camera image height";
        this->declare_parameter<int>("height", 480, desc);

        desc.description = "Camera device file";
        this->declare_parameter<std::string>("camera", "/dev/video2", desc);

        pPublisher_ = this->create_publisher<sensor_msgs::msg::CompressedImage>(
            "camera/image/compressed", 10);

        camera_fd_ = open(this->get_parameter("camera").as_string().c_str(), O_RDONLY);
        if (camera_fd_ < 0)
        {
            RCLCPP_ERROR(this->get_logger(), "Cannot open %s", this->get_parameter("camera"));
            return;
        }

        // camera setup
        v4l2_format format         = {0};
        format.type                = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        format.fmt.pix.width       = this->get_parameter("width").as_int();
        format.fmt.pix.height      = this->get_parameter("width").as_int();
        format.fmt.pix.pixelformat = V4L2_PIX_FMT_JPEG;
        format.fmt.pix.field       = V4L2_FIELD_NONE;
        if (ioctl(camera_fd_, VIDIOC_S_FMT, &format) < 0)
        {
            RCLCPP_ERROR(this->get_logger(), "VIDIOC_S_FMT failed");
            return;
        }

        v4l2_requestbuffers req_buff = {0};
        req_buff.count               = 4;  // should be enough
        req_buff.type                = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        req_buff.memory              = V4L2_MEMORY_MMAP;
        if (ioctl(camera_fd_, VIDIOC_REQBUFS, &req_buff) < 0)
        {
            RCLCPP_ERROR(this->get_logger(), "VIDIOC_REQBUFS failed");
            return;
        }

        buffers_.resize(req_buff.count);
        for (int i = 0; i < buffers_.size(); ++i)
        {
            v4l2_buffer buff = {0};
            buff.type        = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buff.memory      = V4L2_MEMORY_MMAP;
            buff.index       = i;

            if (ioctl(camera_fd_, VIDIOC_QUERYBUF, &buff) < 0)
            {
                RCLCPP_ERROR(this->get_logger(), "VIDIOC_QUERYBUF failed");
                return;
            }

            // mapping buffers
            buffers_[i].size  = buff.length;
            buffers_[i].start = mmap(
                NULL, buff.length, PROT_READ | PROT_WRITE, MAP_SHARED, camera_fd_, buff.m.offset);
            if (buffers_[i].start == MAP_FAILED)
            {
                RCLCPP_ERROR(this->get_logger(), "camera buffer[%d] mmap failed", i);
                return;
            }

            // start capturing
            if (ioctl(camera_fd_, VIDIOC_QBUF, &buff) < 0)
            {
                RCLCPP_ERROR(this->get_logger(), "VIDIOC_QBUF failed");
                return;
            }
        }
    };

    ~MjpegCameraFeedPublisher()
    {
        // stop capturing
        v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        while (ioctl(camera_fd_, VIDIOC_STREAMOFF, &type) < 0)
        {
            RCLCPP_ERROR(this->get_logger(), "VIDIOC_STREAMOFF failed retrying in 1s...");
            std::this_thread::sleep_for(std::chrono::seconds(1));
        }

        // unmaping buffers
        for (auto& buff : buffers_)
            if (buff.start)
                munmap(buff.start, buff.size);

        close(camera_fd_);
    };

  private:
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr pPublisher_;
    rclcpp::TimerBase::SharedPtr                                    pTimer_;
    int                                                             camera_fd_;
    std::vector<CameraBuffer_S>                                     buffers_;
};
}  // namespace ROMUR

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ROMUR::MjpegCameraFeedPublisher>());
    rclcpp::shutdown();

    return 0;
}