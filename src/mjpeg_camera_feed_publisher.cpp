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
        this->declare_parameter<std::string>("camera", "/dev/video0", desc);

        pPublisher_ = this->create_publisher<sensor_msgs::msg::CompressedImage>(
            "camera/image/compressed", 10);

        camera_fd_ = open(this->get_parameter("camera").as_string().c_str(), O_RDWR);
        while (camera_fd_ < 0 && rclcpp::ok())
        {
            RCLCPP_ERROR(this->get_logger(),
                         "Cannot open %s. Retrying in 1s",
                         this->get_parameter("camera").as_string().c_str());

            std::this_thread::sleep_for(std::chrono::seconds(1));
            camera_fd_ = open(this->get_parameter("camera").as_string().c_str(), O_RDWR);
        }

        RCLCPP_INFO(this->get_logger(), "Camera connection succesfully established.");

        // camera setup
        v4l2_format format         = {};
        format.type                = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        format.fmt.pix.width       = this->get_parameter("width").as_int();
        format.fmt.pix.height      = this->get_parameter("height").as_int();
        format.fmt.pix.pixelformat = V4L2_PIX_FMT_JPEG;
        format.fmt.pix.field       = V4L2_FIELD_NONE;
        if (ioctl(camera_fd_, VIDIOC_S_FMT, &format) < 0)
        {
            RCLCPP_ERROR(this->get_logger(), "VIDIOC_S_FMT failed");
            return;
        }

        v4l2_requestbuffers req_buff = {};
        req_buff.count               = 4;  // should be enough
        req_buff.type                = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        req_buff.memory              = V4L2_MEMORY_MMAP;
        if (ioctl(camera_fd_, VIDIOC_REQBUFS, &req_buff) < 0)
        {
            RCLCPP_ERROR(this->get_logger(), "VIDIOC_REQBUFS failed");
            return;
        }

        buffers_.resize(req_buff.count);
        for (size_t i = 0; i < buffers_.size(); ++i)
        {
            v4l2_buffer buff = {};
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
                RCLCPP_ERROR(this->get_logger(), "camera buffer[%ld] mmap failed", i);
                return;
            }

            // start capturing
            if (ioctl(camera_fd_, VIDIOC_QBUF, &buff) < 0)
            {
                RCLCPP_ERROR(this->get_logger(), "VIDIOC_QBUF failed");
                return;
            }
        }

        v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (ioctl(camera_fd_, VIDIOC_STREAMON, &type) < 0)
            RCLCPP_ERROR(this->get_logger(), "VIDIOC_STREAMON failed");

        rcl_interfaces::msg::IntegerRange range;
        range.from_value = 0;
        range.to_value   = 1000;
        desc.integer_range.push_back(range);
        desc.description = "Desired framerate";

        this->declare_parameter<int>("fps", 30, desc);

        pTimer_ = this->create_wall_timer(
            std::chrono::milliseconds(1000 / this->get_parameter("fps").as_int()),
            std::bind(&MjpegCameraFeedPublisher::publishFrame, this));
    };

    ~MjpegCameraFeedPublisher()
    {
        // stop capturing
        v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (ioctl(camera_fd_, VIDIOC_STREAMOFF, &type) < 0)
            RCLCPP_ERROR(this->get_logger(), "VIDIOC_STREAMOFF failed");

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

    void publishFrame()
    {
        // getting camera buffer
        v4l2_buffer buff = {};
        buff.type        = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buff.memory      = V4L2_MEMORY_MMAP;

        if (ioctl(camera_fd_, VIDIOC_DQBUF, &buff) < 0)
        {
            RCLCPP_WARN(this->get_logger(), "VIDIOC_DQBUF failed");
            return;
        }

        auto msg         = sensor_msgs::msg::CompressedImage();
        msg.header.stamp = this->get_clock()->now();
        msg.format       = "jpeg";
        uint8_t* p_start = static_cast<uint8_t*>(buffers_[buff.index].start);
        msg.data.assign(p_start, p_start + buff.bytesused);

        pPublisher_->publish(msg);

        if (ioctl(camera_fd_, VIDIOC_QBUF, &buff) < 0)
            RCLCPP_WARN(this->get_logger(), "VIDIOC_QBUF failed");
    }
};
}  // namespace ROMUR

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ROMUR::MjpegCameraFeedPublisher>());
    rclcpp::shutdown();
    return 0;
}