/**
 * USB Camera with Flip Node
 * 合并 usb_cam 和 image_flip 功能为一个节点
 * 直接从摄像头读取并发布翻转后的图像和压缩图像
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <opencv2/videoio.hpp>

class UsbCamFlipNode : public rclcpp::Node
{
public:
    UsbCamFlipNode() : Node("usb_cam_flip_node")
    {
        // 声明参数
        this->declare_parameter<std::string>("video_device", "/dev/video0");
        this->declare_parameter<int>("image_width", 1280);
        this->declare_parameter<int>("image_height", 720);
        this->declare_parameter<double>("framerate", 10.0);
        this->declare_parameter<std::string>("pixel_format", "mjpeg");
        this->declare_parameter<int>("io_method", 1); // 1=mmap, 2=read, 3=userptr
        this->declare_parameter<std::string>("camera_frame_id", "camera");
        this->declare_parameter<std::string>("camera_name", "usb_cam");
        this->declare_parameter<std::string>("output", "screen");
        
        // 输出话题
        this->declare_parameter<std::string>("image_topic", "/camera/image_color");
        
        // 获取参数
        video_device_ = this->get_parameter("video_device").as_string();
        image_width_ = this->get_parameter("image_width").as_int();
        image_height_ = this->get_parameter("image_height").as_int();
        framerate_ = this->get_parameter("framerate").as_double();
        pixel_format_ = this->get_parameter("pixel_format").as_string();
        camera_frame_id_ = this->get_parameter("camera_frame_id").as_string();
        output_mode_ = this->get_parameter("output").as_string();
        
        std::string image_topic = this->get_parameter("image_topic").as_string();
        std::string compressed_topic = image_topic + "/compressed";
        
        // 打开摄像头
        RCLCPP_INFO(this->get_logger(), "Opening camera: %s", video_device_.c_str());
        cap_.open(video_device_, cv::CAP_V4L2);
        
        if (!cap_.isOpened()) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open camera: %s", video_device_.c_str());
            rclcpp::shutdown();
            return;
        }
        
        // 设置摄像头参数
        if (pixel_format_ == "mjpeg") {
            cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
        } else if (pixel_format_ == "yuyv") {
            cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('Y', 'U', 'Y', 'V'));
        }
        
        cap_.set(cv::CAP_PROP_FRAME_WIDTH, image_width_);
        cap_.set(cv::CAP_PROP_FRAME_HEIGHT, image_height_);
        cap_.set(cv::CAP_PROP_FPS, framerate_);
        
        // 验证设置
        int actual_width = cap_.get(cv::CAP_PROP_FRAME_WIDTH);
        int actual_height = cap_.get(cv::CAP_PROP_FRAME_HEIGHT);
        double actual_fps = cap_.get(cv::CAP_PROP_FPS);
        
        if (output_mode_ != "log") {
            RCLCPP_INFO(this->get_logger(), 
                "Camera opened successfully:");
            RCLCPP_INFO(this->get_logger(), 
                "  Resolution: %dx%d (requested: %dx%d)", 
                actual_width, actual_height, image_width_, image_height_);
            RCLCPP_INFO(this->get_logger(), 
                "  FPS: %.1f (requested: %.1f)", actual_fps, framerate_);
            RCLCPP_INFO(this->get_logger(), 
                "  Format: %s", pixel_format_.c_str());
            RCLCPP_INFO(this->get_logger(), 
                "  Publishing to: %s", image_topic.c_str());
            RCLCPP_INFO(this->get_logger(), 
                "  Publishing to: %s", compressed_topic.c_str());
        }
        
        // 创建发布者
        image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(image_topic, 10);
        compressed_pub_ = this->create_publisher<sensor_msgs::msg::CompressedImage>(compressed_topic, 10);
        
        // 创建定时器以指定帧率捕获图像
        auto period = std::chrono::duration<double>(1.0 / framerate_);
        timer_ = this->create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(period),
            std::bind(&UsbCamFlipNode::timerCallback, this));
        
        if (output_mode_ != "log") {
            RCLCPP_INFO(this->get_logger(), 
                "USB Camera Flip Node started (images rotated 180°)");
        }
    }
    
    ~UsbCamFlipNode()
    {
        if (cap_.isOpened()) {
            cap_.release();
        }
    }

private:
    void timerCallback()
    {
        cv::Mat frame;
        
        // 从摄像头读取一帧
        if (!cap_.read(frame)) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                "Failed to capture frame from camera");
            return;
        }
        
        if (frame.empty()) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                "Captured empty frame");
            return;
        }
        
        // 旋转图像 180 度
        cv::Mat flipped;
        cv::rotate(frame, flipped, cv::ROTATE_180);
        
        // 获取当前时间戳
        auto now = this->now();
        
        // 发布原始图像
        publishImage(flipped, now);
        
        // 发布压缩图像
        publishCompressedImage(flipped, now);
    }
    
    void publishImage(const cv::Mat& image, const rclcpp::Time& timestamp)
    {
        auto msg = cv_bridge::CvImage(
            std_msgs::msg::Header(), 
            "bgr8", 
            image).toImageMsg();
        
        msg->header.stamp = timestamp;
        msg->header.frame_id = camera_frame_id_;
        
        image_pub_->publish(*msg);
    }
    
    void publishCompressedImage(const cv::Mat& image, const rclcpp::Time& timestamp)
    {
        // 编码为 JPEG
        std::vector<uchar> buf;
        std::vector<int> params = {cv::IMWRITE_JPEG_QUALITY, 98};
        cv::imencode(".jpg", image, buf, params);
        
        // 创建压缩图像消息
        auto msg = std::make_unique<sensor_msgs::msg::CompressedImage>();
        msg->header.stamp = timestamp;
        msg->header.frame_id = camera_frame_id_;
        msg->format = "jpeg";
        msg->data = buf;
        
        compressed_pub_->publish(std::move(msg));
    }
    
    // 成员变量
    cv::VideoCapture cap_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    
    std::string video_device_;
    int image_width_;
    int image_height_;
    double framerate_;
    std::string pixel_format_;
    std::string camera_frame_id_;
    std::string output_mode_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<UsbCamFlipNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
