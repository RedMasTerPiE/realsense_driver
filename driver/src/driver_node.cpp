#include <vector>
#include <string>
#include <iostream>
#include <memory>
#include <thread>
#include <mutex>
#include <atomic>
#include <chrono>
#include <algorithm>
#include <iomanip>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <librealsense2/rs.hpp>
#include <opencv2/opencv.hpp>

class RealsenseDriver : public rclcpp::Node 
{   
public:
    RealsenseDriver() : Node("realsense_driver")
    {   
        realsenseInit();

        if(camera_init_)
        {   
            timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]()
            {   
                /*
                =================================
                TESTING
                =================================
                */

                cv::namedWindow("COLOR", cv::WINDOW_AUTOSIZE);
                cv::namedWindow("INFRA", cv::WINDOW_AUTOSIZE);
                cv::namedWindow("DEPTH", cv::WINDOW_AUTOSIZE);

                cv::waitKey(1);

                cameraTest();
            });
        }
    }

    ~RealsenseDriver() 
    {   
        if(camera_init_)
        {
            pipe_.stop();
        }
    }

    void realsenseInit()
    {   
        auto qos = rclcpp::SensorDataQoS();

        infra_cam_1 = this->create_publisher<sensor_msgs::msg::CompressedImage>("/camera/infra/leftImage", qos);
        infra_cam_2 = this->create_publisher<sensor_msgs::msg::CompressedImage>("/camera/infra/rightImage", qos);
        depth_img = this->create_publisher<sensor_msgs::msg::CompressedImage>("/camera/depth/image", qos);

        try
        {
            config_.enable_stream(RS2_STREAM_COLOR, 1280, 720, RS2_FORMAT_BGR8, 30);
            config_.enable_stream(RS2_STREAM_INFRARED, 1, 1280, 720, RS2_FORMAT_Y8, 30);
            config_.enable_stream(RS2_STREAM_DEPTH, 1280, 720, RS2_FORMAT_Z16, 30);
            config_.enable_stream(RS2_STREAM_GYRO, RS2_FORMAT_MOTION_XYZ32F);

            pipe_.start(config_);
            camera_init_ = true;

            RCLCPP_INFO(this->get_logger(), "Camera initialization successful");
        }
        catch(const rs2::error& err_)
        {   
            RCLCPP_ERROR(this->get_logger(), "Realsense error: %s", err_.what());
        }
        catch(const std::exception& exc_)
        {   
            RCLCPP_ERROR(this->get_logger(), "Unexpected error: %s", exc_.what());
        }
    }

    void cameraTest()
    {   

        /*
        =================================
        TESTING
        =================================
        */
       
        rs2::frameset data = pipe_.wait_for_frames();

        rs2::video_frame color_ = data.get_color_frame();
        rs2::video_frame infra_ = data.get_infrared_frame();
        rs2::depth_frame depth_ = data.get_depth_frame();
    
        cv::Mat color_image(color_.get_height(), color_.get_width(), CV_8UC3, (void*) color_.get_data());
        cv::Mat infra_image(infra_.get_height(), infra_.get_width(), CV_8UC1, (void*) infra_.get_data());
        cv::Mat depth_image(depth_.get_height(), depth_.get_width(), CV_16UC1, (void*) depth_.get_data());

        cv::imshow("COLOR", color_image);
        cv::imshow("INFRA", infra_image);
        cv::imshow("DEPTH", depth_image);
    }

private:
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr infra_cam_1;
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr infra_cam_2;
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr depth_img;
    rclcpp::TimerBase::SharedPtr timer_;
    
    std::shared_ptr<rs2::depth_sensor> depth_sensor_;

    double infra_pwr;
    int emiiter_state = 0;

    rs2::pipeline pipe_;
    rs2::config config_;

    bool camera_init_ = false;
};

int main(int argc, char** argv)
{   
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RealsenseDriver>());
    rclcpp::shutdown();
    return 0;
}