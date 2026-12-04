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
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/bool.hpp>
#include <geometry_msgs/msg/point.hpp>

#include <cv_bridge/cv_bridge.hpp>
#include <librealsense2/rs.hpp>
#include <opencv2/opencv.hpp>

class RealsenseDriver : public rclcpp::Node 
{
public:
    RealsenseDriver() : Node("realsense_driver")
    {   
        realsenseInit();

        if(camera_init)
        {   
            infra_pwr_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>("/camera/infra/pwrInput", 10, 
                [this](std_msgs::msg::Float32MultiArray::SharedPtr brr_brr_patapim)
                {   
                    realsenseSub(brr_brr_patapim, std::nullopt);
                });

            emitter_state_sub_ = create_subscription<std_msgs::msg::Bool>("/camera/infra/pwrState", 10, 
                [this](std_msgs::msg::Bool::SharedPtr t_sahur)
                {   
                    realsenseSub(std::nullopt, t_sahur);
                });
            
            timer_ = create_wall_timer(std::chrono::milliseconds(33), [this]()
            {   
                realsensePub();
                
                /*
                =================================
                FOR TESTING ONLY!
                =================================
                */

                // cv::namedWindow("COLOR", cv::WINDOW_AUTOSIZE);
                // cv::namedWindow("INFRA", cv::WINDOW_AUTOSIZE);
                // cv::namedWindow("DEPTH", cv::WINDOW_AUTOSIZE);

                // cv::waitKey(1);

                // cameraTest();
            });
        }
    }

    ~RealsenseDriver() 
    {   
        if(camera_init)
        {
            pipe_.stop();
            RCLCPP_INFO(this->get_logger(), "Camera has stopped streaming");
        }
    }

    void realsenseInit()
    {   
        auto qos = rclcpp::SensorDataQoS();

        color_cam = this->create_publisher<sensor_msgs::msg::CompressedImage>("/camera/color/image", qos);
        infra_cam_index0 = this->create_publisher<sensor_msgs::msg::CompressedImage>("/camera/infra/index0/image", qos);
        // infra_cam_2 = this->create_publisher<sensor_msgs::msg::CompressedImage>("/camera/infra/index1/image", qos);
        depth_img = this->create_publisher<sensor_msgs::msg::CompressedImage>("/camera/depth/image", qos);
        imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("/camera/imu", qos);

        infra_pwr = declare_parameter<float>("infra_pwr", 150.0f);
        emitter_state = declare_parameter<bool>("emitter_state", false);

        try
        {
            config_.enable_stream(RS2_STREAM_COLOR, 1280, 720, RS2_FORMAT_BGR8, 30);
            config_.enable_stream(RS2_STREAM_INFRARED, 1, 1280, 720, RS2_FORMAT_Y8, 30);
            // config_.enable_stream(RS2_STREAM_INFRARED, 2, 1280, 720, RS2_FORMAT_Y8, 30);
            config_.enable_stream(RS2_STREAM_DEPTH, 1280, 720, RS2_FORMAT_Z16, 30);
            config_.enable_stream(RS2_STREAM_GYRO, RS2_FORMAT_MOTION_XYZ32F);
            config_.enable_stream(RS2_STREAM_ACCEL, RS2_FORMAT_MOTION_XYZ32F);

            pipe_.start(config_);
            camera_init = true;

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
        FOR TESTING ONLY!
        =================================
        */
        
        // retrieve motion frames from rs2::frameset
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

    void realsensePub()
    {   
        // retrieve motion frames from rs2::frameset
        rs2::frameset data = pipe_.wait_for_frames();

        rs2::video_frame color_ = data.get_color_frame();
        rs2::video_frame infra_ = data.get_infrared_frame(1);
        rs2::depth_frame depth_ = data.get_depth_frame();

        cv::Mat color_image(color_.get_height(), color_.get_width(), CV_8UC3, (void*) color_.get_data());
        cv::Mat infra_image(infra_.get_height(), infra_.get_width(), CV_8UC1, (void*) infra_.get_data());
        cv::Mat depth_image(depth_.get_height(), depth_.get_width(), CV_16UC1, (void*) depth_.get_data());

        // retrieves first matching frame, returns empty frame if none exists
        rs2::frame gyro_ = data.first_or_default(RS2_STREAM_GYRO);
        rs2::frame accel_ = data.first_or_default(RS2_STREAM_ACCEL);

        // casts gyro and accel to into motion frame
        rs2::motion_frame gyro_frame = gyro_.as<rs2::motion_frame>();
        rs2::motion_frame accel_frame = accel_.as<rs2::motion_frame>();

        // checks if both frames are available/valid
        if(!gyro_frame || !accel_frame)
        {
            return;
        }

        // extracts gyro and accel data
        rs2_vector gyro_data = gyro_frame.get_motion_data();
        rs2_vector accel_data = accel_frame.get_motion_data();
        
        /*
        =================================
        PARSE AND PUBLISH
        =================================
        */
        
        sensor_msgs::msg::Imu imu_msg;
        geometry_msgs::msg::Point dist_msg;

        auto depth_width = depth_.get_width();
        auto depth_height = depth_.get_height();

        float dist_to_center = depth_.get_distance(depth_width / 2, depth_height / 2);

        imu_msg.angular_velocity.x = gyro_data.x;
        imu_msg.angular_velocity.y = gyro_data.y;
        imu_msg.angular_velocity.z = gyro_data.z;

        imu_msg.linear_acceleration.x = accel_data.x;
        imu_msg.linear_acceleration.y = accel_data.y;
        imu_msg.linear_acceleration.z = accel_data.z;

        dist_msg.x = 0.0;
        dist_msg.y = 0.0;
        dist_msg.z = dist_to_center;

        imu_pub_->publish(imu_msg);
        dist_pub_->publish(dist_msg);
    }

    void realsenseSub(std::optional<std_msgs::msg::Float32MultiArray::SharedPtr> infra_pwr_ext, std::optional<std_msgs::msg::Bool::SharedPtr> emitter_state_ext)
    {   
        if(infra_pwr_ext && *infra_pwr_ext)
        {   
            infra_pwr = (*infra_pwr_ext)->data[0];
        }

        if(emitter_state_ext && *emitter_state_ext)
        {   
            emitter_state = (*emitter_state_ext)->data;
        }
    }

private:
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr color_cam;
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr infra_cam_index0;
    // rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr infra_cam_2;
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr depth_img;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr dist_pub_;
    
    rclcpp::TimerBase::SharedPtr timer_;

    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr infra_pwr_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr emitter_state_sub_;
    
    std::shared_ptr<rs2::depth_sensor> depth_sensor_;

    float infra_pwr;

    rs2::pipeline pipe_;
    rs2::config config_;

    bool emitter_state = false;
    bool camera_init = false;
};

int main(int argc, char** argv)
{   
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RealsenseDriver>());
    rclcpp::shutdown();
    return 0;
}