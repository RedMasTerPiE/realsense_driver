#include <vector>  
#include <string>
#include <iostream>
#include <memory>
#include <thread>
#include <mutex>
// #include <condition_variable>
#include <atomic>
#include <chrono>
#include <algorithm>
#include <iomanip>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/bool.hpp>

#include <cv_bridge/cv_bridge.hpp>
#include <librealsense2/rs.hpp>
#include <opencv2/opencv.hpp>

class RealsenseDriver : public rclcpp::Node 
{
public:
    RealsenseDriver() : Node("realsense_driver")
    {   
        realsenseInit();
        realsensePub();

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
            
            // timer_ = create_wall_timer(std::chrono::milliseconds(33), [this]()
            // {   
            //     realsensePub();
                
            //     /*
            //     =================================
            //     FOR TESTING ONLY!
            //     =================================
            //     */

            //     // cv::namedWindow("COLOR", cv::WINDOW_AUTOSIZE);
            //     // cv::namedWindow("INFRA", cv::WINDOW_AUTOSIZE);
            //     // cv::namedWindow("DEPTH", cv::WINDOW_AUTOSIZE);

            //     // cv::waitKey(1);

            //     // cameraTest();
            // });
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

        color_img_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/camera/color/image", qos);
        infra_img_index0_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/camera/infra/index0/image", qos);
        // infra_cam_index1_pub_ = this->create_publisher<sensor_msgs::msg::CompressedImage>("/camera/infra/index1/image", qos);
        depth_img_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/camera/depth/image", qos);
        imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("/camera/imu", qos);
        dist_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("/camera/depth/distance", qos);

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

            pipe_.start(config_, [this](const rs2::frame& frame)
            {   
                frameCallback(frame);
            });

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

    // void realsensePub()
    // {   
    //     // retrieve motion frames from rs2::frameset
    //     rs2::frameset data = pipe_.wait_for_frames();
        
    //     rs2::video_frame color_ = data.get_color_frame();
    //     rs2::video_frame infra_ = data.get_infrared_frame(1);
    //     rs2::depth_frame depth_ = data.get_depth_frame();

    //     if(!color_ || !infra_ || !depth_)
    //     {
    //        return;
    //     }
        
    //     cv::Mat color_image(color_.get_height(), color_.get_width(), CV_8UC3, (void*) color_.get_data());
    //     cv::Mat infra_image(infra_.get_height(), infra_.get_width(), CV_8UC1, (void*) infra_.get_data());
    //     cv::Mat depth_image(depth_.get_height(), depth_.get_width(), CV_16UC1, (void*) depth_.get_data());

    //     // retrieves first matching frame, returns empty frame if none exists
    //     rs2::frame gyro_ = data.first_or_default(RS2_STREAM_GYRO);
    //     rs2::frame accel_ = data.first_or_default(RS2_STREAM_ACCEL);

    //     // casts gyro and accel to into motion frame
    //     rs2::motion_frame gyro_frame = gyro_.as<rs2::motion_frame>();
    //     rs2::motion_frame accel_frame = accel_.as<rs2::motion_frame>();
        
    //     /*
    //     =================================
    //     PARSE AND PUBLISH
    //     =================================
    //     */
        
    //     /*======== IMU DATA ========*/
    //     // checks if both frames are available/valid
    //     if(gyro_frame && accel_frame)
    //     {
    //         // extracts gyro and accel data
    //         rs2_vector gyro_data = gyro_frame.get_motion_data();
    //         rs2_vector accel_data = accel_frame.get_motion_data();

    //         sensor_msgs::msg::Imu imu_msg;

    //         imu_msg.header.stamp = getRosTimestamp(gyro_frame); // I'm gonna use only the gyroscope's timestamp temporarily, will extract both later on
    //         imu_msg.header.frame_id = "camera_imu_frame";

    //         imu_msg.orientation_covariance[0] = -1.0;

    //         imu_msg.angular_velocity.x = gyro_data.x;
    //         imu_msg.angular_velocity.y = gyro_data.y;
    //         imu_msg.angular_velocity.z = gyro_data.z;

    //         imu_msg.linear_acceleration.x = accel_data.x;
    //         imu_msg.linear_acceleration.y = accel_data.y;
    //         imu_msg.linear_acceleration.z = accel_data.z;

    //         imu_pub_->publish(imu_msg);
    //     }

    //     /*======== COLOR IMAGE ========*/
    //     auto color_msg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", color_image).toImageMsg();

    //     color_msg->header.stamp = getRosTimestamp(color_);
    //     color_msg->header.frame_id = "camera_color_frame";

    //     color_img_pub_->publish(*color_msg);


    //     /*======== INFRA IMAGE ========*/
    //     auto infra_msg = cv_bridge::CvImage(std_msgs::msg::Header(), "mono8", infra_image).toImageMsg();

    //     infra_msg->header.stamp = getRosTimestamp(infra_);
    //     infra_msg->header.frame_id = "camera_infra_frame";

    //     infra_img_index0_pub_->publish(*infra_msg);


    //     /*======== DEPTH IMAGE ========*/
    //     auto depth_msg = cv_bridge::CvImage(std_msgs::msg::Header(), "16UC1", depth_image).toImageMsg();

    //     depth_msg->header.stamp = getRosTimestamp(depth_);
    //     depth_msg->header.frame_id = "camera_depth_frame";

    //     depth_img_pub_->publish(*depth_msg);
    // }

    void realsensePub()
    {   
        color_thread = std::thread([this]() 
        {   
            while(rclcpp::ok())
            {
                auto frame = enqueueFrameHelper.getColorFrame();

                if(!frame)
                {   
                    continue;
                }

                /*
                =================================
                PARSE AND PUBLISH
                =================================
                */
                
                cv::Mat color_image(frame.get_height(), frame.get_width(), CV_8UC3, (void*) frame.get_data());

                auto color_msg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", color_image).toImageMsg();

                color_msg->header.stamp = getRosTimestamp(frame);
                color_msg->header.frame_id = "camera_color_frame";

                color_img_pub_->publish(*color_msg);
            }
        });

        infra_thread = std::thread([this]() 
        {   
            while(rclcpp::ok())
            {
                auto frame = enqueueFrameHelper.getInfraFrame();

                if(!frame)
                {   
                    continue;
                }

                /*
                =================================
                PARSE AND PUBLISH
                =================================
                */

                cv::Mat infra_image(frame.get_height(), frame.get_width(), CV_8UC1, (void*) frame.get_data());

                auto infra_msg = cv_bridge::CvImage(std_msgs::msg::Header(), "mono8", infra_image).toImageMsg();

                infra_msg->header.stamp = getRosTimestamp(frame);
                infra_msg->header.frame_id = "camera_infra_frame";

                infra_img_index0_pub_->publish(*infra_msg);
            }
        });

        depth_thread = std::thread([this]() 
        {   
            while(rclcpp::ok())
            {
                auto frame = enqueueFrameHelper.getDepthFrame();

                if(!frame)
                {   
                    continue;
                }

                /*
                =================================
                PARSE AND PUBLISH
                =================================
                */

                cv::Mat depth_image(frame.get_height(), frame.get_width(), CV_16UC1, (void*) frame.get_data());


                auto depth_msg = cv_bridge::CvImage(std_msgs::msg::Header(), "16UC1", depth_image).toImageMsg();

                depth_msg->header.stamp = getRosTimestamp(frame);
                depth_msg->header.frame_id = "camera_depth_frame";

                depth_img_pub_->publish(*depth_msg);
            }
        });

        motion_thread = std::thread([this]()
        {
            struct GyroSample
            {
                double timestamp;
                rs2_vector data;
            };
            
            GyroSample previous_gyro;
            bool has_previous_gyro = false;

            std::queue<rs2::motion_frame> pending_accel;

            while (rclcpp::ok())
            {
                auto frame = enqueueFrameHelper.getMotionFrame();

                if (!frame)
                    continue;

                rs2_stream stream_type = frame.get_profile().stream_type();

                double timestamp = frame.get_timestamp(); // milliseconds
                rs2_vector motion_data = frame.get_motion_data();

                // store accelerometer samples until we have
                // two gyro samples surrounding their timestamps
                if (stream_type == RS2_STREAM_ACCEL)
                {
                    pending_accel.push(frame);
                    continue;
                }

                if (stream_type == RS2_STREAM_GYRO)
                {
                    GyroSample current_gyro
                    {
                        timestamp,
                        motion_data
                    };

                    if (has_previous_gyro)
                    {
                        while (!pending_accel.empty())
                        {
                            auto accel_frame = pending_accel.front();
                            double accel_timestamp = accel_frame.get_timestamp();

                            // the accelerometer sample is newer than
                            // the current gyro sample, wait for another gyro
                            if (accel_timestamp > current_gyro.timestamp)
                            {
                                break;
                            }

                            pending_accel.pop();

                            // discard samples that cannot be bracketed
                            if (accel_timestamp < previous_gyro.timestamp)
                            {
                                continue;
                            }

                            double alpha = (accel_timestamp - previous_gyro.timestamp) / (current_gyro.timestamp - previous_gyro.timestamp);

                            RCLCPP_INFO(this->get_logger(), "Accel: %.3f | Gyro previous: %.3f | Gyro current: %.3f", accel_timestamp, previous_gyro.timestamp, current_gyro.timestamp);

                            rs2_vector interpolated_gyro;

                            interpolated_gyro.x = previous_gyro.data.x + alpha * (current_gyro.data.x - previous_gyro.data.x);

                            interpolated_gyro.y = previous_gyro.data.y + alpha * (current_gyro.data.y - previous_gyro.data.y);

                            interpolated_gyro.z = previous_gyro.data.z + alpha * (current_gyro.data.z - previous_gyro.data.z);

                            // construct synchronized imu message
                            sensor_msgs::msg::Imu imu_msg;

                            imu_msg.header.stamp = getRosTimestamp(accel_frame);
                            imu_msg.header.frame_id = "camera_imu_frame";

                            imu_msg.orientation_covariance[0] = -1.0;

                            imu_msg.angular_velocity.x = interpolated_gyro.x;
                            imu_msg.angular_velocity.y = interpolated_gyro.y;
                            imu_msg.angular_velocity.z = interpolated_gyro.z;

                            imu_msg.linear_acceleration.x = accel_frame.get_motion_data().x;
                            imu_msg.linear_acceleration.y = accel_frame.get_motion_data().y;
                            imu_msg.linear_acceleration.z = accel_frame.get_motion_data().z;

                            imu_pub_->publish(imu_msg);
                        }
                    }

                    previous_gyro = current_gyro;
                    has_previous_gyro = true;
                }
            }
        });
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
    /*
    =================================
    VARIABLE DECLARATION
    =================================
    */

    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr color_img_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr infra_img_index0_pub_;
    // rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr infra_cam_index1_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_img_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr dist_pub_;
    
    rclcpp::TimerBase::SharedPtr timer_;

    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr infra_pwr_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr emitter_state_sub_;
    
    std::shared_ptr<rs2::depth_sensor> depth_sensor_;

    float infra_pwr;

    rs2::pipeline pipe_;
    rs2::config config_;

    bool emitter_state = false;
    bool camera_init = false;

    std::thread color_thread;
    std::thread infra_thread;
    std::thread depth_thread;
    std::thread motion_thread;

    /*
    =================================
    PRIVATE FUNCTIONS
    =================================
    */

    // helper function to convert realsense timestamp (ms) into ros timestamp
    builtin_interfaces::msg::Time getRosTimestamp(const rs2::frame& frame)
    {
        auto domain = frame.get_frame_timestamp_domain();

        if(domain == RS2_TIMESTAMP_DOMAIN_SYSTEM_TIME || domain == RS2_TIMESTAMP_DOMAIN_GLOBAL_TIME)
        {
            double timestamp_ms = frame.get_timestamp();

            int64_t timestamp_ns = static_cast<int64_t>(timestamp_ms * 1e6);

            return rclcpp::Time(timestamp_ns, RCL_SYSTEM_TIME);
        }

        RCLCPP_WARN(this->get_logger(), "RealSense frame uses hardware clock; using reception time.");

        return this->now();
    }

    void frameCallback(const rs2::frame& frame)
    {   
        if(auto frames = frame.as<rs2::frameset>())
        {   
            for(const rs2::frame& f : frames)
            {   
                frameDispatch(f);
            }
        }
        else
        {   
            frameDispatch(frame);
        }
    }

    void frameDispatch(const rs2::frame& frame)
    {
        auto stream = frame.get_profile().stream_type();

        switch(stream)
        {
            case RS2_STREAM_COLOR:
                enqueueFrameHelper.enqueueColorFrame(frame.as<rs2::video_frame>());
                break;

            case RS2_STREAM_INFRARED:
                enqueueFrameHelper.enqueueInfraFrame(frame.as<rs2::video_frame>());
                break;

            case RS2_STREAM_DEPTH:
                enqueueFrameHelper.enqueueDepthFrame(frame.as<rs2::depth_frame>());
                break;

            case RS2_STREAM_ACCEL:
            case RS2_STREAM_GYRO:
                enqueueFrameHelper.enqueueMotionFrame(frame.as<rs2::motion_frame>());
                break;

            default:
                break;
        }
    }

    /*
    =================================
    STRUCT METHODS
    =================================
    */

    struct EnqueueFrameHelper
    {   
        /*
        =================================
        VARIABLE DECLARATION
        =================================
        */

        std::queue<rs2::video_frame> color_queue;
        std::queue<rs2::video_frame> infra_queue;
        std::queue<rs2::depth_frame> depth_queue;
        std::queue<rs2::motion_frame> motion_queue;

        std::mutex color_mutex;
        std::mutex infra_mutex;
        std::mutex depth_mutex;
        std::mutex motion_mutex;
        
        /*
        =================================
        PRODUCER METHODS
        =================================
        */
        
        void enqueueColorFrame(const rs2::video_frame& frame)
        {
            std::lock_guard<std::mutex> lock(color_mutex);
            color_queue.push(frame);
        }

        void enqueueInfraFrame(const rs2::video_frame& frame)
        {   
            std::lock_guard<std::mutex> lock(infra_mutex);
            infra_queue.push(frame);
        }

        void enqueueDepthFrame(const rs2::depth_frame& frame)
        {   
            std::lock_guard<std::mutex> lock(depth_mutex);
            depth_queue.push(frame);
        }

        void enqueueMotionFrame(const rs2::motion_frame& frame)
        {
            std::lock_guard<std::mutex> lock(motion_mutex);
            motion_queue.push(frame);
        }

        /*
        =================================
        CONSUMER METHODS
        =================================
        */

        rs2::video_frame getColorFrame()
        {
            std::lock_guard<std::mutex> lock(color_mutex);

            if(color_queue.empty())
            {   
                return rs2::video_frame(rs2::frame());
            }

            rs2::video_frame frame = color_queue.front();
            color_queue.pop();

            return frame;
        }

        rs2::video_frame getInfraFrame()
        {   
            std::lock_guard<std::mutex> lock(infra_mutex);

            if(infra_queue.empty())
            {   
                return rs2::video_frame(rs2::frame());
            }

            rs2::video_frame frame = infra_queue.front();
            infra_queue.pop();

            return frame;
        }

        rs2::depth_frame getDepthFrame()
        {   
            std::lock_guard<std::mutex> lock(depth_mutex);

            if(depth_queue.empty())
            {   
                return rs2::depth_frame(rs2::frame());
            }

            rs2::depth_frame frame = depth_queue.front();
            depth_queue.pop();

            return frame;
        }

        rs2::motion_frame getMotionFrame()
        {   
            std::lock_guard<std::mutex> lock(motion_mutex);

            if(motion_queue.empty())
            {   
                return rs2::motion_frame(rs2::frame());
            }

            rs2::motion_frame frame = motion_queue.front();
            motion_queue.pop();

            return frame;
        }
    };

    EnqueueFrameHelper enqueueFrameHelper;
};

int main(int argc, char** argv)
{   
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RealsenseDriver>());
    rclcpp::shutdown();
    return 0;
}