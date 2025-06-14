#include <thread>
#include <sstream>
#include <vector>
#include <cmath>
#include <iostream>
#include <string>
#include <iomanip>
#include <ctime>
#include <map>
#include <unordered_set>
#include <mutex>
#include <chrono>
#include <ros/ros.h>
#include <std_msgs/String.h>
#include <sensor_msgs/Imu.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include "networkclient.hpp"
#include "networkbroker.hpp"

// This class is designed to read UDP data from a socket and publish it to ROS topics.
class UDPToROSPublisher
{
public:
    UDPToROSPublisher(ros::NodeHandle &nh, const std::string &ip, int port, int ms_sleep_time, const std::string &messageType, const std::string &topic)
        : socket_client(ip, port), message_type_(messageType), m_thread_sleep_time(ms_sleep_time)
    {
        m_start_time = ros::Time::now(); // Initialize start time
        ROS_INFO("Node start time set to: %u.%09u", m_start_time.sec, m_start_time.nsec);

        // Log when we're initializing the publisher
        ROS_INFO("Initializing UDPToROSPublisher for message type: %s", message_type_.c_str());

        // Initialize publishers based on message type
        if (message_type_ == "moosdb")
        {
            publisher_nav_state_ = nh.advertise<geometry_msgs::PoseStamped>("nav_state", 10);
            publisher_mission_state_ = nh.advertise<std_msgs::String>("mission_state", 10);
            publisher_gps_ = nh.advertise<geometry_msgs::PoseWithCovarianceStamped>("gps", 10);
        }
        else if (message_type_ == "string")
        {
            publisher_string_ = nh.advertise<std_msgs::String>(topic, 10);
        }
        else if (message_type_ == "navigator_ahrs" || message_type_ == "cv7_ahrs")
        {
            publisher_imu_ = nh.advertise<sensor_msgs::Imu>(topic, 10);
        }
        else if (message_type_ == "dvl_pdx")
        {
            publisher_dvpdx_ = nh.advertise<geometry_msgs::TwistStamped>(topic, 10);
        }

        // Open the UDP socket
        std::string err = socket_client.open();
        if (!err.empty())
        {
            ROS_ERROR("Failed to open UDP socket: %s", err.c_str());
            throw std::runtime_error(err);
        }
        else
        {
            ROS_INFO("UDP socket opened successfully on %s:%d", ip.c_str(), port);
        }
    }

    void run()
    {
        while (ros::ok())
        {
            std::string contents;
            double len = socket_client.readSentence(contents, "<", ">");
            if (len > 0)
            {
                // Then remove the first and last char of the sequence
                contents = contents.erase(0, 1);
                contents = contents.erase(len - 2, 1);
                // Log the contents of the received message
                // ROS_INFO("Received UDP data: %s", contents.c_str());

                // Now process the message based on its type
                if (message_type_ == "moosdb")
                {
                    publishMoosDB(contents);
                }
                else if (message_type_ == "string")
                {
                    publishString(contents);
                }
                else if (message_type_ == "navigator_ahrs")
                {
                    publishNavigatorAHRS(contents);
                }
                else if (message_type_ == "cv7_ahrs")
                {
                    publishCV7AHRS(contents);
                }
                else if (message_type_ == "dvl_pdx")
                {
                    publishDVPDX(contents);
                }
                else
                {
                    ROS_WARN("Message type not recognized.");
                }
            }
            else
            {
                // If no complete sentence was found
                ROS_WARN("No data received from UDP socket.");
            }

            {
                std::lock_guard<std::mutex> lock(m_ros_lock);
                ros::spinOnce();
                std::this_thread::sleep_for(std::chrono::milliseconds(m_thread_sleep_time));
            }
        }
    }

private:
    SocketClient socket_client; // Instance of your SocketClient
    ros::Publisher publisher_nav_state_;
    ros::Publisher publisher_mission_state_;
    ros::Publisher publisher_gps_;
    // Publishers for other ports
    ros::Publisher publisher_string_;
    ros::Publisher publisher_imu_;
    ros::Publisher publisher_dvpdx_;
    std::string message_type_;
    std::mutex m_ros_lock;
    int m_thread_sleep_time;
    ros::Time m_start_time; // Start time for the node
    ros::Duration imu_time_offset;
    // Function to convert udp timestamp to ros::Time format
    ros::Time convertUDPTimestamp2ROS(double udp_timestamp)
    {
        // Convert the timestamp to a ros::Time object
        double offset = udp_timestamp - m_start_time.toSec();
        return ros::Time::now() + ros::Duration(offset);
    }
    // Function to convert roll, pitch, yaw to quaternion
    struct Quaternion
    {
        double x, y, z, w;
    };
    // Function to convert roll, pitch, yaw to quaternion (with an argument for degrees or radians)
    Quaternion rpyToQuaternion(double roll, double pitch, double yaw, bool degrees = true)
    {
        if (degrees)
        {
            // Convert degrees to radians
            roll = roll * (M_PI / 180);
            pitch = pitch * (M_PI / 180);
            yaw = yaw * (M_PI / 180);
        }
        // Calculate the quaternion components
        double cy = cos(yaw * 0.5);
        double sy = sin(yaw * 0.5);
        double cp = cos(pitch * 0.5);
        double sp = sin(pitch * 0.5);
        double cr = cos(roll * 0.5);
        double sr = sin(roll * 0.5);

        Quaternion q;
        q.w = cr * cp * cy + sr * sp * sy;
        q.x = sr * cp * cy - cr * sp * sy;
        q.y = cr * sp * cy + sr * cp * sy;
        q.z = cr * cp * sy - sr * sp * cy;

        return q;
    }

    // Quaternion rpyToQuaternion(double roll, double pitch, double yaw)
    // {
    //     // Convert roll, pitch, yaw to radians
    //     roll = roll * (M_PI / 180);
    //     pitch = pitch * (M_PI / 180);
    //     yaw = yaw * (M_PI / 180);
    //     // Calculate the quaternion components
    //     double cy = cos(yaw * 0.5);
    //     double sy = sin(yaw * 0.5);
    //     double cp = cos(pitch * 0.5);
    //     double sp = sin(pitch * 0.5);
    //     double cr = cos(roll * 0.5);
    //     double sr = sin(roll * 0.5);

    //     Quaternion q;
    //     q.w = cr * cp * cy + sr * sp * sy;
    //     q.x = sr * cp * cy - cr * sp * sy;
    //     q.y = cr * sp * cy + sr * cp * sy;
    //     q.z = cr * cp * sy - sr * sp * cy;

    //     return q;
    // }
    // Function to convert HDOP to covariance
    boost::array<double, 9> hdopToCovariance(double hdop, double sigma_h)
    {
        // Variances
        double var_x = pow((hdop * sigma_h), 2);
        double var_y = pow((hdop * sigma_h), 2);
        double var_z = pow((hdop * sigma_h * 1.7), 2);
        // Covariances
        boost::array<double, 9> covariance = {0.0};
        covariance[0] = var_x;
        covariance[4] = var_y;
        covariance[8] = var_z;
        return covariance;
    }
    // Function to trip the leading and trailing characters form the UDP-streamed imu and DVL data
    std::string trimUDPData(const std::string &data)
    {
        std::string trimmed_data = data;
        if (!trimmed_data.empty() && trimmed_data.front() == '|')
        {
            trimmed_data.erase(0, 1); // Remove the leading '|'
        }
        if (!trimmed_data.empty() && trimmed_data.back() == '*')
        {
            trimmed_data.pop_back(); // Remove the trailing '*'
        }
        return trimmed_data;
    }

    // Function to publish MOOSDB messages
    void publishMoosDB(const std::string &contents)
    {
        // Parse the contents string into a map for easier access
        std::map<std::string, std::string> moosdb_map;
        std::map<std::string, double> nav_data_map;
        std::map<std::string, double> gps_data_map;
        std::stringstream ss(contents);
        std::string item;
        // Define the MOOSDB keys we're interested in
        const std::unordered_set<std::string> missionStateKeys = {"IN_WATER"};
        const std::unordered_set<std::string> navStateKeys = {"NAV_X", "NAV_Y", "NAV_DEPTH", "NAV_ROLL", "NAV_PITCH", "NAV_YAW"};
        const std::unordered_set<std::string> gpsKeys = {"NAV_X_GPS", "NAV_Y_GPS", "HDOP"};

        while (std::getline(ss, item, ','))
        {
            std::istringstream ss_item(item);
            std::string timestamp, key, value;
            // Extract the timestamp
            std::getline(ss_item, timestamp, '|');
            // Extract the key and value
            std::getline(ss_item, key, '=');
            std::getline(ss_item, value);
            // Log the parsing
            ROS_INFO("Parsed MOOSDB Message: %s is %s at %s", key.c_str(), value.c_str(), timestamp.c_str());

            // If its mission state key, publish it right away
            if (missionStateKeys.find(key) != missionStateKeys.end())
            {
                // Log the mission state value
                ROS_INFO("Mission State - %s: %s", key.c_str(), value.c_str());
                // Publish the mission state
                publishMissionState(key, value);
            }
            else if (navStateKeys.find(key) != navStateKeys.end())
            {
                // Convert the string value to double
                double data = std::stod(value);
                // Add that key-value pair to the nav state map
                nav_data_map[key] = data;
                // update the buffer timestamp
                nav_data_map["timestamp"] = std::stod(timestamp);
                // Check if the buffer is full
                if (nav_data_map.size() == 7) // 6 keys + timestamp
                {
                    // Log that we're sending the message to ROS
                    ROS_INFO("Nav message full, publishing...");
                    // Publish the navigation state
                    publishNavState(nav_data_map);
                    // Clear the map
                    nav_data_map.clear();
                }
            }
            else if (gpsKeys.find(key) != gpsKeys.end())
            {
                // Convert the string value to double
                double data = std::stod(value);
                // Add that key-value pair to the gps map
                gps_data_map[key] = data;
                // update the buffer timestamp
                gps_data_map["timestamp"] = std::stod(timestamp);
                // Check if the buffer is full
                if (gps_data_map.size() == 4) // 3 keys + timestamp
                {
                    // Log that we're sending the message to ROS
                    ROS_INFO("GPS message full, publishing...");
                    // Publish the GPS data
                    publishGPS(gps_data_map);
                    // Clear the map
                    gps_data_map.clear();
                }
            }
            else
            {
                // If the key is not recognized, log a warning
                ROS_WARN("Unsupported key in MOOSDB message: %s", key.c_str());
            }
        }
    }

    // Function to publish mission state messages
    // TODO: This is actually just an IN_WATER message, so we should rename it
    void publishMissionState(const std::string &key, const std::string &value)
    {
        std_msgs::String msg;
        // IN_WATER has bistable values ("true" or "false"). String shoudl be "True" or "False"
        if (key == "IN_WATER")
        {
            // Convert the value to a more readable format
            if (value == "true")
            {
                msg.data = "True";
            }
            else if (value == "false")
            {
                msg.data = "False";
            }
            else
            {
                ROS_WARN("Unexpected value for IN_WATER: %s", value.c_str());
                msg.data = "Unknown";
            }
        }
        else
        {
            // For other mission state keys, just use the value as is
            msg.data = value;
        }
        // Log completion of message
        ROS_INFO("Built MissionState message...");
        // Publish the message
        publisher_mission_state_.publish(msg);
        ROS_INFO("Sent MissionState message...");
    }

    // Function to publish navigation state messages
    void publishNavState(const std::map<std::string, double> &nav_data)
    {
        geometry_msgs::PoseStamped msg;
        // Set the message header
        msg.header.stamp = convertUDPTimestamp2ROS(nav_data.at("timestamp"));
        // Set the position data
        msg.pose.position.y = nav_data.at("NAV_Y");
        msg.pose.position.z = nav_data.at("NAV_DEPTH");
        // Convert roll, pitch, yaw to quaternion
        Quaternion q = rpyToQuaternion(nav_data.at("NAV_ROLL"), nav_data.at("NAV_PITCH"), nav_data.at("NAV_YAW"), true);
        msg.pose.orientation.x = q.x;
        msg.pose.orientation.y = q.y;
        msg.pose.orientation.z = q.z;
        msg.pose.orientation.w = q.w;
        // Log completion of message
        ROS_INFO("Built PoseStamped message for NavState...");
        // Publish the message
        publisher_nav_state_.publish(msg);
        ROS_INFO("Sent PoseStamped message for NavState...");
    }

    // Function to publish GPS data
    void publishGPS(const std::map<std::string, double> &gps_data)
    {
        geometry_msgs::PoseWithCovarianceStamped msg;
        // Set the message header
        msg.header.stamp = convertUDPTimestamp2ROS(gps_data.at("timestamp"));
        // Set the GPS data
        msg.pose.pose.position.x = gps_data.at("NAV_X_GPS");
        msg.pose.pose.position.y = gps_data.at("NAV_Y_GPS");
        msg.pose.pose.position.z = 0; // Assuming depth is not available in GPS data
        // Set the orientation to a default value (no rotation)
        msg.pose.pose.orientation.x = 0.0;
        msg.pose.pose.orientation.y = 0.0;
        msg.pose.pose.orientation.z = 0.0;
        msg.pose.pose.orientation.w = 1.0;
        // Create a 6x6 covariance matrix of zeros for the pose
        msg.pose.covariance.fill(0.0);
        // Get the 3x3 covariance from HDOP
        boost::array<double, 9> covariance = hdopToCovariance(gps_data.at("HDOP"), 1.7);
        // Fill the covariance matrix with the HDOP values
        msg.pose.covariance[0] = covariance[0]; // variance in x
        msg.pose.covariance[7] = covariance[4]; // variance in y
        msg.pose.covariance[14] = covariance[8]; // variance in z

        // Log completion of message
        ROS_INFO("Built PoseWithCovarianceStamped message for GPS...");
        // Publish the message
        publisher_gps_.publish(msg);
        ROS_INFO("Sent PoseWithCovarianceStamped message for GPS...");
    }

    // Function to publish string messages (this is a utility function for debugging)
    void publishString(const std::string &contents)
    {
        std_msgs::String msg;
        msg.data = contents;
        // Log completion of message
        ROS_INFO("Built String message...");
        // Publish the message
        publisher_string_.publish(msg);
        ROS_INFO("Sent String message...");
    }

    // Function to publish IMU messages (for navigator_ahrs)
    void publishNavigatorAHRS(const std::string &contents)
    {
        // Strip the leading and trailing characters from the UDP-streamed data
        std::string clean_contents = trimUDPData(contents);
        // Parse the contents string into IMU message fields.
        // Assuming contents are formatted as follows (from vNavigatorAHRS.hpp):
        // "[0]timestamp, [1]compass_x, [2]compass_y, [3]compass_z, [4]mag_x, [5]mag_y,
        // [6]mag_z, [7]accel_x, [8]accel_y, [9]accel_z, [10]gyro_x, [11]gyro_y, [12]gyro_z,
        // [13]roll, [14]pitch, [15]yaw, [16]heading, [17]quat_w, [18]quat_x, [19]quat_y, [20]quat_z"
        sensor_msgs::Imu msg;
        std::istringstream ss(clean_contents);
        std::string item;
        std::vector<double> imu_data;
        while (std::getline(ss, item, ','))
        {
            try
            {
                imu_data.push_back(std::stod(item));
            }
            catch (const std::invalid_argument &e)
            {
                ROS_ERROR("Invalid IMU data: %s", e.what());
                return;
            }
        }
        // Check if we have enough data
        if (imu_data.size() >= 21)
        {
            // Set the message header
            msg.header.stamp = convertUDPTimestamp2ROS(imu_data[0]);
            msg.header.frame_id = "navigator_ahrs"; // Set the frame_id for the IMU message
            // Set the orientation
            msg.orientation.x = imu_data[18];
            msg.orientation.y = imu_data[19];
            msg.orientation.z = imu_data[20];
            msg.orientation.w = imu_data[17];
            // Set the angular velocity
            msg.angular_velocity.x = imu_data[10];
            msg.angular_velocity.y = imu_data[11];
            msg.angular_velocity.z = imu_data[12];
            // Set the linear acceleration
            msg.linear_acceleration.x = imu_data[7];
            msg.linear_acceleration.y = imu_data[8];
            msg.linear_acceleration.z = imu_data[9];

            // Log completion of message
            ROS_INFO("Built IMU message for cv7_ahrs at time %f...",
                     msg.header.stamp.toSec());
            // Publish the message
            publisher_imu_.publish(msg);
            ROS_INFO("Sent IMU message for navigator_ahrs...");
        }
        else
        {
            ROS_WARN("Navigator data does not have the required 21 fields. Data size: %zu", imu_data.size());
        }
    }

    // Function to publish IMU messages (for cv7_ahrs)
    void publishCV7AHRS(const std::string &contents)
    {
        // Strip the leading and trailing characters from the UDP-streamed data
        std::string clean_contents = trimUDPData(contents);
        // Parse the contents string into IMU message fields.
        // ??????
        sensor_msgs::Imu msg;
        std::istringstream ss(clean_contents);
        std::string item;
        std::vector<double> imu_data;
        while (std::getline(ss, item, ','))
        {
            try
            {
                imu_data.push_back(std::stod(item));
            }
            catch (const std::invalid_argument &e)
            {
                ROS_ERROR("Invalid CV7 data: %s", e.what());
                return;
            }
        }
        // Check if we have enough data
        if (imu_data.size() >= 18)
        {
            // If this is the imu_time_offset is not set, set it to the first timestamp
            if (imu_time_offset.isZero())
            {
                ros::Time imu_msg_time = convertUDPTimestamp2ROS(imu_data[0]);
                ros::Time local_ros_time = ros::Time::now();
                imu_time_offset = imu_msg_time - local_ros_time;
                // Log the time offset
                ROS_INFO("CV7 time offset set to: %f", imu_time_offset.toSec());
            }
            // Accel: m/s^2 for gtsam
            // Gyro: rad/s for gtsam
            // String Format:
            // std::ostringstream oss;
            // oss << timestamp << ","
            //     << mag_data[0] << "," << mag_data[1] << "," << mag_data[2] << ","
            //     << accel_data[0] << "," << accel_data[1] << "," << accel_data[2] << ","
            //     << gyro_data[0] << "," << gyro_data[1] << "," << gyro_data[2] << ","
            //     << roll << "," << pitch << "," << yaw << "," << heading << ","
            //     << quat[0] << "," << quat[1] << "," << quat[2] << "," << quat[3];
            // return oss.str();
            ROS_INFO("Received CV7 data: %s", clean_contents.c_str());
            // Set the message header
            ros::Time corrected_time = convertUDPTimestamp2ROS(imu_data[0]) - imu_time_offset;//verified
            msg.header.stamp = corrected_time;
            msg.header.frame_id = "cv7_ahrs"; // Set the frame_id for the IMU message
            // Set the orientation from rpy
            // Assuming imu_data[10] is roll, imu_data[11] is pitch, imu_data[12] is yaw
            // Convert roll, pitch, yaw to quaternion (assuming in rads)
            Quaternion q = rpyToQuaternion(imu_data[10], imu_data[11], imu_data[12],false);
            msg.orientation.x = q.x;
            msg.orientation.y = q.y;
            msg.orientation.z = q.z;
            msg.orientation.w = q.w;
            ROS_INFO("IMU orientation set to: [%2f, %2f, %2f, %2f]",
                     msg.orientation.x, msg.orientation.y,
                     msg.orientation.z, msg.orientation.w);
            // msg.orientation.x = imu_data[14]; //imu_data[13] Heading? on 12June
            // msg.orientation.y = imu_data[15]; //imu_data[14] qx on 12June
            // msg.orientation.z = imu_data[16]; //imu_data[15] qy on 12June
            // msg.orientation.w = imu_data[17]; //imu_data[16] qz on 12June
            // Set the angular velocity
            msg.angular_velocity.x = imu_data[7]; //imu_data[6] AccZ on 12June (looks right in data)
            msg.angular_velocity.y = imu_data[8]; //imu_data[7] GyroX on 12June (ambiguous in data)
            msg.angular_velocity.z = imu_data[9]; //imu_data[8] GyroY on 12June (ambiguous in data)
            ROS_INFO("IMU angular velocity set to: [%2f, %2f, %2f]",
                     msg.angular_velocity.x, msg.angular_velocity.y,
                     msg.angular_velocity.z);
            // Set the linear acceleration
            msg.linear_acceleration.x = 9.8066*imu_data[4]; //imu_data[3] MagZ on 12June (looks right in data)
            msg.linear_acceleration.y = 9.8066*imu_data[5]; //imu_data[4] AccX on 12June
            msg.linear_acceleration.z = 9.8066*imu_data[6]; //imu_data[5] AccY on 12June
            ROS_INFO("IMU linear acceleration set to: [%2f, %2f, %2f]",
                     msg.linear_acceleration.x, msg.linear_acceleration.y,
                     msg.linear_acceleration.z);
            // Log completion of message
            ROS_INFO("Built IMU message for cv7_ahrs at time %f...",
                     msg.header.stamp.toSec());
            // Publish the message
            publisher_imu_.publish(msg);
            ROS_INFO("Sent IMU message for cv7_ahrs...");
        }
        else
        {
            ROS_WARN("CV7 data does not have the required 18 fields. Data size: %zu", imu_data.size());
        }
    }

    // Function to publish DVL messages
    void publishDVPDX(const std::string &contents)
    {
        // Strip the leading and trailing characters from the UDP-streamed data
        std::string clean_contents = trimUDPData(contents);
        // Parse the contents string into TwistStamped message fields.
        // Assuming contents are formatted as follows (from vDVL.hpp):
        // "[0]timestamp, [1]deltaX, [2]deltaY, [3]deltaZ, [4]latestConfidence,
        // [5]mode, [6]pitch, [7]roll, [8]yaw, [9]standoff, [10]valid"
        geometry_msgs::TwistStamped msg;
        std::istringstream ss(clean_contents);
        std::string item;
        std::vector<double> dvl_data;
        while (std::getline(ss, item, ','))
        {
            try
            {
                dvl_data.push_back(std::stod(item)); // Convert strings to double
            }
            catch (const std::invalid_argument &e)
            {
                ROS_ERROR("Invalid DVL data: %s", e.what());
                return;
            }
        }
        dvl_data[1] = dvl_data[1] / 1000000; // Convert from microseconds to seconds
        // Convert deltas to linear velocities (m/s)
        double vx = dvl_data[5] / dvl_data[1];
        double vy = dvl_data[6] / dvl_data[1];
        double vz = dvl_data[7] / dvl_data[1];
        // Convert the angles to rad (rad)
        double roll = dvl_data[11] * (M_PI / 180);
        double pitch = dvl_data[10] * (M_PI / 180);
        double yaw = dvl_data[12] * (M_PI / 180);
        // Convert the angular deltas to angular velocities (rad/s)
        double vroll = (dvl_data[2] / dvl_data[1]) * (M_PI / 180);
        double vpitch = (dvl_data[3] / dvl_data[1]) * (M_PI / 180);
        double vyaw = (dvl_data[4] / dvl_data[1]) * (M_PI / 180);

        // Convert the angular velocities to the body frame
        double wx = vroll + vpitch * sin(roll) * tan(pitch) + vyaw * cos(roll) * tan(pitch);
        double wy = vpitch * cos(roll) - vyaw * sin(roll);
        double wz = vpitch * sin(roll) / cos(pitch) + vyaw * cos(roll) / cos(pitch);
        // Construct message
        if (dvl_data.size() >= 15)
        { // Check if we have enough data
            // Set the message header
            msg.header.stamp = convertUDPTimestamp2ROS(dvl_data[0]);
            // Set the linear velocity
            msg.twist.linear.x = vx;
            msg.twist.linear.y = vy;
            msg.twist.linear.z = vz;
            // Set the angular velocity
            msg.twist.angular.x = wx;
            msg.twist.angular.y = wy;
            msg.twist.angular.z = wz;
        }
        // Log completion of message
        ROS_INFO("Built TwistStamped message...");
        publisher_dvpdx_.publish(msg);
        ROS_INFO("Sent TwistStamped message...");
    }
};

// This class is designed to publish ROS data to a UDP socket.
class ROSToUDPPublisher
{
public:
    ROSToUDPPublisher(ros::NodeHandle &nh, const std::string &topic, const std::string &ip, int port)
        : socket_broker(ip, port)
    {
        // Open the UDP socket
        std::string err = socket_broker.open();
        if (!err.empty())
        {
            ROS_ERROR("Failed to open UDP socket: %s", err.c_str());
            throw std::runtime_error(err);
        }
        else
        {
            ROS_INFO("UDP socket opened successfully on %s:%d", ip.c_str(), port);
        // Initialize the subscriber based on the topic type
        if (topic == "nav_est")
        {
            // Subscribe to the NAV_EST topic
            subscriber_ = nh.subscribe<geometry_msgs::PoseWithCovarianceStamped>(topic, 10, &ROSToUDPPublisher::callbackNAV_EST, this);
            ROS_INFO("Subscribed to ROS topic: %s", topic.c_str());
        }
        if (topic == "led_command")
        {
            // Subscribe to the LED command topic
            // Note: This topic is expected to be of type std_msgs::String
            subscriber_ = nh.subscribe<std_msgs::String>(topic, 10, &ROSToUDPPublisher::callbackLED, this);
            ROS_INFO("Subscribed to ROS topic: %s", topic.c_str());
        }
        else
        {
            ROS_ERROR("Unsupported topic type: %s", topic.c_str());
            throw std::runtime_error("Unsupported topic type");
        }
        }
    }

    void run()
    {
        // Placeholder for publishing logic
    }
private:
    ros::Subscriber subscriber_; // Subscriber to the ROS topic
    SocketBroker socket_broker; // Instance of your SocketBroker
    // Method to convert a 6x6 covariance matrix to a 2D ellipse of one standard deviation, outputtin [SMAJ, SMAX, Angle]
    std::vector<double> xyvarianceToEllipse(const boost::array<double, 2> &variances)
    {
        // Placeholder for covariance to ellipse conversion logic
        // This function should return a vector containing the semi-major axis (SMAJ), semi-minor axis (SMIN), and angle of rotation
        std::vector<double> ellipse_params(3, 0.0);
        // Implement the conversion logic here
        return ellipse_params;
    }

    void callbackNAV_EST(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr &msg)
    {
        // Extract the x and y position from the message
        double x = msg->pose.pose.position.x;
        double y = msg->pose.pose.position.y;
        // Extract the x,y variances from the covariance matrix
        boost::array<double, 2> diagonals = {msg->pose.covariance[0], msg->pose.covariance[7]};
        // Convert the 2D covariance to an ellipse of one standard deviation
        std::vector<double> ellipse_params = xyvarianceToEllipse(diagonals);
        // Log the ellipse parameters
        ROS_INFO("Ellipse parameters: SMAJ = %f, SMIN = %f, Angle = %f", ellipse_params[0], ellipse_params[1], ellipse_params[2]);
        // Construct the UDP message
        // |NAV_X_EST=x|NAV_Y_EST=y|NAV_ERR_EST=[SMAJ,SMIN,ANGLE]
        std::ostringstream oss;
        oss << "|NAV_X_EST=" << std::fixed << std::setprecision(3) << x
            << "|NAV_Y_EST=" << std::fixed << std::setprecision(3) << y
            << "|NAV_ERR_EST=" << ellipse_params[0] << "," << ellipse_params[1] << "," << ellipse_params[2];
        std::string udp_message = oss.str();
        // Log the UDP message
        ROS_INFO("Constructed UDP message: %s", udp_message.c_str());
        // Send the UDP message
        socket_broker.send(udp_message);
        ROS_INFO("Sent UDP message: %s", udp_message.c_str());
    }

    void callbackLED(const std_msgs::String::ConstPtr &msg)
    {
        // Extract the LED command from the message
        std::string led_command = msg->data;
        // Construct the UDP message
        // |LED_COMMAND=command
        std::string udp_message = "|LED_COLOR_UPDATE_EXT=" + led_command;
        // Log the UDP message
        ROS_INFO("Constructed UDP message: %s", udp_message.c_str());
        // Send the UDP message
        socket_broker.send(udp_message);
        ROS_INFO("Sent UDP message: %s", udp_message.c_str());
    }
};

// Main Node Function
int main(int argc, char **argv)
{
    ros::init(argc, argv, "udp2ros");
    ros::NodeHandle nh;
    //ros::Time m_start_time = ros::Time::now();

    // Create instances for different ports and message types
    int moos_sleep_time_ms = 75;
    int ahrs_sleep_time_ms = 5;
    int cv7_sleep_time_ms = 5;
    int dvl_sleep_time_ms = 50;
    // Create UDPToROSPublisher instances for each message type
    UDPToROSPublisher pub_moosdb(nh, "192.168.10.255", 9100, moos_sleep_time_ms, "moosdb", ""); // Note: this xmits several ros topics
    UDPToROSPublisher pub_nav_ahrs(nh, "192.168.10.255", 9101, ahrs_sleep_time_ms, "navigator_ahrs", "navigator_ahrs");
    //UDPToROSPublisher pub_dvl_pdx(nh, "192.168.10.255", 9102, dvl_sleep_time_ms, "dvl_pdx", "dvl_pdx");
    UDPToROSPublisher pub_nav_cv7(nh, "192.168.10.255", 9104, cv7_sleep_time_ms, "cv7_ahrs", "cv7_ahrs");
    // Create a ROSToUDP publisher for the nav_est topic
    //ROSToUDPPublisher pub_nav_est(nh, "nav_est", "192.168.10.255", 9105);
    ROSToUDPPublisher pub_led(nh, "led_command", "192.168.10.255", 9105);

    std::thread t1([&]()
        { pub_moosdb.run(); });
    std::thread t2([&]()
        { pub_nav_ahrs.run(); });
    std::thread t3([&]()
        { pub_nav_cv7.run(); });
    std::thread t4([&]()
        { pub_led.run(); });
    // std::thread t3([&]()
    //     { pub_dvl_pdx.run(); });
    // Add more threads for other publishers here

    t1.join();
    t2.join();
    t3.join();
    t4.join();
    // Join other threads here

    return 0;
}