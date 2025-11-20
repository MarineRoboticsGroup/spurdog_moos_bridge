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
#include <std_msgs/Bool.h>
#include <sensor_msgs/Imu.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <ros_acomms_msgs/PingReply.h>
#include <ros_acomms_msgs/CST.h>
#include <spurdog_acomms/Bar30SoundSpeed.h>
#include <spurdog_acomms/AcommsCycleStatus.h>
#include <spurdog_acomms/ReceivedSignalStats.h>
#include <spurdog_acomms/LandmarkStats.h>
#include "networkclient.hpp"
#include "networkbroker.hpp"

// This class is designed to read UDP data from a socket and publish it to ROS topics.
class UDPToROSPublisher
{
public:
    UDPToROSPublisher(ros::NodeHandle &nh, const std::string &ip, int port, int ms_sleep_time, const std::string &messageType, const std::string &topic)
        : socket_client(ip, port), message_type_(messageType), m_thread_sleep_time(ms_sleep_time)
    {
        m_start_time = ros::Time::now(); // Initialize start time (for timestamp correction)

        // Initialize ROS publisher based on message type
        if (message_type_ == "moosdb")
        {
            publisher_nav_state_ = nh.advertise<geometry_msgs::PoseStamped>("nav_state", 10);
            publisher_in_water_flag_ = nh.advertise<std_msgs::Bool>("in_water", 10);
            publisher_gps_ = nh.advertise<geometry_msgs::PoseWithCovarianceStamped>("gps", 10);
            publisher_sound_speed_ = nh.advertise<spurdog_acomms::Bar30SoundSpeed>("sound_speed", 10);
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
        else
        {
            ROS_ERROR("Unsupported message type: %s", message_type_.c_str());
            throw std::invalid_argument("Unsupported message type");
        }

        // Open the UDP socket
        std::string err = socket_client.open();
        socket_client.clear();
        if (!err.empty())
        {
            ROS_ERROR("Failed to open UDP socket: %s", err.c_str());
            throw std::runtime_error(err);
        }
        else
        {
            ROS_INFO("UDP socket opened successfully on %s:%d", ip.c_str(), port);
        }

        // Log the node type and start time
        ROS_INFO("UDPToROSPublisher initialized over IP: %s, Port: %d, Message Type: %s, Topic: %s, Start Time: %u.%09u",
            ip.c_str(), port, message_type_.c_str(), topic.c_str(), m_start_time.sec, m_start_time.nsec);
    }

    void run()
    {
        while (ros::ok())
        {
            std::string contents;
            // iNetworkBroker publishes MOOSDB fields between "<" and ">"
            double len = socket_client.readSentence(contents, "<", ">");
            if (len > 0)
            {
                // Trim the leading and trailing characters from the contents
                contents = contents.erase(0, 1);
                contents = contents.erase(len - 2, 1);

                // Process the message based on its type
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
    SocketClient socket_client;
    ros::Publisher publisher_nav_state_;
    ros::Publisher publisher_in_water_flag_;
    ros::Publisher publisher_gps_;
    ros::Publisher publisher_sound_speed_;
    ros::Publisher publisher_string_;
    ros::Publisher publisher_imu_;
    ros::Publisher publisher_dvpdx_;
    std::string message_type_;
    std::mutex m_ros_lock;
    int m_thread_sleep_time;
    ros::Time m_start_time; // For gross correction between UDP and ROS time

    // Function to convert udp timestamp to ros::Time format
    ros::Time convertUDPTimestamp2ROS(std::string key, double udp_timestamp)
    {
        ros::Time current_time = ros::Time::now();
        return current_time;
    }

    // Quaternion structure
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

    // Function to trim the leading and trailing characters from the UDP-streamed IMU and DVL data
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
        std::map<std::string, double> sos_map;
        std::stringstream ss(contents);
        std::string item;
        // Define the MOOSDB keys we're interested in
        const std::unordered_set<std::string> inWaterKeys = {"IN_WATER"};
        const std::unordered_set<std::string> navStateKeys = {"NAV_X", "NAV_Y", "NAV_DEPTH", "NAV_ROLL", "NAV_PITCH", "NAV_HEADING"};
        const std::unordered_set<std::string> gpsKeys = {"NAV_X_GPS", "NAV_Y_GPS", "HDOP"};
        const std::unordered_set<std::string> soundSpeedKeys = {"BAR30_TEMP_C", "BAR30_PRES_KPA", "BAR_SOS"};

        while (std::getline(ss, item, ','))
        {
            std::istringstream ss_item(item);
            std::string timestamp, key, value;
            std::getline(ss_item, timestamp, '|');
            std::getline(ss_item, key, '=');
            std::getline(ss_item, value);
            double msg_time_sec = (convertUDPTimestamp2ROS("MOOSB",std::stod(timestamp))).toSec();

            // If its In Water key, publish it right away
            if (inWaterKeys.find(key) != inWaterKeys.end())
            {
                publishInWaterFlag(key, value);
            }
            else if (navStateKeys.find(key) != navStateKeys.end())
            {
                double data = std::stod(value);
                nav_data_map[key] = data;
                nav_data_map["timestamp"] = msg_time_sec;

                // Check if the buffer is full and transmit
                if (nav_data_map.size() == 7) // 6 keys(X,Y,Z,R,P,Y) + timestamp
                {
                    publishNavState(nav_data_map);
                    nav_data_map.clear();
                }
            }
            else if (gpsKeys.find(key) != gpsKeys.end())
            {
                double data = std::stod(value);
                gps_data_map[key] = data;
                gps_data_map["timestamp"] = msg_time_sec;

                // Check if the buffer is full and transmit
                if (gps_data_map.size() == 4) // 3 keys + timestamp
                {
                    publishGPS(gps_data_map);
                    gps_data_map.clear();
                }
            }
            else if (soundSpeedKeys.find(key) != soundSpeedKeys.end())
            {
                double data = std::stod(value);
                sos_map[key] = data;
                sos_map["timestamp"] = msg_time_sec;

                // Check if the buffer is full and transmit
                if (sos_map.size() == 4) // 3 keys (Temp, KPA, BAR_SOS) + timestamp
                {
                    publishSoundSpeed(sos_map);
                    sos_map.clear();
                }
            }
            else
            {
                ROS_WARN("Unsupported key in MOOSDB message: %s", key.c_str());
            }
        }
    }

    // Function to publish in-water flag messages
    void publishInWaterFlag(const std::string &key, const std::string &value)
    {
        std_msgs::Bool msg;
        // IN_WATER has bistable values ("true" or "false"). String should be "True" or "False"
        if (key == "IN_WATER")
        {
            if (value == "True" || value == "true")
            {
                msg.data = true;
            }
            else if (value == "False" || value == "false")
            {
                msg.data = false;
            }
            else
            {
                ROS_WARN("Unexpected value for IN_WATER: %s", value.c_str());
                msg.data = false; // Default to false if the value is unexpected
            }
        }
        else
        {
            msg.data = false;
        }

        // Publish the message
        publisher_in_water_flag_.publish(msg);
    }

    // Function to publish navigation state messages
    void publishNavState(const std::map<std::string, double> &nav_data)
    {
        geometry_msgs::PoseStamped msg;
        // Set the message header
        msg.header.stamp = ros::Time(nav_data.at("timestamp"));
        msg.header.frame_id = "navigator_ahrs"; // Set the frame_id for the PoseStamped message

        // Set the position data
        msg.pose.position.x = nav_data.at("NAV_X");
        msg.pose.position.y = nav_data.at("NAV_Y");
        msg.pose.position.z = nav_data.at("NAV_DEPTH");

        // Convert roll, pitch, yaw to quaternion
        Quaternion q = rpyToQuaternion(nav_data.at("NAV_ROLL"), nav_data.at("NAV_PITCH"), nav_data.at("NAV_HEADING"), true);
        msg.pose.orientation.x = q.x;
        msg.pose.orientation.y = q.y;
        msg.pose.orientation.z = q.z;
        msg.pose.orientation.w = q.w;

        // Publish the message
        publisher_nav_state_.publish(msg);
    }

    // Function to publish GPS data
    void publishGPS(const std::map<std::string, double> &gps_data)
    {
        geometry_msgs::PoseWithCovarianceStamped msg;
        // Set the message header
        msg.header.stamp = ros::Time(gps_data.at("timestamp"));
        msg.header.frame_id = "gps"; // Set the frame_id for the PoseWithCovarianceStamped message

        // Set the position data
        msg.pose.pose.position.x = gps_data.at("NAV_X_GPS");
        msg.pose.pose.position.y = gps_data.at("NAV_Y_GPS");
        msg.pose.pose.position.z = 0; // Assuming depth is not available in GPS data

        // Set the orientation to a default value (no rotation)
        msg.pose.pose.orientation.x = 0.0;
        msg.pose.pose.orientation.y = 0.0;
        msg.pose.pose.orientation.z = 0.0;
        msg.pose.pose.orientation.w = 1.0;

        // Set the position covariance
        msg.pose.covariance.fill(0.0);
        // Get the 3x3 covariance from HDOP
        boost::array<double, 9> covariance = hdopToCovariance(gps_data.at("HDOP"), 1.7);
        msg.pose.covariance[0] = covariance[0]; // variance in x
        msg.pose.covariance[7] = covariance[4]; // variance in y
        msg.pose.covariance[14] = covariance[8]; // variance in z

        // Publish the message
        publisher_gps_.publish(msg);
    }

    // Function to publish sound speed data
    void publishSoundSpeed(const std::map<std::string, double> &sos_data)
    {
        spurdog_acomms::Bar30SoundSpeed msg;
        // Set the message header
        msg.header.stamp = ros::Time(sos_data.at("timestamp"));
        msg.header.frame_id = "bar30"; // Set the frame_id for the Bar30SoundSpeed message

        // Set the sound speed data
        msg.water_temp = sos_data.at("BAR30_TEMP_C");
        msg.temp_sigma = 4.0; // Sigma from Bar30 documentation
        msg.pressure = sos_data.at("BAR30_PRES_KPA");
        msg.pressure_sigma = 20.0; // Sigma from Bar30 documentation
        msg.sound_speed = sos_data.at("BAR_SOS");

        // Publish the message
        publisher_sound_speed_.publish(msg);
    }

    // Function to publish string messages (this is a utility function for debugging)
    void publishString(const std::string &contents)
    {
        std_msgs::String msg;
        msg.data = contents;

        // Publish the message
        publisher_string_.publish(msg);
    }

    // Function to publish IMU messages (for navigator_ahrs)
    void publishNavigatorAHRS(const std::string &contents)
    {
        std::string clean_contents = trimUDPData(contents);

        // Parse the contents string into IMU message fields.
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

        if (imu_data.size() >= 21) // Check if we have enough data
        {
            // Assuming contents are formatted as follows (from vNavigatorAHRS.hpp):
            // "[0]timestamp, [1]compass_x, [2]compass_y, [3]compass_z, [4]mag_x, [5]mag_y,
            // [6]mag_z, [7]accel_x, [8]accel_y, [9]accel_z, [10]gyro_x, [11]gyro_y, [12]gyro_z,
            // [13]roll, [14]pitch, [15]yaw, [16]heading, [17]quat_w, [18]quat_x, [19]quat_y, [20]quat_z"

            // Set the message header
            msg.header.stamp = convertUDPTimestamp2ROS("Navigator", imu_data[0]); //verified
            msg.header.frame_id = "navigator_ahrs"; // Set the frame_id for the IMU message

            // Set the orientation
            Quaternion q = rpyToQuaternion(imu_data[13], imu_data[14], imu_data[16],false);
            msg.orientation.x = q.x;
            msg.orientation.y = q.y;
            msg.orientation.z = q.z;
            msg.orientation.w = q.w;

            // Set the angular velocity
            msg.angular_velocity.x = imu_data[10];
            msg.angular_velocity.y = imu_data[11];
            msg.angular_velocity.z = imu_data[12];
            // Set the linear acceleration
            msg.linear_acceleration.x = -imu_data[7];
            msg.linear_acceleration.y = -imu_data[8];
            msg.linear_acceleration.z = -imu_data[9];

            // Publish the message
            publisher_imu_.publish(msg);
        }
        else
        {
            ROS_WARN("Navigator data does not have the required 21 fields. Data size: %zu", imu_data.size());
        }
    }

    // Function to publish IMU messages (for cv7_ahrs)
    void publishCV7AHRS(const std::string &contents)
    {
        std::string clean_contents = trimUDPData(contents);

        // Parse the contents string into IMU message fields.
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

        if (imu_data.size() >= 18) // Check if we have enough data
        {
            // Assumes the contents are formatted as follows (from vCV7AHRS.hpp):
            // "[0]timestamp, [1]mag_x, [2]mag_y, [3]mag_z,
            // [4]accel_x, [5]accel_y, [6]accel_z, [7]gyro_x, [8]gyro_y, [9]gyro_z,
            // [10]roll, [11]pitch, [12]yaw, [13]heading, [14]quat_w, [15]quat_x, [16]quat_y, [17]quat_z"

            // Set the message header
            msg.header.stamp = convertUDPTimestamp2ROS("CV7", imu_data[0]); //verified
            msg.header.frame_id = "cv7_ahrs"; // Set the frame_id for the IMU message

            // Set the orientation from rpy
            Quaternion q = rpyToQuaternion(imu_data[10], imu_data[11], imu_data[13],false); // 26JUN change from yaw to heading
            msg.orientation.x = q.x;
            msg.orientation.y = q.y;
            msg.orientation.z = q.z;
            msg.orientation.w = q.w;

            // Set the angular velocity
            msg.angular_velocity.x = imu_data[7];
            msg.angular_velocity.y = imu_data[8];
            msg.angular_velocity.z = imu_data[9];

            // Set the linear acceleration
            msg.linear_acceleration.x = -imu_data[4];
            msg.linear_acceleration.y = -imu_data[5];
            msg.linear_acceleration.z = -imu_data[6];

            // Publish the message
            publisher_imu_.publish(msg);
        }
        else
        {
            ROS_WARN("CV7 data does not have the required 18 fields. Data size: %zu", imu_data.size());
        }
    }

    // Function to publish DVL messages
    void publishDVPDX(const std::string &contents)
    {
        std::string clean_contents = trimUDPData(contents);

        // Parse the contents string into TwistStamped message fields.
        geometry_msgs::TwistStamped msg;
        std::istringstream ss(clean_contents);
        std::string item;
        std::vector<double> dvl_data;

        while (std::getline(ss, item, ','))
        {
            // If the item contains a $, skip it
            if (item.find('$') != std::string::npos || item.find('*') != std::string::npos || item.empty())
            {
                continue;
            } else {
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
        }
        if (dvl_data.size() >= 14)
        {
            // Assuming contents are formatted as follows (from vTracker650.hpp):
            // "[0]timesinceboot, [1]duT (in usec),
            // [2]AngelDeltaRoll(rad), [3]AngelDeltaPitch(rad), [4]AngelDeltaYaw(rad),
            // [5]DeltaX(m), [6]DeltaY(m), [7]DeltaZ(m),
            // [8]latestConfidence(0-100), [9] systemMode,
            // [10]pitch(deg), [11]roll(deg),
            // [12]standoff(m), [13]valid

            // Process the DVL data
            double duTsec = dvl_data[1] / 1000000; // Convert from microseconds to seconds

            // Convert deltas to linear velocities (m/s)
            double vx = dvl_data[5] / duTsec;
            double vy = dvl_data[6] / duTsec;
            double vz = dvl_data[7] / duTsec;

            // Convert the angles to rad (degrees to radians)
            double roll = dvl_data[10] * (M_PI / 180);
            double pitch = dvl_data[9] * (M_PI / 180);
            double yaw = 0.0; // Assuming yaw is not provided in the DVL PDx data

            // Angular velocities are not reported in the DVL PDx data, so we set them to 0
            double vroll = 0.0;
            double vpitch = 0.0;
            double vyaw = 0.0;

            //  Construct the message header
            msg.header.stamp = convertUDPTimestamp2ROS("DVL",dvl_data[0]);
            msg.header.frame_id = "dvl"; // Set the frame_id for the TwistStamped message

            // Set the linear velocity
            msg.twist.linear.x = vx;
            msg.twist.linear.y = vy;
            msg.twist.linear.z = vz;

            // Set the angular velocity
            msg.twist.angular.x = vroll;
            msg.twist.angular.y = vpitch;
            msg.twist.angular.z = vyaw;

            // Publish the message
            publisher_dvpdx_.publish(msg);
        }
        else
        {
            ROS_WARN("DVL PDx data does not have the required 14 fields. Data size: %zu", dvl_data.size());
            return;
        }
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
            subscriber_ = nh.subscribe<geometry_msgs::PoseWithCovarianceStamped>(topic, 10, &ROSToUDPPublisher::callbackNAV_EST, this);
            ROS_INFO("Subscribed to ROS topic: %s", topic.c_str());

        } else if (topic == "led_command") {
            subscriber_ = nh.subscribe<std_msgs::String>(topic, 10, &ROSToUDPPublisher::callbackLED, this);
            ROS_INFO("Subscribed to ROS topic: %s", topic.c_str());

        } else if (topic == "modem/ping_reply") {
            subscriber_ = nh.subscribe<ros_acomms_msgs::PingReply>(topic, 10, &ROSToUDPPublisher::callbackPingReply, this);
            ROS_INFO("Subscribed to ROS topic: %s", topic.c_str());

        } else if (topic == "comms_cycle_status") {
            subscriber_ = nh.subscribe<spurdog_acomms::AcommsCycleStatus>(topic, 10, &ROSToUDPPublisher::callbackAcommsCycleStatus, this);
            ROS_INFO("Subscribed to ROS topic: %s", topic.c_str());

        } else if (topic == "received_signal_stats"){
            subscriber_ = nh.subscribe<spurdog_acomms::ReceivedSignalStats>(topic, 10, &ROSToUDPPublisher::callbackReceivedSignalStats, this);
            ROS_INFO("Subscribed to ROS topic: %s", topic.c_str());

        } else if (topic == "landmark_stats/all") {
            subscriber_ = nh.subscribe<spurdog_acomms::LandmarkStats>(topic, 10, &ROSToUDPPublisher::callbackLandmarkStats, this);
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
            while (ros::ok())
            {
                ros::spinOnce();
            }
        }

private:
    ros::Subscriber subscriber_; // Subscriber to the ROS topic
    SocketBroker socket_broker; // Instance of your SocketBroker

    // TODO: Method to convert a 6x6 covariance matrix to a 2D ellipse of one standard deviation, outputtin [SMAJ, SMAX, Angle]
    std::vector<double> xyvarianceToEllipse(const boost::array<double, 2> &variances)
    {
        // Placeholder for covariance to ellipse conversion logic
        // This function should return a vector containing the semi-major axis (SMAJ), semi-minor axis (SMIN), and angle of rotation
        std::vector<double> ellipse_params(3, 0.0);
        // Implement the conversion logic here
        return ellipse_params;
    }

    // TODO: Test this function
    void callbackNAV_EST(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr &msg)
    {
        // Extract the position and variance from the message
        double x = msg->pose.pose.position.x;
        double y = msg->pose.pose.position.y;
        boost::array<double, 2> diagonals = {msg->pose.covariance[0], msg->pose.covariance[7]};

        // Convert the 2D covariance to an ellipse of one standard deviation
        std::vector<double> ellipse_params = xyvarianceToEllipse(diagonals);

        // Log the ellipse parameters
        ROS_INFO("Ellipse parameters: SMAJ = %f, SMIN = %f, Angle = %f", ellipse_params[0], ellipse_params[1], ellipse_params[2]);
        // Construct the UDP message
        // |NAV_X_EST=x|NAV_Y_EST=y|NAV_ERR_EST=[SMAJ,SMIN,ANGLE]

        std::ostringstream oss;
        oss << "<NAV_X_EST=" << std::fixed << std::setprecision(3) << x << ">"
            << "<NAV_Y_EST=" << std::fixed << std::setprecision(3) << y << ">"
            << "<NAV_ERR_EST=" << ellipse_params[0] << "," << ellipse_params[1] << "," << ellipse_params[2] << ">";
        std::string udp_message = oss.str();

        // Log the UDP message
        ROS_INFO("Constructed UDP message: %s", udp_message.c_str());
        // Send the UDP message
        socket_broker.send(udp_message);
        ROS_INFO("Sent UDP message: %s", udp_message.c_str());
    }

    void callbackLED(const std_msgs::String::ConstPtr &msg)
    {
        std::string led_command = msg->data;
        std::string udp_message = "<LED_COLOR_UPDATE_EXT=" + led_command + ">";
        socket_broker.send(udp_message);
        //ROS_INFO("Sent UDP message: %s", udp_message.c_str());
    }

    void callbackPingReply(const ros_acomms_msgs::PingReply::ConstPtr &msg)
    {
        // Extract fields from the PingReply message
        int src = msg->src;
        int dest = msg->dest;
        double owtt = msg->owtt; // One-way travel time in seconds

        // Extract fields from included CST message
        double toa_sec = msg->cst.toa.sec + msg->cst.toa.nsec / 1e9; // Convert to seconds
        double dop = msg->cst.dop;
        double snr_in = msg->cst.snr_in;
        double snr_out = msg->cst.snr_out;
        double noise = msg->cst.noise;

        // Construct the UDP message
        std::ostringstream oss;
        oss << "<ACOMMS_RANGE=";
        oss << "timestamp="<< std::setprecision(15) << toa_sec << ","; // Note: full precision for timestamp
        oss << "ping_src=" << src << ",";
        oss << "ping_dest=" << dest << ",";
        oss << "owtt=" << std::setprecision(15) << owtt << ","; // Note: full precision for timestamp
        oss << "snr_in=" << std::fixed << std::setprecision(4) << snr_in << ",";
        oss << "snr_out=" << std::fixed << std::setprecision(4) << snr_out << ",";
        oss << "dop=" << std::fixed << std::setprecision(4) << dop << ",";
        oss << "rss=" << std::fixed << std::setprecision(4) << noise;
        std::string udp_message = oss.str();

        socket_broker.send(udp_message);
        //ROS_INFO("Sent UDP message: %s", udp_message.c_str());
    }

    void callbackAcommsCycleStatus(const spurdog_acomms::AcommsCycleStatus::ConstPtr &msg)
    {
        // Extract fields from the AcommsCycleStatus message
        ros::Time status_timestamp = msg->header.stamp;
        uint16_t cycle_id = msg->header.seq;
        uint16_t pings_attempted = msg->pings_attempted;
        uint16_t pings_successful = msg->pings_successful;
        float pings_pct_successful = msg->pings_pct_successful;
        float min_range = msg->min_range;
        float max_range = msg->max_range;
        ros::Time last_range_timestamp = msg->last_range_timestamp;
        ros::Duration last_range_interval = msg->last_range_interval;
        uint8_t last_range_target = msg->last_range_target;
        float last_range_distance = msg->last_range_distance;

        std::ostringstream oss;
        oss << "<ACOMMS_CYCLE_STATUS=";

        // Timestamp and cycle ID
        oss << std::setprecision(15) << "timestamp=" << status_timestamp.toSec() << ",";
        oss << "seq=" << cycle_id << ",";
        // Pings attempted, successful, and percentage successful
        oss << "pings_attempted=" << pings_attempted << ",";
        oss << "pings_successful=" << pings_successful << ",";
        oss << "pings_pct_successful=" << std::fixed << std::setprecision(2) << pings_pct_successful << ",";
        // Min and max range
        oss << "min_range=" << std::fixed << std::setprecision(4) << min_range << ",";
        oss << "max_range=" << std::fixed << std::setprecision(4) << max_range << ",";
        // Last range timestamp and interval
        oss << "last_range_timestamp=" << std::setprecision(15) << last_range_timestamp.toSec() << ",";
        oss << "last_range_interval=" << std::setprecision(15) << last_range_interval.toSec() << ",";
        // Last range target and distance
        oss << "last_range_target=" << static_cast<int>(last_range_target) << ",";
        oss << "last_range_distance=" << std::fixed << std::setprecision(4) << last_range_distance;
        oss << ">";
        std::string udp_message = oss.str();

        // Log and send
        socket_broker.send(udp_message);
        //ROS_INFO("Sent UDP message: %s", udp_message.c_str());
    }

    void callbackReceivedSignalStats(const spurdog_acomms::ReceivedSignalStats::ConstPtr &msg)
    {
        // Extract fields from the ReceivedSignalStats message
        // Header header
        // # Acomms Header Info
        // time toa
        // int16 src
        // int16 dest
        // string signal_type
        // int32 carrier
        // int32 bandwidth
        // int8 rate_num
        // string packet_type
        // # Selected CST Data (always filled)
        // uint16 mfd_peak
        // int16 mfd_pow
        // int16 mfd_ratio
        // int16 mfd_spl
        // int16 snr_rss
        // float32 snr_in
        // float32 snr_out
        // float32 mse
        // float32 dop
        // int16 noise
        // # Selected Range Data (0 if not a range packet)
        // int8 tx_level
        // float32 owtt
        // float32 tat

        // Extract the fields
        ros::Time status_timestamp = msg->header.stamp;
        uint16_t range_id = msg->header.seq;
        int16_t src = msg->src;
        int16_t dest = msg->dest;
        std::string signal_type = msg->signal_type;
        int32_t carrier = msg->carrier;
        int32_t bandwidth = msg->bandwidth;
        int8_t rate_num = msg->rate_num;
        std::string packet_type = msg->packet_type;
        uint16_t mfd_peak = msg->mfd_peak;
        int16_t mfd_pow = msg->mfd_pow;
        int16_t mfd_ratio = msg->mfd_ratio;
        int16_t mfd_spl = msg->mfd_spl;
        int16_t snr_rss = msg->snr_rss;
        float snr_in = msg->snr_in;
        float snr_out = msg->snr_out;
        float mse = msg->mse;
        float dop = msg->dop;
        int16_t noise = msg->noise;
        int8_t tx_level = msg->tx_level;
        float owtt = msg->owtt; // One-way travel time in seconds
        float tat = msg->tat; // Two-way travel time in seconds

        // Construct the UDP message
        std::ostringstream oss;
        oss << "<RCV_SIGNAL_STATS=";
        oss << "timestamp=" << std::setprecision(15) << status_timestamp.toSec() << ",";
        oss << "range_id=" << range_id << ",";
        oss << "src=" << src << ",";
        oss << "dest=" << dest << ",";
        oss << "signal_type=" << signal_type << ",";
        oss << "carrier=" << carrier << ",";
        oss << "bandwidth=" << bandwidth << ",";
        oss << "rate_num=" << static_cast<int>(rate_num) << ",";
        oss << "packet_type=" << packet_type << ",";
        oss << "mfd_peak=" << mfd_peak << ",";
        oss << "mfd_pow=" << mfd_pow << ",";
        oss << "mfd_ratio=" << mfd_ratio << ",";
        oss << "mfd_spl=" << mfd_spl << ",";
        oss << "snr_rss=" << snr_rss << ",";
        oss << "snr_in=" << std::fixed << std::setprecision(4) << snr_in << ",";
        oss << "snr_out=" << std::fixed << std::setprecision(4) << snr_out << ",";
        oss << "mse=" << std::fixed << std::setprecision(4) << mse << ",";
        oss << "dop=" << std::fixed << std::setprecision(4) << dop << ",";
        oss << "noise=" << noise << ",";
        oss << "tx_level=" << static_cast<int>(tx_level) << ",";
        oss << "owtt=" << std::fixed << std::setprecision(4) << owtt << ",";
        oss << "tat=" << std::fixed << std::setprecision(4) << tat << ">";
        std::string udp_message = oss.str();

        // Send the UDP message
        socket_broker.send(udp_message);
    }

    void callbackLandmarkStats(const spurdog_acomms::LandmarkStats::ConstPtr &msg)
    {
        // Extract fields from the LandmarkStats message
        std::string landmark_name = msg->landmark_name;
        int16_t landmark_src = msg->landmark_src;
        uint32_t pings_sent = msg->pings_sent_to_landmark;
        uint32_t replies_received = msg->ping_replies_received;
        float success_rate = msg->success_rate_percent;
        float recent_success = msg->recent_success_rate_percent;
        float last_snr_in = msg->last_snr_in;
        float last_snr_out = msg->last_snr_out;
        float last_range = msg->last_range_meters;
        double last_ping_time = msg->last_successful_ping_time.toSec();
        double time_since_reply = msg->time_since_last_reply.toSec();
        bool is_responsive = msg->is_responsive;
        
        // Construct UDP message for alog
        std::ostringstream oss;
        oss << "<LANDMARK_STATS_" << landmark_name << "=";
        oss << "src=" << landmark_src << ",";
        oss << "pings_sent=" << pings_sent << ",";
        oss << "replies=" << replies_received << ",";
        oss << "success_rate=" << std::fixed << std::setprecision(2) << success_rate << ",";
        oss << "recent_success=" << std::fixed << std::setprecision(2) << recent_success << ",";
        oss << "last_snr_in=" << std::fixed << std::setprecision(2) << last_snr_in << ",";
        oss << "last_snr_out=" << std::fixed << std::setprecision(2) << last_snr_out << ",";
        oss << "last_range=" << std::fixed << std::setprecision(3) << last_range << ",";
        oss << "time_since_reply=" << std::fixed << std::setprecision(2) << time_since_reply << ",";
        oss << "responsive=" << (is_responsive ? "true" : "false");
        oss << ">";
        
        socket_broker.send(oss.str());
    }
};

// Main Node Function
int main(int argc, char **argv)
{
    ros::init(argc, argv, "udp2ros");
    ros::NodeHandle nh;
    int moos_sleep_time_ms = 5;
    int ahrs_sleep_time_ms = 5;
    int cv7_sleep_time_ms = 5;
    int dvl_sleep_time_ms = 5;

    // Create UDPToROSPublisher instances for each set of MOOSDB fields
    UDPToROSPublisher pub_moosdb(nh, "192.168.10.255", 9100, moos_sleep_time_ms, "moosdb", ""); // Note: this transmits several ros topics
    UDPToROSPublisher pub_nav_ahrs(nh, "192.168.10.255", 9101, ahrs_sleep_time_ms, "navigator_ahrs", "navigator_ahrs");
    UDPToROSPublisher pub_dvl_pdx(nh, "192.168.10.255", 9102, dvl_sleep_time_ms, "dvl_pdx", "dvl_pdx");
    UDPToROSPublisher pub_nav_cv7(nh, "192.168.10.255", 9104, cv7_sleep_time_ms, "cv7_ahrs", "cv7_ahrs");

    // Create ROSToUDPPublisher instances for each ROS message type
    ROSToUDPPublisher pub_led(nh, "led_command", "192.168.10.255", 9105);
    ROSToUDPPublisher pub_acomms_range(nh, "modem/ping_reply","192.168.10.255", 9105);
    ROSToUDPPublisher pub_acomms_status(nh, "comms_cycle_status","192.168.10.255", 9105);
    ROSToUDPPublisher pub_signal_stats(nh, "received_signal_stats","192.168.10.255", 9105);
    ROSToUDPPublisher pub_landmark_stats(nh, "landmark_stats/all","192.168.10.255", 9105);
    // TODO: Add a publisher for NAV_EST topic once estimators are available

    // Run each publisher in its own thread
    std::thread t1([&]()
        { pub_moosdb.run(); });
    std::thread t2([&]()
        { pub_nav_ahrs.run(); });
    std::thread t3([&]()
        { pub_nav_cv7.run(); });
    std::thread t4([&]()
        { pub_dvl_pdx.run(); });
    std::thread t5([&]()
        { pub_led.run(); });
    std::thread t6([&]()
        { pub_acomms_range.run(); });
    std::thread t7([&]()
        { pub_acomms_status.run(); });
    std::thread t8([&]()
        { pub_signal_stats.run(); });
    std::thread t9([&]()
        { pub_landmark_stats.run(); });

    // Join other threads here
    t1.join();
    t2.join();
    t3.join();
    t4.join();
    t5.join();
    t6.join();
    t7.join();
    t8.join();
    t9.join();

    return 0;
}