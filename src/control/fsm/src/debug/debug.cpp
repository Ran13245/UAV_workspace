#include "ros/ros.h"
#include "mavros_msgs/CommandSetMode.h"
#include "mavros_msgs/CommandBool.h"
#include "mavros_msgs/CommandTakeoffLocal.h"
#include <mavros_msgs/State.h>
#include <geometry_msgs/TwistStamped.h>
#include <mavros_msgs/PositionTarget.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>
#include <eigen3/Eigen/Dense>
#include "math.h"
#include "glog/logging.h"
nav_msgs::Odometry Odom;
mavros_msgs::State current_state;
double PI = 3.1415926;
double target_x = 0;
double target_y = 0;
double target_z = 0.8;
double target_yaw = 0;
double Kp = 1.1;

void state_cb(const mavros_msgs::State::ConstPtr &msg)
{
    current_state = *msg;
}

void odom_cb(const nav_msgs::Odometry::ConstPtr &msg)
{

    Odom = *msg;
}

    double fromQuaternion2yaw(Eigen::Quaterniond q)
    {
        double yaw = atan2(2 * (q.x() * q.y() + q.w() * q.z()), q.w() * q.w() + q.x() * q.x() - q.y() * q.y() - q.z() * q.z());
        return yaw;
    }

void initLog()
{
    google::InitGoogleLogging("do");
    google::SetLogDestination(google::GLOG_INFO, "/Code/logs/");
    google::SetStderrLogging(google::GLOG_WARNING);
    google::SetLogFilenameExtension("log_");
    FLAGS_colorlogtostderr = true;          // Set log color
    FLAGS_logbufsecs = 0;                   // Set log output speed(s)
    FLAGS_max_log_size = 1024;              // Set max log file size
    FLAGS_stop_logging_if_full_disk = true; // If disk is full
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "debug");
    initLog();
    ros::NodeHandle n;
    ros::Publisher vel_pub = n.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 10);
    ros::Subscriber state_sub = n.subscribe<mavros_msgs::State>("/mavros/state", 10, state_cb);
    ros::Subscriber odom_sub = n.subscribe<nav_msgs::Odometry>("/mavros/acfly_slam_sensor/odom", 1000, odom_cb);
    ros::ServiceClient set_mode_client = n.serviceClient<mavros_msgs::CommandSetMode>("/mavros/cmd/set_mode");
    ros::ServiceClient arming_client = n.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");

    ros::Rate rate(10.0);

    // wait for FCU connection
    while (ros::ok() && !current_state.connected)
    {
        ros::spinOnce();
        rate.sleep();
    }

    mavros_msgs::CommandSetMode offb_set_mode;
    // srv_setmode.request.base_mode = 0;
    offb_set_mode.request.custom_mode = "OFFBOARD";
    set_mode_client.call(offb_set_mode);

    mavros_msgs::CommandBool arm_cmd;
    arm_cmd.request.value = true;
    arming_client.call(arm_cmd);

    mavros_msgs::PositionTarget msg;

    msg.coordinate_frame = 8;
    msg.type_mask = 1991;
    msg.header.stamp = ros::Time::now();
    msg.velocity.x = 0;
    msg.velocity.y = 0;
    msg.velocity.z = 0;
    msg.yaw_rate = 0;

    ros::Time last_request = ros::Time::now();
    while (ros::ok())
    {
        ros::spinOnce();
        // if (ros::Time::now().toSec() - last_request.toSec() > 5 && ros::Time::now().toSec() - last_request.toSec() < 8)
        // {
        //     msg.header.stamp = ros::Time::now();
        //     msg.velocity.x = 0;
        //     msg.velocity.y = 0;
        //     msg.velocity.z = 0.3;
        //     msg.yaw_rate = 0;
        //     LOG_EVERY_N(INFO, 5) << "REAL POSE---->  pos: (" << Odom.pose.pose.position.x << ", " << Odom.pose.pose.position.y << ", " << Odom.pose.pose.position.z << ") vel: ("
        //                          << Odom.twist.twist.linear.x << ", " << Odom.twist.twist.linear.y << ", " << Odom.twist.twist.linear.z << ")";
        //     LOG_EVERY_N(INFO, 5) << "CMD  VEL---->  vel: (" << msg.velocity.x << ", " << msg.velocity.y << ", " << msg.velocity.z << ")";
        // }
        // if (ros::Time::now().toSec() - last_request.toSec() > 8 && ros::Time::now().toSec() - last_request.toSec() < 11)
        // {
        //     msg.header.stamp = ros::Time::now();
        //     msg.velocity.x = 0.2;
        //     msg.velocity.y = 0;
        //     msg.velocity.z = 0;
        //     msg.yaw_rate = 0;
        //     LOG_EVERY_N(INFO, 5) << "REAL POSE---->  pos: (" << Odom.pose.pose.position.x << ", " << Odom.pose.pose.position.y << ", " << Odom.pose.pose.position.z << ") vel: ("
        //                          << Odom.twist.twist.linear.x << ", " << Odom.twist.twist.linear.y << ", " << Odom.twist.twist.linear.z << ")";
        //     LOG_EVERY_N(INFO, 5) << "CMD  VEL---->  vel: (" << msg.velocity.x << ", " << msg.velocity.y << ", " << msg.velocity.z << ")";
        // }
        // if (ros::Time::now().toSec() - last_request.toSec() > 11 && ros::Time::now().toSec() - last_request.toSec() < 14)
        // {
        //     msg.header.stamp = ros::Time::now();
        //     msg.velocity.x = -0.2;
        //     msg.velocity.y = 0;
        //     msg.velocity.z = 0;
        //     msg.yaw_rate = 0;
        //     LOG_EVERY_N(INFO, 5) << "REAL POSE---->  pos: (" << Odom.pose.pose.position.x << ", " << Odom.pose.pose.position.y << ", " << Odom.pose.pose.position.z << ") vel: ("
        //                          << Odom.twist.twist.linear.x << ", " << Odom.twist.twist.linear.y << ", " << Odom.twist.twist.linear.z << ")";
        //     LOG_EVERY_N(INFO, 5) << "CMD  VEL---->  vel: (" << msg.velocity.x << ", " << msg.velocity.y << ", " << msg.velocity.z << ")";
        // }
        // if (ros::Time::now().toSec() - last_request.toSec() > 14 && ros::Time::now().toSec() - last_request.toSec() < 17)
        // {
        //     msg.header.stamp = ros::Time::now();
        //     msg.velocity.x = 0.2;
        //     msg.velocity.y = 0;
        //     msg.velocity.z = 0;
        //     msg.yaw_rate = 0;
        //     LOG_EVERY_N(INFO, 5) << "REAL POSE---->  pos: (" << Odom.pose.pose.position.x << ", " << Odom.pose.pose.position.y << ", " << Odom.pose.pose.position.z << ") vel: ("
        //                          << Odom.twist.twist.linear.x << ", " << Odom.twist.twist.linear.y << ", " << Odom.twist.twist.linear.z << ")";
        //     LOG_EVERY_N(INFO, 5) << "CMD  VEL---->  vel: (" << msg.velocity.x << ", " << msg.velocity.y << ", " << msg.velocity.z << ")";
        // }
        // if (ros::Time::now().toSec() - last_request.toSec() > 17 && ros::Time::now().toSec() - last_request.toSec() < 21)
        // {
        //     msg.header.stamp = ros::Time::now();
        //     msg.velocity.x = -0.2;
        //     msg.velocity.y = 0;
        //     msg.velocity.z = 0;
        //     msg.yaw_rate = 0;
        //     LOG_EVERY_N(INFO, 5) << "REAL POSE---->  pos: (" << Odom.pose.pose.position.x << ", " << Odom.pose.pose.position.y << ", " << Odom.pose.pose.position.z << ") vel: ("
        //                          << Odom.twist.twist.linear.x << ", " << Odom.twist.twist.linear.y << ", " << Odom.twist.twist.linear.z << ")";
        //     LOG_EVERY_N(INFO, 5) << "CMD  VEL---->  vel: (" << msg.velocity.x << ", " << msg.velocity.y << ", " << msg.velocity.z << ")";
        // }
        msg.header.stamp = ros::Time::now();
        msg.velocity.x = Kp*(target_x - Odom.pose.pose.position.x);
        msg.velocity.y = Kp*(target_y - Odom.pose.pose.position.y);
        msg.velocity.z = Kp*(target_z - Odom.pose.pose.position.z);
        msg.yaw_rate = Kp*(target_yaw - fromQuaternion2yaw(Eigen::Quaterniond(Odom.pose.pose.orientation.w,Odom.pose.pose.orientation.x,Odom.pose.pose.orientation.y,Odom.pose.pose.orientation.z)));
        LOG_EVERY_N(INFO, 1) << "REAL POSE---->  pos: (" << Odom.pose.pose.position.x << ", " << Odom.pose.pose.position.y << ", " << Odom.pose.pose.position.z << ") vel: ("
                             << Odom.twist.twist.linear.x << ", " << Odom.twist.twist.linear.y << ", " << Odom.twist.twist.linear.z << ")";
        LOG_EVERY_N(INFO, 1) << "CMD  VEL---->  vel: (" << msg.velocity.x << ", " << msg.velocity.y << ", " << msg.velocity.z << ")";

        vel_pub.publish(msg);

        rate.sleep();
    }
}