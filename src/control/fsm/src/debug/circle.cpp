
#include <ros/ros.h>
#include <quadrotor_msgs/PositionCommand.h>
#include <vector>
#include <queue>
#include <iostream>
#include "circleHelper.hpp"
#include <geometry_msgs/Vector3Stamped.h>
#include <nav_msgs/Odometry.h>
#include <eigen3/Eigen/Dense>
#include <std_srvs/SetBool.h>
#define PI 3.1415926

double pole_x_1;
double pole_y_1;
double pole_z_1;

bool pole_1_flag = false;

double pole_x_2;
double pole_y_2;
double pole_z_2;

bool pole_2_flag = false;

double last_time;

struct odometry
{
    double x;
    double y;
    double z;
    double yaw;
    double time;
};

odometry global_odom;
double fromQuaternion2yaw(Eigen::Quaterniond q)
{
    double yaw = atan2(2 * (q.x() * q.y() + q.w() * q.z()), q.w() * q.w() + q.x() * q.x() - q.y() * q.y() - q.z() * q.z());
    return yaw;
}
std::queue<odometry> pose;

void publishPoint(traj_point point, ros::Publisher chatter_pub)
{
    quadrotor_msgs::PositionCommand msg;
    msg.header.stamp = ros::Time::now();
    msg.header.frame_id = "traj";
    msg.position.x = point.pos_x;
    msg.position.y = point.pos_y;
    msg.position.z = point.pos_z;
    msg.velocity.x = point.vel_x;
    msg.velocity.y = point.vel_y;
    msg.velocity.z = point.vel_z;
    msg.yaw = point.yaw;
    msg.yaw_dot = point.yaw_rate;
    // ROS_INFO("MOVE TO: %f, %f, %f", msg.position.x, msg.position.y, msg.position.z);
    chatter_pub.publish(msg);
    return;
}

void publishPoint(double pos_x, double pos_y, double pos_z, double yaw, ros::Publisher chatter_pub)
{
    quadrotor_msgs::PositionCommand msg;
    msg.header.stamp = ros::Time::now();
    msg.header.frame_id = "traj";
    msg.position.x = pos_x;
    msg.position.y = pos_y;
    msg.position.z = pos_z;
    msg.velocity.y = 0;
    msg.velocity.z = 0;
    msg.yaw = yaw;
    msg.yaw_dot = 0;
    ROS_INFO("MOVE TO: %f, %f, %f", pos_x, pos_y, pos_z);
    chatter_pub.publish(msg);
    return;
}

void poleCallback(const geometry_msgs::Vector3Stamped::ConstPtr &msg)
{
    // ROS_INFO("enter pole");
    ros::Time _time = msg->header.stamp;
    double pole_time = _time.toSec();
    ROS_INFO("time : %lf", pole_time);
    ROS_INFO("last time : %lf", last_time);
    if (pole_time == last_time)
    {
        pole_2_flag = false;
        ROS_INFO("msg 2 x: %f , z: %f", msg->vector.x, msg->vector.z);
        last_time = pole_time;
        if (global_odom.x + (msg->vector.z + 0.07) * cos(global_odom.yaw) + (msg->vector.x) * sin(global_odom.yaw) > 3)
            return;
        if (global_odom.x + (msg->vector.z + 0.07) * cos(global_odom.yaw) + (msg->vector.x) * sin(global_odom.yaw) < 0.3)
            return;
        if (global_odom.y + (msg->vector.z + 0.07) * sin(global_odom.yaw) - (msg->vector.x) * cos(global_odom.yaw) < -3)
            return;
        if (global_odom.y + (msg->vector.z + 0.07) * sin(global_odom.yaw) - (msg->vector.x) * cos(global_odom.yaw) > 3)
            return;
        pole_x_2 = global_odom.x + (msg->vector.z + 0.07) * cos(global_odom.yaw) + (msg->vector.x) * sin(global_odom.yaw);
        pole_y_2 = global_odom.y + (msg->vector.z + 0.07) * sin(global_odom.yaw) - (msg->vector.x) * cos(global_odom.yaw);
        pole_z_2 = 1.0;

        ROS_INFO("pole 2 x: %f , y: %f", pole_x_2, pole_y_2);
        pole_2_flag = true;
    }
    else
    {
        pole_1_flag = false;
        ROS_INFO("msg 1 x: %f , z: %f", msg->vector.x, msg->vector.z);
        last_time = pole_time;
        if (global_odom.x + (msg->vector.z + 0.07) * cos(global_odom.yaw) + (msg->vector.x) * sin(global_odom.yaw) > 3)
            return;
        if (global_odom.x + (msg->vector.z + 0.07) * cos(global_odom.yaw) + (msg->vector.x) * sin(global_odom.yaw) < 0.3)
            return;
        if (global_odom.y + (msg->vector.z + 0.07) * sin(global_odom.yaw) - (msg->vector.x) * cos(global_odom.yaw) < -3)
            return;
        if (global_odom.y + (msg->vector.z + 0.07) * sin(global_odom.yaw) - (msg->vector.x) * cos(global_odom.yaw) > 3)
            return;
        pole_x_1 = global_odom.x + (msg->vector.z + 0.07) * cos(global_odom.yaw) + (msg->vector.x) * sin(global_odom.yaw);
        pole_y_1 = global_odom.y + (msg->vector.z + 0.07) * sin(global_odom.yaw) - (msg->vector.x) * cos(global_odom.yaw);
        pole_z_1 = 1.0;

        ROS_INFO("pole 1 x: %f , y: %f", pole_x_1, pole_y_1);
        pole_1_flag = true;
    }

    odometry curOdom;

    // while (!pose.empty())
    // {
    //     if (pole_time < pose.front().time)
    //     {
    //         curOdom = pose.front();
    //         pose.pop();
    //     }
    //     else
    //     {
    //         pole_x = curOdom.x + msg->vector.z - 0.07;
    //         pole_y = curOdom.y - msg->vector.y;
    //         pole_z = 1.0;
    //         ROS_INFO("CUR POSE X: %f, Y: %f, Z: %f", curOdom.x, curOdom.y, curOdom.z);
    //         ROS_INFO("pole pose X: %f, Y: %f, Z: %f", msg->vector.x, msg->vector.y, msg->vector.z);
    //         ROS_INFO("X: %f, Y: %f, Z: %f", pole_x, pole_y, pole_z);
    //         break;
    //     }
    // }

    // ROS_INFO("CUR POSE X: %f, Y: %f, Z: %f", global_odom.x, global_odom.y, global_odom.z);
    // ROS_INFO("pole pose X: %f, Y: %f, Z: %f", msg->vector.x, msg->vector.y, msg->vector.z);
    // ROS_INFO("X: %f, Y: %f, Z: %f", pole_x, pole_y, pole_z);
    return;
}

void odomCallback(const nav_msgs::Odometry::ConstPtr &msg)
{
    // ROS_INFO("enter odom");
    odometry odom;
    odom.x = msg->pose.pose.position.x;
    odom.y = msg->pose.pose.position.y;
    odom.z = msg->pose.pose.position.z;
    odom.yaw = fromQuaternion2yaw(Eigen::Quaterniond(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x, msg->pose.pose.orientation.y, msg->pose.pose.orientation.z));
    // ROS_INFO("ODOM X: %f, Y: %f, Z: %f", odom.x, odom.y, odom.z);
    ros::Time _time = msg->header.stamp;
    odom.time = _time.toSec();
    // pose.push(odom);
    global_odom.x = msg->pose.pose.position.x;
    global_odom.y = msg->pose.pose.position.y;
    global_odom.z = msg->pose.pose.position.z;
    global_odom.yaw = fromQuaternion2yaw(Eigen::Quaterniond(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x, msg->pose.pose.orientation.y, msg->pose.pose.orientation.z));
}

int main(int argc, char **argv)
{
    int sampling_rate = 10;
    float time = 5;
    double timeCircle = 25;
    ros::init(argc, argv, "test");
    double poleX_1;
    double poleY_1;
    double poleZ_1;
    double poleX_2;
    double poleY_2;
    double poleZ_2;

    ros::NodeHandle n;
    ros::Publisher chatter_pub = n.advertise<quadrotor_msgs::PositionCommand>("/icarus/cmd/traj", 1000);
    ros::Subscriber pole_sub = n.subscribe("/pole", 1000, poleCallback);
    ros::Subscriber odom_sub = n.subscribe("/mavros/acfly_slam_sensor/odom", 1000, odomCallback);
    ros::ServiceClient client = n.serviceClient<std_srvs::SetBool>("/switch_DecPole");
    std_srvs::SetBool srv;
    ros::Rate loop_rate(sampling_rate);
    float height = 1.0;
    circleHelper circleTraj;
    for (int i = 0; i < static_cast<int>(time) * sampling_rate; i++)
    {

        ros::spinOnce();
        loop_rate.sleep();
    }

    for (int i = 0; i < static_cast<int>(time) * sampling_rate; i++)
    {
        publishPoint(0, 0, height, 0, chatter_pub);
        ros::spinOnce();
        loop_rate.sleep();
    }

    for (int i = 0; i < static_cast<int>(time) * sampling_rate; i++)
    {
        publishPoint(0, 0, height, -PI / 4, chatter_pub);
        ros::spinOnce();
        loop_rate.sleep();
    }

    srv.request.data = true;
    client.call(srv);

    for (int i = 0; i < static_cast<int>(time) * sampling_rate; i++)
    {
        publishPoint(0, 0, height, -PI / 4, chatter_pub);
        ros::spinOnce();
        loop_rate.sleep();
    }

    if (pole_1_flag && pole_2_flag)
    {
        ROS_INFO("pole1: X: %f, Y: %f, Z: %f", pole_x_1, pole_y_1, pole_z_1);
        ROS_INFO("pole2: X: %f, Y: %f, Z: %f", pole_x_2, pole_y_2, pole_z_2);
        srv.request.data = false;
        client.call(srv);
    }
    else
    {
        ROS_INFO("no pole!");
        srv.request.data = false;
        client.call(srv);
        return 0;
    }

    if (pole_x_1 < pole_x_2)
    {
        poleX_1 = pole_x_1;
        poleY_1 = pole_y_1;
        poleZ_1 = pole_z_1;
        poleX_2 = pole_x_2;
        poleY_2 = pole_y_2;
        poleZ_2 = pole_z_2;
    }
    else
    {
        poleX_1 = pole_x_2;
        poleY_1 = pole_y_2;
        poleZ_1 = pole_z_2;
        poleX_2 = pole_x_1;
        poleY_2 = pole_y_1;
        poleZ_2 = pole_z_1;
    }

    for (int i = 0; i < static_cast<int>(10) * sampling_rate; i++)
    {
        publishPoint(0, 0, height, -PI / 4, chatter_pub);
        ros::spinOnce();
        loop_rate.sleep();
    }

    circleTraj.generateTraj(Eigen::Vector3d(poleX_1, poleY_1, poleZ_1), 0.7, timeCircle, sampling_rate, true, 1);

    for (int i = 0; i < static_cast<int>(time) * sampling_rate; i++)
    {
        publishPoint(poleX_1 - 0.7, poleY_1 / 2, poleZ_1, 0, chatter_pub);
        ros::spinOnce();
        loop_rate.sleep();
    }

    for (int i = 0; i < static_cast<int>(time) * sampling_rate; i++)
    {
        publishPoint(poleX_1 - 0.7, poleY_1, poleZ_1, 0, chatter_pub);
        ros::spinOnce();
        loop_rate.sleep();
    }

    for (int i = 0; i < circleTraj.traj.size(); i++)
    {
        publishPoint(circleTraj.traj[i], chatter_pub);
        ros::spinOnce();
        loop_rate.sleep();
    }
    publishPoint(poleX_1 - 0.6, poleY_1, poleZ_1, 0, chatter_pub);

    for (int i = 0; i < static_cast<int>(time) * sampling_rate; i++)
    {
        publishPoint(poleX_1 - 0.7, poleY_1 + 1.0, poleZ_1, 0, chatter_pub);
        ros::spinOnce();
        loop_rate.sleep();
    }
    circleTraj.generateTraj(Eigen::Vector3d(poleX_2, poleY_2, poleZ_2), 0.7, timeCircle, sampling_rate, false, 1);

    for (int i = 0; i < static_cast<int>(time) * sampling_rate; i++)
    {
        publishPoint(poleX_2 - 0.7, poleY_2, poleZ_2, 0, chatter_pub);
        ros::spinOnce();
        loop_rate.sleep();
    }

    for (int i = 0; i < circleTraj.traj.size(); i++)
    {
        publishPoint(circleTraj.traj[i], chatter_pub);
        ros::spinOnce();
        loop_rate.sleep();
    }

    for (int i = 0; i < static_cast<int>(time) * sampling_rate; i++)
    {
        publishPoint(poleX_2 - 0.7, poleY_2, poleZ_2, 0, chatter_pub);
        ros::spinOnce();
        loop_rate.sleep();
    }

    for (int i = 0; i < static_cast<int>(time) * sampling_rate * 2; i++)
    {
        publishPoint(0, 0, height, 0, chatter_pub);
        ros::spinOnce();
        loop_rate.sleep();
    }

    for (int i = 0; i < static_cast<int>(time) * sampling_rate; i++)
    {
        publishPoint(0, 0, 0, 0, chatter_pub);
        ros::spinOnce();
        loop_rate.sleep();
    }

    return 0;
}
// %EndTag(FULLTEXT)%