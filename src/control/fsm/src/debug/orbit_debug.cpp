#include <ros/ros.h>
#include <iostream>
#include "orbit.h"
#include "std_srvs/SetBool.h"
#include "rosComm.hpp"

typedef Eigen::Vector3d iPos;
#ifndef PI
#define PI 3.1415926
#endif
void publishPoint(std::vector<traj_point> point, ros::Publisher chatter_pub, ros::Rate rate)
{
    quadrotor_msgs::PositionCommand msg;
    for (int i = 0; i < point.size(); i++)
    {
        msg.header.stamp = ros::Time::now();
        msg.header.frame_id = "traj";
        msg.position.x = point[i].pos_x;
        msg.position.y = point[i].pos_y;
        msg.position.z = point[i].pos_z;
        msg.velocity.x = point[i].vel_x;
        msg.velocity.y = point[i].vel_y;
        msg.velocity.z = point[i].vel_z;
        msg.acceleration.x = point[i].a_x;
        msg.acceleration.y = point[i].a_y;
        msg.acceleration.z = point[i].a_z;
        msg.yaw = point[i].yaw;
        msg.yaw_dot = point[i].yaw_rate;
        // ROS_INFO("MOVE TO: %f, %f, %f", msg.position.x, msg.position.y, msg.position.z);
        chatter_pub.publish(msg);
        ros::spinOnce();
        rate.sleep();
    }
    return;
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "test");
    ros::NodeHandle n;
    int sample_rate = 100;
    double height = 1.33;
    ros::Rate rate(sample_rate);
    ros::Publisher trajPub = n.advertise<quadrotor_msgs::PositionCommand>("/icarus/cmd/traj", 1000);
    Perceptor perceptor(n);
    orbit mOrbit(sample_rate);
    double x[5] = {2.0, 0.05, 1.05, 2.0, 0.5};
    double y[5] = {0, -2.25, -2.25, -2.25, -1.35};

    ROS_INFO("wait for boot command");
    while (!perceptor.is_boot && ros::ok())
    {
        ros::spinOnce();
        rate.sleep();
    }
    ros::Duration(3).sleep();
    ROS_INFO("\033[36m System launched! \033[0m");

    bool reverse;
    if (perceptor.number == 0)
        reverse = true;
    else if (perceptor.number == 1)
        reverse = false;
    else
        reverse = true;

    int mission = perceptor.missionID;

    double missionX1 = x[perceptor.target_1 - 1], missionY1 = y[perceptor.target_1 - 1];
    double missionX2 = x[perceptor.target_2 - 1], missionY2 = y[perceptor.target_2 - 1];

    mOrbit.take_off(height, 6);
    publishPoint(mOrbit.traj, trajPub, rate);
    mOrbit.hover(perceptor.getPos(), 5, perceptor.getYaw());
    publishPoint(mOrbit.traj, trajPub, rate);
    if (mission == 2)
    {
        mOrbit.generateLine(perceptor.getPos(), Eigen::Vector3d(0, 0, 0.7), 3, 0);
        publishPoint(mOrbit.traj, trajPub, rate);
        mOrbit.generateYaw(perceptor.getPos(), 3, -PI / 4, perceptor.getYaw());
        publishPoint(mOrbit.traj, trajPub, rate);

        perceptor.detect("circle");
        mOrbit.hover(perceptor.getPos(), 10, perceptor.getYaw());
        publishPoint(mOrbit.traj, trajPub, rate);
        perceptor.shut();

        double circle_x, circle_y;
        double circle_yaw;
        if (perceptor.getCircle(&circle_x, &circle_y, &circle_yaw))
        {
            ROS_INFO("circle pos: %f, %f, yaw: %f", circle_x, circle_y, circle_yaw);
            mOrbit.generateYaw(perceptor.getPos(), 2, circle_yaw, perceptor.getYaw());
            publishPoint(mOrbit.traj, trajPub, rate);
            mOrbit.generateLine(perceptor.getPos(), Eigen::Vector3d(circle_x, circle_y, height), 6, circle_yaw);
            publishPoint(mOrbit.traj, trajPub, rate);
            // mOrbit.generateLine(perceptor.getPos(), Eigen::Vector3d(0,0,1.33), 10, yaw);
            // publishPoint(mOrbit.traj, trajPub, rate);
            if (reverse)
                mOrbit.generateYaw(perceptor.getPos(), 3, circle_yaw + PI / 2, perceptor.getYaw());
            else
                mOrbit.generateYaw(perceptor.getPos(), 3, circle_yaw - PI / 2, perceptor.getYaw());
            publishPoint(mOrbit.traj, trajPub, rate);
            mOrbit.generateCircle(perceptor.getPos(), 0.56, perceptor.getYaw(), 10, reverse, 1);
            publishPoint(mOrbit.traj, trajPub, rate);

            mOrbit.generateYaw(Eigen::Vector3d(circle_x, circle_y, height), 3, circle_yaw, perceptor.getYaw());
            publishPoint(mOrbit.traj, trajPub, rate);
            mOrbit.hover(perceptor.getPos(), 2, perceptor.getYaw());
            publishPoint(mOrbit.traj, trajPub, rate);
            perceptor.detect("pole");
            mOrbit.hover(perceptor.getPos(), 8, perceptor.getYaw());
            publishPoint(mOrbit.traj, trajPub, rate);
            perceptor.shut();
            double pole_x, pole_y;
            ROS_INFO("dumping image");
            perceptor.dumpImage("/Code/image/");
            if (perceptor.getPole(&pole_x, &pole_y))
            {
                ROS_INFO("pole pos: %f, %f", pole_x, pole_y);
                mOrbit.generateLine(perceptor.getPos(), Eigen::Vector3d(1, 0, 0.1), 0.5, 3, perceptor.getYaw()); // relative line
                publishPoint(mOrbit.traj, trajPub, rate);
                Eigen::Vector3d curPos = perceptor.getPos();
                mOrbit.generateYaw(curPos, 3, atan(pole_y - curPos(1) / pole_x - curPos(0)), perceptor.getYaw());
                publishPoint(mOrbit.traj, trajPub, rate);
                mOrbit.hover(perceptor.getPos(), 2, perceptor.getYaw());
                publishPoint(mOrbit.traj, trajPub, rate);
                ROS_INFO("dumping image");
                perceptor.dumpImage("/Code/image/");
                mOrbit.hover(perceptor.getPos(), 2, perceptor.getYaw());
                publishPoint(mOrbit.traj, trajPub, rate);
                mOrbit.generateYaw(perceptor.getPos(), 3, circle_yaw, perceptor.getYaw());
                publishPoint(mOrbit.traj, trajPub, rate);
                mOrbit.generateLine(perceptor.getPos(), Eigen::Vector3d(circle_x, circle_y, 1.33), 5, circle_yaw);
                publishPoint(mOrbit.traj, trajPub, rate);
            }
        }
        mOrbit.generateLine(perceptor.getPos(), Eigen::Vector3d(0, 0, 1), 3, circle_yaw);
        publishPoint(mOrbit.traj, trajPub, rate);
    }
    else if (mission == 1)
    {
        mOrbit.generateLine(perceptor.getPos(), Eigen::Vector3d(missionX1, missionY1, height), 7, 0);
        publishPoint(mOrbit.traj, trajPub, rate);
        mOrbit.hover(Eigen::Vector3d(missionX1, missionY1, height), 5, 0);
        publishPoint(mOrbit.traj, trajPub, rate);
        mOrbit.generateLine(perceptor.getPos(), Eigen::Vector3d(missionX1, missionY1, 0.7), 4, 0);
        publishPoint(mOrbit.traj, trajPub, rate);
        mOrbit.hover(Eigen::Vector3d(missionX1, missionY1, 0.7), 5, 0);
        publishPoint(mOrbit.traj, trajPub, rate);
        mOrbit.generateLine(perceptor.getPos(), Eigen::Vector3d(0, 0, height), 7, 0);
        publishPoint(mOrbit.traj, trajPub, rate);
        mOrbit.generateLine(perceptor.getPos(), Eigen::Vector3d(missionX2, missionY2, height), 7, 0);
        publishPoint(mOrbit.traj, trajPub, rate);
        mOrbit.hover(Eigen::Vector3d(missionX2, missionY2, height), 5, 0);
        publishPoint(mOrbit.traj, trajPub, rate);

        mOrbit.generateLine(Eigen::Vector3d(missionX2, missionY2, height), Eigen::Vector3d(missionX2, missionY2, 0.7), 4, 0);
        publishPoint(mOrbit.traj, trajPub, rate);
        mOrbit.hover(Eigen::Vector3d(missionX2, missionY2, 0.7), 5, 0);
        publishPoint(mOrbit.traj, trajPub, rate);
        mOrbit.generateLine(perceptor.getPos(), Eigen::Vector3d(0, 0, 0.7), 7, 0);
        publishPoint(mOrbit.traj, trajPub, rate);
    }

    mOrbit.land(Eigen::Vector3d(0, 0, 0.7), 0.1, 4, 0);
    // mOrbit.generateLine(Eigen::Vector3d(0, 0, 1), Eigen::Vector3d(2, 2, 2), 5, 0);
    publishPoint(mOrbit.traj, trajPub, rate);
    return 0;
}