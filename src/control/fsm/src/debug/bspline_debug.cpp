#include <ros/ros.h>
#include <iostream>
#include "std_srvs/SetBool.h"
#include "rosComm.hpp"
#include <glog/logging.h>
typedef Eigen::Vector3d iPos;
#ifndef PI
#define PI 3.1415926
#endif
void initLog(const char *logfile)
{
    google::InitGoogleLogging("bspline");
    google::SetLogDestination(google::GLOG_INFO, logfile);
    google::SetStderrLogging(google::GLOG_WARNING);
    google::SetLogFilenameExtension("log_");
    FLAGS_colorlogtostderr = true;          // Set log color
    FLAGS_logbufsecs = 0;                   // Set log output speed(s)
    FLAGS_max_log_size = 1024;              // Set max log file size
    FLAGS_stop_logging_if_full_disk = true; // If disk is full
}


int main(int argc, char **argv)
{
    ros::init(argc, argv, "test");
    ros::NodeHandle n;
    int sample_rate = 100;
    double height = 1.33;
    ros::Rate rate(sample_rate);
    ros::Publisher trajPub = n.advertise<quadrotor_msgs::PositionCommand>("/icarus/cmd/traj", 1000);
    Perceptor perceptor(n, sample_rate);
    orbit mOrbit(sample_rate);
    initLog("/Code/acfly_ws/src/control/fsm/logs/");
    ROS_INFO("wait for boot command");
    while (!perceptor.is_boot && ros::ok())
    {
        ros::spinOnce();
        rate.sleep();
    }
    ros::Duration(3).sleep();
    ROS_INFO("\033[36m System launched! \033[0m");
    mOrbit.take_off(height, 6);
    publishPoint(mOrbit.traj, trajPub, rate);
    mOrbit.hover(perceptor.getPos(), 5, perceptor.getYaw());
    publishPoint(mOrbit.traj, trajPub, rate);
    mOrbit.generateYaw(perceptor.getPos(), 5,-PI/4,perceptor.getYaw());
    publishPoint(mOrbit.traj, trajPub, rate);
    std::vector<Eigen::Vector3d> points;
    points.push_back(Eigen::Vector3d(0, 0, height));
    points.push_back(Eigen::Vector3d(1, 0, height));
    points.push_back(Eigen::Vector3d(1, -1, height));
    points.push_back(Eigen::Vector3d(1.5, -1, height + 0.5));
    points.push_back(Eigen::Vector3d(1.5, 0, height + 0.5));
    points.push_back(Eigen::Vector3d(0, 0, height));
    mOrbit.generateBspline(points, 10, 15, perceptor.getYaw(), 12);
    for (size_t i = 0; i < mOrbit.traj.size(); i++)
    {
        LOG(INFO) << "i:" << i;
        LOG(INFO) << "pos:" << std::setprecision(15) << mOrbit.traj[i].pos_x << "\t"
                  << std::setprecision(15) << mOrbit.traj[i].pos_y << "\t"
                  << std::setprecision(15) << mOrbit.traj[i].pos_z;
        LOG(INFO) << "vel:" << std::setprecision(15) << mOrbit.traj[i].vel_x << "\t"
                  << std::setprecision(15) << mOrbit.traj[i].vel_y << "\t"
                  << std::setprecision(15) << mOrbit.traj[i].vel_z;
        LOG(INFO) << "a:" << std::setprecision(15) << mOrbit.traj[i].a_x << "\t"
                  << std::setprecision(15) << mOrbit.traj[i].a_y << "\t"
                  << std::setprecision(15) << mOrbit.traj[i].a_z;
        LOG(INFO) << "yaw:" << std::setprecision(15) << mOrbit.traj[i].yaw << "\t"
                  << "yaw_rate:" << std::setprecision(15) << mOrbit.traj[i].yaw_rate;
    }
    publishPoint(mOrbit.traj, trajPub, rate);
    mOrbit.hover(perceptor.getPos(), 5, perceptor.getYaw());
    publishPoint(mOrbit.traj, trajPub, rate);
    mOrbit.land(Eigen::Vector3d(0, 0, height), 0.1, 4, 0);
    // mOrbit.generateLine(Eigen::Vector3d(0, 0, 1), Eigen::Vector3d(2, 2, 2), 5, 0);
    publishPoint(mOrbit.traj, trajPub, rate);
    return 0;
}