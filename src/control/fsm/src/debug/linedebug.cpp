#include "orbit.h"
#include <iostream>
#include <ros/ros.h>
// void publishPoint(std::vector<traj_point> point)
// {
//     quadrotor_msgs::PositionCommand msg;
//     for (int i = 0; i < point.size(); i++)
//     {
//         msg.header.stamp = ros::Time::now();
//         msg.header.frame_id = "traj";
//         msg.position.x = point[i].pos_x;
//         msg.position.y = point[i].pos_y;
//         msg.position.z = point[i].pos_z;
//         msg.velocity.x = point[i].vel_x;
//         msg.velocity.y = point[i].vel_y;
//         msg.velocity.z = point[i].vel_z;
//         msg.acceleration.x = point[i].a_x;
//         msg.acceleration.y = point[i].a_y;
//         msg.acceleration.z = point[i].a_z;
//         msg.yaw = point[i].yaw;
//         msg.yaw_dot = point[i].yaw_rate;
//         ROS_INFO("x: %f vel: %f a: %f",  msg.position.y, msg.velocity.y, msg.acceleration.y);
//         chatter_pub.publish(msg);
//     }
//     return;
// }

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
        ROS_INFO("MOVE TO: %f, %f, %f", msg.position.x, msg.position.y, msg.position.z);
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
    ros::Rate rate(10);
    orbit mOrbit(10);
    ros::Publisher trajPub = n.advertise<quadrotor_msgs::PositionCommand>("/icarus/cmd/traj", 1000);
    mOrbit.generateLine(Eigen::Vector3d(0,0,0), Eigen::Vector3d(0.0, 0.0, 1.0), 5, 0);
    publishPoint(mOrbit.traj, trajPub ,rate);
    mOrbit.generateCircle( Eigen::Vector3d(0.0, 0.0, 1.0), 0.5, 0.0, 20, false, 1);
    publishPoint(mOrbit.traj, trajPub ,rate);
    mOrbit.generateLine(Eigen::Vector3d(0,0,1), Eigen::Vector3d(0.0, 0.0, 0.0), 5, 0);
    publishPoint(mOrbit.traj, trajPub ,rate);
}