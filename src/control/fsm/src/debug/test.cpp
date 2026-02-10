
#include <ros/ros.h>
#include <quadrotor_msgs/PositionCommand.h>
#include <vector>
#include <iostream>
/*
 * Copyright (C) 2008, Morgan Quigley and Willow Garage, Inc.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *   * Redistributions of source code must retain the above copyright notice,
 *     this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above copyright
 *     notice, this list of conditions and the following disclaimer in the
 *     documentation and/or other materials provided with the distribution.
 *   * Neither the names of Stanford University or Willow Garage, Inc. nor the names of its
 *     contributors may be used to endorse or promote products derived from
 *     this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

struct traj_point
{
    double pos_x, pos_y, pos_z;
    double vel_x, vel_y, vel_z;
};

int main(int argc, char **argv)
{
    int sampling_rate = 100;
    float time = 5;
    ros::init(argc, argv, "test");

    ros::NodeHandle n;

    ros::Publisher chatter_pub = n.advertise<quadrotor_msgs::PositionCommand>("/icarus/cmd/traj", 1000);

    ros::Rate loop_rate(sampling_rate);

    float height = 1.0;

    std::vector<traj_point> traj;
    double delta_t = 4 * height / ((double)sampling_rate * time * time);

    for (int i = 0; i < (int)time * sampling_rate; i++)
    {
        traj_point point;
        if (i < (int)time * sampling_rate / 2)
        {
            point.pos_z = i * i * delta_t / (2 * sampling_rate);
            point.vel_z = i * delta_t;
            point.pos_x = 0;
            point.vel_x = 0;
            point.pos_y = 0;
            point.vel_y = 0;
        }
        else
        {
            int j = (int)time * sampling_rate - i;
            point.pos_z = height - j * j * delta_t / (2 * sampling_rate);
            point.vel_z = j * delta_t;
            point.pos_x = 0;
            point.vel_x = 0;
            point.pos_y = 0;
            point.vel_y = 0;
        }
        traj.push_back(point);
    }
    traj_point point;
    point.pos_z = height;
    point.vel_z = 0;
    point.pos_x = 0;
    point.vel_x = 0;
    point.pos_y = 0;
    point.vel_y = 0;
    traj.push_back(point);
    for (int i = 0; i < traj.size(); i++)
    {
        quadrotor_msgs::PositionCommand msg;
        msg.header.stamp = ros::Time::now();
        msg.header.frame_id = "traj";
        msg.position.x = traj[i].pos_x;
        msg.position.y = traj[i].pos_y;
        msg.position.z = traj[i].pos_z;
        msg.velocity.x = traj[i].vel_x;
        msg.velocity.y = traj[i].vel_y;
        msg.velocity.z = traj[i].vel_z;

        std::cout << "pos " << msg.position.z << std::endl;
        std::cout << "vel " << msg.velocity.z << std::endl;

        chatter_pub.publish(msg);

        ros::spinOnce();

        loop_rate.sleep();
    }

    return 0;
}
// %EndTag(FULLTEXT)%