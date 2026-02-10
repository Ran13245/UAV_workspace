#include <quadrotor_msgs/PositionCommand.h>
#include <vector>
#include <eigen3/Eigen/Dense>
#include <math.h>
#define PI 3.1415926535
struct traj_point
{
    double pos_x, pos_y, pos_z;
    double vel_x, vel_y, vel_z;
    double a_x, a_y, a_z;
    double yaw;
    double yaw_rate;
};

class circleHelper
{
public:
    std::vector<traj_point> traj;

    circleHelper(){

    };

    // if reverse 逆时针 if !reverse 顺时针
    // 默认圆心在当前点前方
    void generateTraj(Eigen::Vector3d pos, double radius, double time, int sample_rate, bool reverse, int n)
    {
        traj.clear();
        int point_num = static_cast<int>(time) * sample_rate;
        if (reverse)
        {
            for (int j = 0; j < n; j++)
            {
                for (int i = 0; i < point_num; i++)
                {
                    traj_point traj_point;
                    double theta = i * 2 * PI / point_num;
                    traj_point.pos_x = pos(0) - radius * cos(theta);
                    traj_point.pos_y = pos(1) - radius * sin(theta);
                    traj_point.pos_z = pos(2);
                    if (theta <= PI)
                        traj_point.yaw = theta;
                    else if (theta > PI)
                        traj_point.yaw = theta - 2 * PI;
                    else
                    {
                    }
                    traj_point.vel_x = 0;
                    traj_point.vel_y = -radius * 2 * PI / time;
                    traj_point.vel_z = 0;
                    traj_point.yaw_rate = 2 * PI / time;
                    traj_point.a_x= abs( traj_point.vel_y* traj_point.vel_y) /radius;
                    traj_point.a_y = 0;
                    traj_point.a_z = 0;
                    if (j == n - 1 && i > (int)point_num * 0.8)
                    {
                        traj_point.vel_y = traj_point.vel_y * 5 * (point_num - i) / point_num;
                        traj_point.yaw_rate = traj_point.yaw_rate * 5 * (point_num - i) / point_num;
                    }
                    traj.push_back(traj_point);
                }
            }
        }
        else
        {
            for (int j = 0; j < n; j++)
            {
                for (int i = 0; i < point_num; i++)
                {
                    traj_point traj_point;
                    double theta = -i * 2 * PI / point_num;
                    traj_point.pos_x = pos(0) - radius * cos(theta);
                    traj_point.pos_y = pos(1) - radius * sin(theta);
                    traj_point.pos_z = pos(2);
                    if (theta <= PI)
                        traj_point.yaw = theta;
                    else if (theta > PI)
                        traj_point.yaw = theta + 2 * PI;
                    else
                    {
                    }
                    traj_point.vel_x = 0;
                    traj_point.vel_y = radius * 2 * PI / time;
                    traj_point.vel_z = 0;
                    traj_point.yaw_rate = -2 * PI / time;
                    traj_point.a_x= abs( traj_point.vel_y* traj_point.vel_y) /radius;
                    traj_point.a_y = 0;
                    traj_point.a_z = 0;
                    if (j == n - 1 && i > (int)point_num * 0.8)
                    {
                        traj_point.vel_y = traj_point.vel_y * 5 * (point_num - i) / point_num;
                        traj_point.yaw_rate = traj_point.yaw_rate * 5 * (point_num - i) / point_num;
                    }
                    traj.push_back(traj_point);
                }
            }
        }
    }
};