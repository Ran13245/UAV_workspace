#ifndef __INTERFACE_H
#define __INTERFACE_H
#include <ros/ros.h>
#include <eigen3/Eigen/Dense>

#include <sensor_msgs/Imu.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/AttitudeTarget.h>
#include <mavros_msgs/CommandSetMode.h>
#include "mavros_msgs/CommandBool.h"
#include "mavros_msgs/CommandTakeoffLocal.h"
#include <sensor_msgs/BatteryState.h>
#include <quadrotor_msgs/PositionCommand.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <uav_utils/utils.h>
#include "parameters.h"
#include "std_srvs/SetBool.h"
#include "math.h"

namespace icarus
{

    class vOutput_t
    {
    public:
        Eigen::Vector3d v;
        Eigen::Vector3d a;
        double yaw_rate;
    };

    class Imu_Data_t
    {
    public:
        Eigen::Quaterniond q;
        Eigen::Vector3d w;
        Eigen::Vector3d a;

        sensor_msgs::Imu msg;
        ros::Time rcv_stamp;

        Imu_Data_t();
        void feed(sensor_msgs::ImuConstPtr pMsg);
    };

    class State_Data_t
    {
    public:
        mavros_msgs::State current_state;
        mavros_msgs::State state_before_offboard;

        State_Data_t();
        void feed(mavros_msgs::StateConstPtr pMsg);
    };

    class Odom_Data_t
    {
    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        Eigen::Vector3d p;
        Eigen::Vector3d v;
        Eigen::Quaterniond q;
        Eigen::Vector3d w;

        nav_msgs::Odometry msg;
        ros::Time rcv_stamp;
        bool recv_new_msg;

        Odom_Data_t();
        void feed(nav_msgs::OdometryConstPtr pMsg);
    };

    class Command_Data_t
    {
    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        Eigen::Vector3d p;
        Eigen::Vector3d v;
        Eigen::Vector3d a;
        Eigen::Vector3d j;
        double yaw;
        double yaw_rate;

        quadrotor_msgs::PositionCommand msg;
        ros::Time rcv_stamp;
        bool cmd_flag = false;

        Command_Data_t();
        void feed(quadrotor_msgs::PositionCommandConstPtr pMsg);
    };

    class Battery_Data_t
    {
    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        double volt{0.0};
        double percentage{0.0};

        sensor_msgs::BatteryState msg;
        ros::Time rcv_stamp;

        Battery_Data_t();
        void feed(sensor_msgs::BatteryStateConstPtr pMsg);
    };

    class Ros_Interface_t
    {
    public:
        ros::NodeHandle n;
        std::string cmd_topic;
        std::string odom_topic;
        ros::Subscriber odom_sub;
        ros::Subscriber imu_sub;
        ros::Subscriber cmd_sub;
        ros::Subscriber state_sub;
        ros::Subscriber batt_sub;

        ros::Publisher cmd_pub;

        ros::ServiceClient client;

        ros::ServiceServer bootServ;

        Imu_Data_t Imu;
        Odom_Data_t Odom;
        Command_Data_t Command;
        State_Data_t State;
        Battery_Data_t Battery;

        param_t param;

        uint64_t boot_time;
        bool is_launch = false;

        bool boot_cmd = false;
        Ros_Interface_t();
        Ros_Interface_t(const param_t &_param, const ros::NodeHandle &_n);

        void publish_cmd(const vOutput_t output);

        void setOffboard();
        void setArmed();
        void setLock();

        bool boot(std_srvs::SetBool::Request &req,
                  std_srvs::SetBool::Response &res)
        {
            ROS_INFO("fsm got boot request");
            boot_cmd = req.data;
            res.success = req.data;

            if (req.data)
            {
                res.message = "FSM turned on";
            }
            else
            {
                res.message = "FSM turned off";
            }
            return true;
        };
    };

};
#endif