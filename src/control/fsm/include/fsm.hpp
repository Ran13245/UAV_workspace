#include <boost/sml.hpp>
#include "interface.h"
#include "controller.h"
/*

states : NOT_OFFBOARD, OFFBOARD_IDLE, OFFBOARD_CMD, LANDING

*/

namespace icarus
{
    namespace sml = boost::sml;

    struct init
    {
    };

    struct tick
    {
    };

    struct land
    {
    };

    struct fsm
    {
       

        auto operator()() const
        {
            using namespace sml;
            auto is_safe = [](Ros_Interface_t &inter)
            {
                // if (inter.Battery.volt < inter.param.safe_batt)
                // {
                //     //ROS_WARN("Battery Low!");
                //     return true;
                // }
                if (inter.Command.cmd_flag == false)
                    return false;
                else if (ros::Time::now().toSec() - inter.Odom.rcv_stamp.toSec() > 0.5)
                {
                    ROS_WARN("TIME JUMP detected! last recieve time : %f", inter.Odom.rcv_stamp.toSec());
                    return true;
                }
                else
                    return true;
            };

            auto check = [](Ros_Interface_t &inter)
            {
                if (inter.State.current_state.mode != "OFFBOARD")
                    return false;
                else
                    return true;
            };

            auto boot = [](Ros_Interface_t &inter)
            {
                return inter.boot_cmd;
            };

            // add ZUPT here
            auto is_land = [](Ros_Interface_t &inter)
            {
                // if(ros::Time::now().toNSec() -inter.boot_time<3e10)
                // {
                //     //ROS_INFO("time passed %d", ros::Time::now().toNSec() -inter.boot_time);
                //     return false;
                // }

                if(!inter.is_launch)
                {
                    return false;
                }
                if(inter.Odom.p(2)>0.1)
                {
                    return false;
                }
                if(abs(inter.Odom.v(0))>0.02||abs(inter.Odom.v(1))>0.02||abs(inter.Odom.v(2))>0.02)
                {
                    return false;
                }
                if(abs(inter.Imu.w(0))>0.05||abs(inter.Imu.w(1))>0.05||abs(inter.Imu.w(2))>0.05)
                {
                    return false;
                }
                return true;

                // return false;
            };

            auto unlock = [](Ros_Interface_t &inter)
            {
                ROS_INFO("unlock");
                inter.setOffboard();
                inter.setArmed();
                inter.boot_time = ros::Time::now().toNSec();
                ROS_INFO("boot time: %lld", inter.boot_time);
            };

            auto lock = [](Ros_Interface_t &inter)
            {
                inter.setLock();
                ROS_INFO("lock");
            };

            auto process = [](Ros_Interface_t &inter, pvControl_t &controller)
            {
                vOutput_t desired_v = controller.calOutput(inter.Command, inter.Odom, inter.Imu);
                inter.publish_cmd(desired_v);
                if(inter.Odom.p(2)>0.3)
                    inter.is_launch =true;
                ROS_INFO("process");
            };

            auto brake = [](Ros_Interface_t &inter)
            {
                vOutput_t desired_v;
                desired_v.v(0) = 0;
                desired_v.v(1) = 0;
                desired_v.v(2) = 0;

                desired_v.a(0) = 0;
                desired_v.a(1) = 0;
                desired_v.a(2) = 0;

                desired_v.yaw_rate = 0;
                inter.publish_cmd(desired_v);
                ROS_INFO("brake");
            };

            auto delay = []()
            {
                ros::Duration(1).sleep();
            };

            return make_transition_table(
                *"wait"_s + event<tick>[!check && boot] / (unlock, delay) = "idle"_s,
                "idle"_s + event<tick>[check] / [] {} = "offboard"_s,
                "offboard"_s + event<tick>[is_safe && check] / process = "cmd"_s,
                "cmd"_s + event<tick>[is_safe && check &&!is_land] / process = "cmd"_s,
                "cmd"_s + event<tick>[!is_safe &&!is_land] / brake = "cmd"_s,
                "cmd"_s + event<tick>[is_land && is_safe] / lock = X);
        }
    };
};