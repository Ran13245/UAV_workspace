#include "interface.h"
#include <ros/ros.h>
namespace icarus
{
    Ros_Interface_t::Ros_Interface_t()
    {
    }
    Ros_Interface_t::Ros_Interface_t(const param_t &_param, const ros::NodeHandle &_n)
    {
        param = _param;
        n = _n;
        cmd_topic = param.cmd_topic;
        odom_topic = param.odom_topic;
        Imu = Imu_Data_t();
        Odom = Odom_Data_t();
        State = State_Data_t();
        Command = Command_Data_t();
        Battery = Battery_Data_t();

        odom_sub = n.subscribe<nav_msgs::Odometry>(odom_topic, 1000, boost::bind(&Odom_Data_t::feed, &Odom, _1), ros::VoidConstPtr(),
                                                   ros::TransportHints().tcpNoDelay());
        imu_sub = n.subscribe<sensor_msgs::Imu>("/mavros/imu/data", 1000, boost::bind(&Imu_Data_t::feed, &Imu, _1), ros::VoidConstPtr(),
                                                ros::TransportHints().tcpNoDelay());
        cmd_sub = n.subscribe<quadrotor_msgs::PositionCommand>("/icarus/cmd/traj", 1000, boost::bind(&Command_Data_t::feed, &Command, _1), ros::VoidConstPtr(),
                                                               ros::TransportHints().tcpNoDelay());
        state_sub = n.subscribe<mavros_msgs::State>("/mavros/state", 1000, boost::bind(&State_Data_t::feed, &State, _1));
        batt_sub = n.subscribe<sensor_msgs::BatteryState>("/mavros/battery", 1000, boost::bind(&Battery_Data_t::feed, &Battery, _1));

        bootServ = n.advertiseService("/icarus/fsm/boot", &Ros_Interface_t::boot, this);

        if (param.mode == 0)
            cmd_pub = n.advertise<mavros_msgs::PositionTarget>(cmd_topic, 1000);
        else if (param.mode == 1)
            cmd_pub = n.advertise<mavros_msgs::AttitudeTarget>(cmd_topic, 1000);
        else
            return;
    }

    void Ros_Interface_t::publish_cmd(const vOutput_t output)
    {
        mavros_msgs::PositionTarget msg;
        msg.header.stamp = ros::Time::now();
        msg.coordinate_frame = 8;
        if(output.a.x()==0&&output.a.y()&&output.a.z()==0)
            msg.type_mask = 1991;
        else
            msg.type_mask = 1543;

        msg.velocity.x = output.v.x();
        msg.velocity.y = output.v.y();
        msg.velocity.z = output.v.z();

        msg.acceleration_or_force.x = output.a.x();
        msg.acceleration_or_force.y = output.a.y();
        msg.acceleration_or_force.z = output.a.z();



        msg.yaw_rate = output.yaw_rate;

        if (msg.velocity.x > param.v_max_x)
            msg.velocity.x = param.v_max_x;
        if (msg.velocity.x < -param.v_max_x)
            msg.velocity.x = -param.v_max_x;
        if (msg.velocity.y > param.v_max_y)
            msg.velocity.y = param.v_max_y;
        if (msg.velocity.y < -param.v_max_y)
            msg.velocity.y = -param.v_max_y;
        if (msg.velocity.z > param.v_max_z)
            msg.velocity.z = param.v_max_z;
        if (msg.velocity.z < -param.v_max_z)
            msg.velocity.z = -param.v_max_z;
        if (msg.yaw_rate > param.yaw_rate_max)
            msg.yaw_rate = param.yaw_rate_max;
        if (msg.yaw_rate < -param.yaw_rate_max)
            msg.yaw_rate = -param.yaw_rate_max;

        cmd_pub.publish(msg);
    }

    void Ros_Interface_t::setOffboard()
    {
        mavros_msgs::CommandSetMode offb_set_mode;
        offb_set_mode.request.base_mode = 0;
        offb_set_mode.request.custom_mode = "OFFBOARD";
        client = n.serviceClient<mavros_msgs::CommandSetMode>("/mavros/cmd/set_mode");
        client.call(offb_set_mode);
    }

    void Ros_Interface_t::setArmed()
    {
        mavros_msgs::CommandBool arm_cmd;
        arm_cmd.request.value = true;
        client = n.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");
        client.call(arm_cmd);
    }

    void Ros_Interface_t::setLock()
    {
        mavros_msgs::CommandBool arm_cmd;
        arm_cmd.request.value = false;
        client = n.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");
        client.call(arm_cmd);
    }

    Imu_Data_t::Imu_Data_t()
    {
        rcv_stamp = ros::Time(0);
    }

    void Imu_Data_t::feed(sensor_msgs::ImuConstPtr pMsg)
    {
        msg = *pMsg;
        rcv_stamp = msg.header.stamp;
        w(0) = msg.angular_velocity.x;
        w(1) = msg.angular_velocity.y;
        w(2) = msg.angular_velocity.z;

        a(0) = msg.linear_acceleration.x;
        a(1) = msg.linear_acceleration.y;
        a(2) = msg.linear_acceleration.z;

        q.x() = msg.orientation.x;
        q.y() = msg.orientation.y;
        q.z() = msg.orientation.z;
        q.w() = msg.orientation.w;
    }

    State_Data_t::State_Data_t()
    {
    }

    void State_Data_t::feed(mavros_msgs::StateConstPtr pMsg)
    {
        current_state = *pMsg;
    }

    Odom_Data_t::Odom_Data_t()
    {
        rcv_stamp = ros::Time(0);
    }
    void Odom_Data_t::feed(nav_msgs::OdometryConstPtr pMsg)
    {
        msg = *pMsg;
        rcv_stamp = msg.header.stamp;
        recv_new_msg = true;

        uav_utils::extract_odometry(pMsg, p, v, q, w);
    }

    Command_Data_t::Command_Data_t()
    {
        rcv_stamp = ros::Time(0);
    }

    void Command_Data_t::feed(quadrotor_msgs::PositionCommandConstPtr pMsg)
    {

        msg = *pMsg;
        rcv_stamp = msg.header.stamp;

        p(0) = msg.position.x;
        p(1) = msg.position.y;
        p(2) = msg.position.z;

        v(0) = msg.velocity.x;
        v(1) = msg.velocity.y;
        v(2) = msg.velocity.z;

        a(0) = msg.acceleration.x;
        a(1) = msg.acceleration.y;
        a(2) = msg.acceleration.z;

        j(0) = msg.jerk.x;
        j(1) = msg.jerk.y;
        j(2) = msg.jerk.z;

        // std::cout << "j1=" << j.transpose() << std::endl;
        cmd_flag = true;

        yaw = uav_utils::normalize_angle(msg.yaw);
        yaw_rate = msg.yaw_dot;
    }

    Battery_Data_t::Battery_Data_t()
    {
        rcv_stamp = ros::Time(0);
    }

    void Battery_Data_t::feed(sensor_msgs::BatteryStateConstPtr pMsg)
    {

        msg = *pMsg;
        rcv_stamp = msg.header.stamp;

        double voltage = 0;
        for (size_t i = 0; i < msg.cell_voltage.size(); ++i)
        {
            voltage += msg.cell_voltage[i];
        }
        volt = 0.8 * volt + 0.2 * voltage; // Naive LPF, cell_voltage has a higher frequency

        // volt = 0.8 * volt + 0.2 * pMsg->voltage; // Naive LPF
        percentage = msg.percentage;

        static ros::Time last_print_t = ros::Time(0);
        if (percentage > 0.05)
        {
            if ((rcv_stamp - last_print_t).toSec() > 10)
            {
                ROS_INFO("[icarus-BAT] Voltage=%.3f, percentage=%.3f", volt, percentage);
                last_print_t = rcv_stamp;
            }
        }
        else
        {
            if ((rcv_stamp - last_print_t).toSec() > 1)
            {
                // ROS_ERROR("[px4ctrl] Dangerous! voltage=%.3f, percentage=%.3f", volt, percentage);
                last_print_t = rcv_stamp;
            }
        }
    }

};