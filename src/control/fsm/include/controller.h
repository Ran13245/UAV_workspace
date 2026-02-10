#ifndef __CONTROLLER_H
#define __CONTROLLER_H

#include "interface.h"
#include "math.h"
namespace icarus
{
    // p-v cascade PID controller
    //  this class control position
    class pvControl_t
    {
    public:
        Eigen::Vector3d last_pos;
        Eigen::Vector3d last_err_pos;
        Eigen::Vector3d inter_err_pos;
        double last_yaw;
        double last_err_yaw;
        double inter_err_yaw;

        Eigen::Vector3d v_max; // if v > v_max v=v_max
        Eigen::Vector3d v_min; // if v < v_min v=0
        double yaw_rate_max;
        double yaw_rate_min;

        double kpx, kpy, kpz, kpyaw;
        double kix, kiy, kiz, kiyaw;
        double kdx, kdy, kdz, kdyaw;
        double kpa;

        double last_cmd_time;
        int sampling_rate;
        pvControl_t(param_t param);
        vOutput_t calOutput(const Command_Data_t reference_state, const Odom_Data_t curr_state, const Imu_Data_t imu);
    };

};

#endif