#include "controller.h"

namespace icarus
{
    // 弧度制 顶视 逆时针正 起始0 PI处跳跃
    double fromQuaternion2yaw(Eigen::Quaterniond q)
    {
        double yaw = atan2(2 * (q.x() * q.y() + q.w() * q.z()), q.w() * q.w() + q.x() * q.x() - q.y() * q.y() - q.z() * q.z());
        return yaw;
    }
    //if reverse 逆时针 , if !reverse 顺时针
    double calErrYaw (double ref_yaw, double real_yaw)
    {
        double err;
        if((ref_yaw - real_yaw) > 3.1415926 )
            err = ref_yaw - real_yaw - 2 * 3.1415926;
        else if ((ref_yaw - real_yaw) < - 3.1415926 )
            err = ref_yaw - real_yaw + 2 * 3.1415926;
        else 
            err = ref_yaw - real_yaw;
        return err;
    }
    pvControl_t::pvControl_t(param_t param)
    {
        kpx = param.kpx;
        kpy = param.kpy;
        kpz = param.kpz;
        kix = param.kix;
        kiy = param.kiy;
        kiz = param.kiz;
        kdx = param.kdx;
        kdy = param.kdy;
        kdz = param.kdz;
        kpa = param.kpa;

        kpyaw = param.kpyaw;
        kiyaw = param.kiyaw;
        kdyaw = param.kdyaw;

        v_max << param.v_max_x, param.v_max_y, param.v_max_z;
        v_min << param.v_min_x, param.v_min_y, param.v_min_z;

        yaw_rate_max = param.yaw_rate_max;
        yaw_rate_min = param.yaw_rate_min;
        last_cmd_time = 0;
        sampling_rate = param.sample_rate;

        inter_err_pos = {0, 0, 0};
        inter_err_yaw = 0;
    }

    // vOutput_t pvControl_t::calOutput(const Command_Data_t reference_state, const Odom_Data_t curr_state, const Imu_Data_t imu)
    // {
    //     // use the time of command as sampling time
    //     LOG_EVERY_N(INFO, 10) << "--------------------------------------------------------";
    //     LOG_EVERY_N(INFO, 10) << "CMD  POSE---->  pos: (" << reference_state.p(0) << ", " << reference_state.p(1) << ", " << reference_state.p(2) << ") vel: ("
    //                           << reference_state.v(0) << ", " << reference_state.v(1) << ", " << reference_state.v(2) << ")  acc: ("<<
    //                           reference_state.a(0) << ", " << reference_state.a(1) << ", " << reference_state.a(2) << ") yaw " << reference_state.yaw<<
    //                           "yaw_rate : " << reference_state.yaw_rate;
    //     LOG_EVERY_N(INFO, 10) << "REAL POSE---->  pos: (" << curr_state.p(0) << ", " << curr_state.p(1) << ", " << curr_state.p(2) << ") vel: ("
    //                           << curr_state.v(0) << ", " << curr_state.v(1) << ", " << curr_state.v(2) << ")  yaw: " << fromQuaternion2yaw(curr_state.q);

    //     Eigen::Vector3d err_pos = reference_state.p - curr_state.p;
    //     Eigen::Vector3d err_vel = reference_state.v - curr_state.v;
    //     double err_angle = atan2(err_pos(1), err_pos(0));
    //     double yaw = fromQuaternion2yaw(curr_state.q);
    //     double diff_angle = err_angle - yaw;
    //     double norm_pos = sqrt(err_pos(1) * err_pos(1) + err_pos(0) * err_pos(0));
    //     double norm_vel = sqrt(err_vel(1) * err_vel(1) + err_vel(0) * err_vel(0));
    //     // comment this line to switch to local coord
    //     err_pos << norm_pos * cos(diff_angle), norm_pos * sin(diff_angle), err_pos(2);
    //     err_vel << norm_vel * cos(diff_angle), norm_vel * sin(diff_angle), err_vel(2);
    //     double err_yaw = calErrYaw(reference_state.yaw , yaw);
    //     LOG_EVERY_N(INFO, 10) << "ERROR ------->  pos: (" << err_pos(0) << ", " << err_pos(1) << ", " << err_pos(2) << ") yaw: " << err_yaw;
    //     double sampling_time;
    //     if (last_cmd_time == 0)
    //     {
    //         sampling_time = 1.0 / (double)sampling_rate;
    //     }
    //     else
    //     {
    //         sampling_time = reference_state.rcv_stamp.toSec() - last_cmd_time;
    //     }

    //     double freq = 1.0 / sampling_time;
    //     inter_err_pos += (err_pos)*sampling_time;
    //     inter_err_yaw += (err_yaw)*sampling_time;
    //     vOutput_t output;
    //     Eigen::Vector3d Kp, Ki, Kd, Kpa;
    //     Kp << kpx, kpy, kpz;
    //     Ki << kix, kiy, kiz;
    //     Kd << kdx, kdy, kdz;
    //     Kpa << kpa, kpa, kpa;
    //     output.v = reference_state.v + Kp.asDiagonal() * err_pos + Ki.asDiagonal() * inter_err_pos + Kd.asDiagonal() * (err_pos - last_err_pos) * freq;
    //     //output.a = reference_state.a + Kpa.asDiagonal() * err_vel;
    //     output.a = reference_state.a;
    //     output.yaw_rate = kpyaw * err_yaw + kiyaw * inter_err_yaw + kdyaw * (err_yaw - last_err_yaw) * freq;
    //     output.yaw_rate += reference_state.yaw_rate;
    //     last_err_pos = err_pos;
    //     last_err_yaw = err_yaw;
    //     LOG_EVERY_N(INFO, 10) << "OUTPUT ------>  vel: (" << output.v(0) << ", " << output.v(1) << ", " << output.v(2) << ") yaw_rate: " << output.yaw_rate;
    //     return output;
    // }
        vOutput_t pvControl_t::calOutput(const Command_Data_t reference_state, const Odom_Data_t curr_state, const Imu_Data_t imu)
    {
        // use the time of command as sampling time
        LOG_EVERY_N(INFO, 1) << "--------------------------------------------------------";
        LOG_EVERY_N(INFO, 1) << "CMD  POSE---->  pos: (" << reference_state.p(0) << ", " << reference_state.p(1) << ", " << reference_state.p(2) << ") vel: ("
                              << reference_state.v(0) << ", " << reference_state.v(1) << ", " << reference_state.v(2) << ")  acc: ("<<
                              reference_state.a(0) << ", " << reference_state.a(1) << ", " << reference_state.a(2) << ") yaw " << reference_state.yaw<<
                              "yaw_rate : " << reference_state.yaw_rate;
        LOG_EVERY_N(INFO, 1) << "REAL POSE---->  pos: (" << curr_state.p(0) << ", " << curr_state.p(1) << ", " << curr_state.p(2) << ") vel: ("
                              << curr_state.v(0) << ", " << curr_state.v(1) << ", " << curr_state.v(2) << ")  yaw: " << fromQuaternion2yaw(curr_state.q);

        Eigen::Matrix3d currentRot  = curr_state.q.toRotationMatrix();
        Eigen::Vector3d errPosInB = currentRot.transpose() * (reference_state.p - curr_state.p);
        Eigen::Vector3d errVelInB = currentRot.transpose() * (reference_state.v - curr_state.v);
        double errYaw = calErrYaw(reference_state.yaw , fromQuaternion2yaw(curr_state.q));
        LOG_EVERY_N(INFO, 1) << "ERROR ------->  pos: (" << errPosInB(0) << ", " << errPosInB(1) << ", " << errPosInB(2) << ") yaw: " << errYaw;

        // Eigen::Vector3d err_pos = reference_state.p - curr_state.p;
        // Eigen::Vector3d err_vel = reference_state.v - curr_state.v;
        // double err_angle = atan2(err_pos(1), err_pos(0));
        // double yaw = fromQuaternion2yaw(curr_state.q);
        // double diff_angle = err_angle - yaw;
        // double norm_pos = sqrt(err_pos(1) * err_pos(1) + err_pos(0) * err_pos(0));
        // double norm_vel = sqrt(err_vel(1) * err_vel(1) + err_vel(0) * err_vel(0));
        // // comment this line to switch to local coord
        // err_pos << norm_pos * cos(diff_angle), norm_pos * sin(diff_angle), err_pos(2);
        // err_vel << norm_vel * cos(diff_angle), norm_vel * sin(diff_angle), err_vel(2);
        // double err_yaw = calErrYaw(reference_state.yaw , yaw);
        
        // double sampling_time;
        // if (last_cmd_time == 0)
        // {
        //     sampling_time = 1.0 / (double)sampling_rate;
        // }
        // else
        // {
        //     sampling_time = reference_state.rcv_stamp.toSec() - last_cmd_time;
        // }

        // double freq = 1.0 / sampling_time;
        // inter_err_pos += (err_pos)*sampling_time;
        // inter_err_yaw += (err_yaw)*sampling_time;
        vOutput_t output;
        Eigen::Vector3d Kp, Ki, Kd, Kpa;
        Kp << kpx, kpy, kpz;
        Ki << kix, kiy, kiz;
        Kd << kdx, kdy, kdz;
        Kpa << kpa, kpa, kpa;
        output.v = reference_state.v + Kp.asDiagonal() * errPosInB;
        //output.a = reference_state.a + Kpa.asDiagonal() * err_vel;
        output.a = reference_state.a;
        output.yaw_rate = kpyaw * errYaw;
        output.yaw_rate += reference_state.yaw_rate;
        // last_err_pos = err_pos;
        // last_err_yaw = err_yaw;
        LOG_EVERY_N(INFO, 1) << "OUTPUT ------>  vel: (" << output.v(0) << ", " << output.v(1) << ", " << output.v(2) << ") yaw_rate: " << output.yaw_rate;
        return output;
    }
};