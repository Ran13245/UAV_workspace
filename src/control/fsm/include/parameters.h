/*
    This file holds all parameters this controller might use.
*/
#ifndef __PARAMETERS_H
#define __PARAMETERS_H
#include "glog/logging.h"
#include <yaml-cpp/yaml.h>
namespace icarus 
{
    class param_t
    {
    public:
        double mass;
        double gravity;
        int mode;
        double kpx, kpy, kpz, kpyaw;
        double kix, kiy, kiz, kiyaw;
        double kdx, kdy, kdz, kdyaw;
        double kpa;
        double v_max_x, v_max_y, v_max_z; // if v > v_max v=v_max
        double v_min_x, v_min_y, v_min_z; // if v < v_min v=0
        double yaw_rate_max;
        double yaw_rate_min;
        double safe_batt;
        
        bool is_sync;
        int64_t timeOffset;

        std::string cmd_topic;
        std::string odom_topic;

        int sample_rate;
        param_t();
        void getParameters(std::string filepath);
    };
};

#endif