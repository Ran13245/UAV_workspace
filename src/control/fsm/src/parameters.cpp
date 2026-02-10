#include "parameters.h"
#include <ctime>
namespace icarus
{
    param_t::param_t()
    {
    }

    void param_t::getParameters(std::string filepath)
    {
        YAML::Node yaml_node = YAML::LoadFile(filepath);
        mass = yaml_node["mass"].as<double>();
        gravity = yaml_node["gravity"].as<double>();
        mode = yaml_node["mode"].as<double>();
        kpx = yaml_node["kpx"].as<double>();
        kpy = yaml_node["kpy"].as<double>();
        kpz = yaml_node["kpz"].as<double>();
        kpyaw = yaml_node["kpyaw"].as<double>();
        kpa = yaml_node["kpa"].as<double>();

        kix = yaml_node["kix"].as<double>();
        kiy = yaml_node["kiy"].as<double>();
        kiz = yaml_node["kiz"].as<double>();
        kiyaw = yaml_node["kiyaw"].as<double>();

        kdx = yaml_node["kdx"].as<double>();
        kdy = yaml_node["kdy"].as<double>();
        kdz = yaml_node["kdz"].as<double>();
        kdyaw = yaml_node["kdyaw"].as<double>();

        v_max_x = yaml_node["v_max_x"].as<double>();
        v_max_y = yaml_node["v_max_y"].as<double>();
        v_max_z = yaml_node["v_max_z"].as<double>();
        v_min_x = yaml_node["v_min_x"].as<double>();
        v_min_y = yaml_node["v_min_y"].as<double>();
        v_min_z = yaml_node["v_min_z"].as<double>();

        yaw_rate_max = yaml_node["yaw_rate_max"].as<double>();
        yaw_rate_min = yaml_node["yaw_rate_min"].as<double>();

        sample_rate = yaml_node["sample_rate"].as<double>();
        cmd_topic = yaml_node["cmd_topic"].as<std::string>();
        odom_topic = yaml_node["odom_topic"].as<std::string>();

        safe_batt = yaml_node["safe_batt"].as<double>();
        is_sync = yaml_node["is_sync"].as<bool>();
        timeOffset = yaml_node["timeOffset"].as<int64_t>();

    }
};