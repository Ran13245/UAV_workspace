#include "fsm.hpp"
#include "interface.h"
#include "parameters.h"
namespace sml = boost::sml;

void initLog()
{
    google::InitGoogleLogging("do");
    google::SetLogDestination(google::GLOG_INFO, "/workspace/control_logs/");
    google::SetStderrLogging(google::GLOG_WARNING);
    google::SetLogFilenameExtension("log_");
    FLAGS_colorlogtostderr = true;          // Set log color
    FLAGS_logbufsecs = 0;                   // Set log output speed(s)
    FLAGS_max_log_size = 1024;              // Set max log file size
    FLAGS_stop_logging_if_full_disk = true; // If disk is full
}

int main(int argc, char **argv)
{
    using namespace sml;
    ros::init(argc, argv, "icarus");
    ros::NodeHandle nh("~");
    icarus::param_t param;
    initLog();
    param.getParameters("/workspace/src/control/fsm/config/config.yaml");
    icarus::pvControl_t controller(param);
    icarus::Ros_Interface_t interface(param, nh);
    sml::sm<icarus::fsm> sm{interface, controller};
    sm.process_event(icarus::init{});
    ros::Rate rate(param.sample_rate);
    while (ros::ok())
    {
        ros::spinOnce();
        //LOG_EVERY_N(INFO, 10) << "REAL POSE---->  pos: (" << interface.Odom.p(0) << ", " << interface.Odom.p(1) << ", " << interface.Odom.p(2) << ") vel: (" << interface.Odom.v(0) << ", " << interface.Odom.v(1) << ", " << interface.Odom.v(2) << ")";
        sm.process_event(icarus::tick{});
        rate.sleep();
    }
    google::ShutdownGoogleLogging();
}