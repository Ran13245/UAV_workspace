#include <ros/ros.h>
#include <iostream>
#include "std_srvs/SetBool.h"
#include "rosComm.hpp"
#include <glog/logging.h>

void initLog(const char *logfile)
{
    google::InitGoogleLogging("bspline");
    google::SetLogDestination(google::GLOG_INFO, logfile);
    google::SetStderrLogging(google::GLOG_WARNING);
    google::SetLogFilenameExtension("log_");
    FLAGS_colorlogtostderr = true;          // Set log color
    FLAGS_logbufsecs = 0;                   // Set log output speed(s)
    FLAGS_max_log_size = 1024;              // Set max log file size
    FLAGS_stop_logging_if_full_disk = true; // If disk is full
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "mission");
    ros::NodeHandle n;
    double height = 0.5;
    Perceptor perceptor(n, 10);
    initLog("/workspace/control_logs/");
    perceptor.waitBoot();
    if (perceptor.is_boot && ros::ok())
    {
        perceptor.takeOff(height, 5);
        perceptor.hover(1);
        // perceptor.missionID = 2;
        // n.getParam("/Task", perceptor.missionID);
        // perceptor.missionID++;
        // ROS_INFO("id %d", perceptor.missionID);
        

        perceptor.moveTo(tuple(0, 0, height), 4);
        perceptor.hover(3);
        perceptor.land(5, 0.1);
    }
    // if (perceptor.missionID == 1)
    // {
    //     // perceptor.moveTo(tuple(0.8, 0, height), 4);

    //     // perceptor.moveTo(tuple(1.6, 0, height), 4);

    //     // perceptor.moveTo(tuple(2.4, 0, height), 4);

    //     perceptor.moveTo(tuple(3.0, 0, height), 6);

    //     perceptor.moveTo(tuple(3.0, -0.8, height), 2);

    //     // perceptor.moveTo(tuple(2.4, -0.8, height), 4);

    //     // perceptor.moveTo(tuple(1.6, -0.8, height), 4);

    //     perceptor.moveTo(tuple(0.8, -0.8, height), 6);

    //     perceptor.moveTo(tuple(0.8, -1.6, height), 2);

    //     // perceptor.moveTo(tuple(1.6, -1.6, height), 4);

    //     // perceptor.moveTo(tuple(2.4, -1.6, height), 4);

    //     perceptor.moveTo(tuple(3.0, -1.6, height), 6);

    //     perceptor.moveTo(tuple(3.0, -2.4, height), 2);

    //     // perceptor.moveTo(tuple(2.4, -2.4, height), 4);

    //     // perceptor.moveTo(tuple(1.6, -2.4, height), 4);

    //     perceptor.moveTo(tuple(0.8, -2.4, height), 6);

    //     perceptor.moveTo(tuple(0.8, -3.2, height), 2);

    //     // perceptor.moveTo(tuple(1.6, -3.2, height), 4);

    //     // perceptor.moveTo(tuple(2.4, -3.2, height), 4);

    //     perceptor.moveTo(tuple(3.0, -3.2, height), 6);

    //     perceptor.moveTo(tuple(3.0, -4.0, height), 2);

    //     // perceptor.moveTo(tuple(2.4, -4.0, height), 4);

    //     // perceptor.moveTo(tuple(1.6, -4.0, height), 4);

    //     perceptor.moveTo(tuple(0.0, -4.0, height), 6);

    //     // perceptor.moveTo(tuple(0.0, -3.2, height), 4);

    //     // perceptor.moveTo(tuple(0.0, -2.4, height), 4);

    //     // perceptor.moveTo(tuple(0.0, -1.6, height), 4);

    //     // perceptor.moveTo(tuple(0.0, -0.8, height), 4);

    //     perceptor.moveTo(tuple(0.0, -0.0, height), 8);
    //     perceptor.hover(3);
    //     perceptor.land(5, 0.1);
    // }
    // else if (perceptor.missionID == 2)
    // {
    //     bool foundFire = false;
    //     perceptor.detect("fire");

    //     perceptor.moveTo(tuple(3.0, 0, height), 12);

    //     perceptor.moveTo(tuple(3.0, -0.8, height), 4);
    //     perceptor.moveTo(tuple(2.4, -0.8, height), 4);
    //     perceptor.hover(3);
    //     if (perceptor.fireFlag == true && !foundFire)
    //     {
    //         perceptor.shut();
    //         foundFire = true;
    //         double x, y;
    //         perceptor.getPole(&x, &y);
    //         ROS_INFO("%f, %f", x, y);
    //         perceptor.sendCmd(1);
    //         perceptor.moveTo(tuple(x, y, height), 3);
    //         perceptor.detect("fire");
    //         perceptor.hover(2);
    //         perceptor.getPole(&x, &y);
            
    //         perceptor.shut();
    //         perceptor.moveTo(tuple(x - 0.1, y, height - 0.8), 3);
    //         perceptor.hover(3);
    //         // throw and publish message
    //         perceptor.sendCmd(0);
    //         perceptor.pubFire(x, y);
    //     }

    //     perceptor.moveTo(tuple(0.8, -0.8, height), 12);

    //     perceptor.moveTo(tuple(0.8, -1.6, height), 4);
    //     if (perceptor.fireFlag == true && !foundFire)
    //     {
    //         perceptor.shut();
    //         foundFire = true;
    //         double x, y;
    //         perceptor.getPole(&x, &y);
    //         ROS_INFO("%f, %f", x, y);
    //         perceptor.sendCmd(1);
    //         perceptor.moveTo(tuple(x, y, height), 3);
    //         perceptor.detect("fire");
    //         perceptor.hover(2);
    //         perceptor.getPole(&x, &y);
            
    //         perceptor.shut();
    //         perceptor.moveTo(tuple(x - 0.1, y, height - 0.8), 3);
    //         perceptor.hover(3);
    //         // throw and publish message
    //         perceptor.sendCmd(0);
    //         perceptor.pubFire(x, y);
    //     }

    //     perceptor.moveTo(tuple(3.2, -1.6, height), 12);

    //     perceptor.moveTo(tuple(3.2, -2.4, height), 4);
    //     if (perceptor.fireFlag == true && !foundFire)
    //     {
    //         perceptor.shut();
    //         foundFire = true;
    //         double x, y;
    //         perceptor.getPole(&x, &y);
    //         ROS_INFO("%f, %f", x, y);
    //         perceptor.sendCmd(1);
    //         perceptor.moveTo(tuple(x, y, height), 3);
    //         perceptor.detect("fire");
    //         perceptor.hover(2);
    //         perceptor.getPole(&x, &y);
            
    //         perceptor.shut();
    //         perceptor.moveTo(tuple(x - 0.1, y, height - 0.8), 3);
    //         perceptor.hover(3);
    //         // throw and publish message
    //         perceptor.sendCmd(0);
    //         perceptor.pubFire(x, y);
    //     }

    //     perceptor.moveTo(tuple(0.8, -2.4, height), 12);

    //     perceptor.moveTo(tuple(0.8, -3.2, height), 4);
    //     if (perceptor.fireFlag == true && !foundFire)
    //     {
    //         perceptor.shut();
    //         foundFire = true;
    //         double x, y;
    //         perceptor.getPole(&x, &y);
    //         ROS_INFO("%f, %f", x, y);
    //         perceptor.sendCmd(1);
    //         perceptor.moveTo(tuple(x, y, height), 3);
    //         perceptor.detect("fire");
    //         perceptor.hover(2);
    //         perceptor.getPole(&x, &y);
            
    //         perceptor.shut();
    //         perceptor.moveTo(tuple(x - 0.1, y, height - 0.8), 3);
    //         perceptor.hover(3);
    //         // throw and publish message
    //         perceptor.sendCmd(0);
    //         perceptor.pubFire(x, y);
    //     }

    //     perceptor.moveTo(tuple(3.0, -3.2, height), 12);

    //     perceptor.moveTo(tuple(3.0, -4.0, height), 4);
    //     if (perceptor.fireFlag == true && !foundFire)
    //     {
    //         perceptor.shut();
    //         foundFire = true;
    //         double x, y;
    //         perceptor.getPole(&x, &y);
    //         ROS_INFO("%f, %f", x, y);
    //         perceptor.sendCmd(1);
    //         perceptor.moveTo(tuple(x, y, height), 3);
    //         perceptor.detect("fire");
    //         perceptor.hover(2);
    //         perceptor.getPole(&x, &y);
            
    //         perceptor.shut();
    //         perceptor.moveTo(tuple(x - 0.1, y, height - 0.8), 3);
    //         perceptor.hover(3);
    //         // throw and publish message
    //         perceptor.sendCmd(0);
    //         perceptor.pubFire(x, y);
    //     }

    //     perceptor.moveTo(tuple(0.0, -4.0, height), 12);
    //     if (perceptor.fireFlag == true && !foundFire)
    //     {
    //         perceptor.shut();
    //         foundFire = true;
    //         double x, y;
    //         perceptor.getPole(&x, &y);
    //         ROS_INFO("%f, %f", x, y);
    //         perceptor.sendCmd(1);
    //         perceptor.moveTo(tuple(x, y, height), 3);
    //         perceptor.detect("fire");
    //         perceptor.hover(2);
    //         perceptor.getPole(&x, &y);
            
    //         perceptor.shut();
    //         perceptor.moveTo(tuple(x - 0.1, y, height - 0.8), 3);
    //         perceptor.hover(3);
    //         // throw and publish message
    //         perceptor.sendCmd(0);
    //         perceptor.pubFire(x, y);
    //     }

    //     perceptor.moveTo(tuple(0.0, -0.0, height), 8);
    //     perceptor.hover(3);

    //     perceptor.land(5, 0.1);
    // }

    // perceptor.rotate(5, -PI / 4);
    // perceptor.moveTo(tuple(1.0, -1.0, 1.0), 5);
    // perceptor.land(5, 0.1);
    return 0;
}