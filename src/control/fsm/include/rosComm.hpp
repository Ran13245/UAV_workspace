#include <ros/ros.h>
#include "geometry_msgs/Twist.h"
#include "nav_msgs/Odometry.h"
#include "geometry_msgs/Vector3Stamped.h"
// #include "sensor_msgs/Image.h"
// #include "object_msgs/Object.h"
#include <vector>
// #include <deque>
#include <string>
#include <eigen3/Eigen/Dense>
#include <cmath>
// #include "opencv2/opencv.hpp"
#include <mutex>
#include "orbit.h"
#include "std_msgs/UInt64.h"
#include <functional>
#include <boost/bind.hpp>
#include <glog/logging.h>
typedef Eigen::Vector3d tuple;
double fromQuaternion2yaw(Eigen::Quaterniond q)
{
    double yaw = atan2(2 * (q.x() * q.y() + q.w() * q.z()), q.w() * q.w() + q.x() * q.x() - q.y() * q.y() - q.z() * q.z());
    return yaw;
}

struct Pose
{
    Eigen::Vector3d pos;
    Eigen::Quaterniond quat;
    Eigen::Vector3d vel;
    double yaw;
    double yaw_rate;
    uint64_t timestamp;
};

// struct object
// {
//     uint64_t timestamp;
//     std::string attribute;
//     Eigen::Vector3d position;
//     Eigen::Vector3d direction;
//     std::vector<Eigen::Vector3d> vertex;
//     std::string name;
// };

class Perceptor
{
public:
    Perceptor();

    Perceptor(const ros::NodeHandle &n, int sample_rate);

    Pose curPose;

    // std::vector<object> objects;
    // std::deque<object> dymObjects;

    ros::NodeHandle nh;
    ros::Subscriber poseSub;
    // ros::Subscriber objSub;
    // ros::Subscriber poleSub;
    // ros::Subscriber imgSub;
    ros::Publisher trajPub;
    // ros::Publisher stm32Pub;
    // ros::Publisher firePub;
    ros::ServiceClient client;
    ros::ServiceServer bootServ;
    // std::mutex imgMtx;
    // int id_cnt = 0;
    // int number = 0;
    // int img_cnt = 0;
    // std::string imgFile;
    // bool dumpImg = false;
    // int missionID = 2;
    // int target_1 = 0;
    // int target_2 = 0;
    int sample_rate;

    // bool fireFlag = false;

    orbit mOrbit;

    // cv::Mat csi_image;

    bool is_boot = false;

    Eigen::Vector3d getPos();
    double getYaw();

    // bool getCircle(double *x, double *y, double *yaw);
    // bool getPole(double *x, double *y);

    void feedOdom(const nav_msgs::OdometryConstPtr &msg);
    // void feedObject(const object_msgs::Object::ConstPtr &msg);
    // void feedImage(const sensor_msgs::ImagePtr &msg);
    // void detect(std::string name);
    // void shut();
    // void dumpImage(std::string path);
    void waitBoot();

    void takeOff(double height, double time);
    void land(double time, double height_seg);
    void hover(double time);
    void rotate(double time, double yaw);
    void moveTo(Eigen::Vector3d refpos, double time);
    void moveTowards(Eigen::Vector3d direction, double length, double time);
    void circle(double radius, double time, bool reverse, int n);
    // void absBsp(const std::vector<Eigen::Vector3d> &controlPoints, int degree, double time, int num);
    // void relaBsp(const std::vector<Eigen::Vector3d> &controlPoints, int degree, double time, int num);
    // void sendCmd(int msgId);
    // void pubFire(double x, double y);

    // follow object
    // void subMissionOne(int *state, double timeout);

    void publishPoints(std::vector<traj_point> point)
    {
        ros::Rate rate(sample_rate);
        quadrotor_msgs::PositionCommand msg;
        for (int i = 0; i < point.size(); i++)
        {
            msg.header.stamp = ros::Time::now();
            msg.header.frame_id = "traj";
            msg.position.x = point[i].pos_x;
            msg.position.y = point[i].pos_y;
            msg.position.z = point[i].pos_z;
            msg.velocity.x = point[i].vel_x;
            msg.velocity.y = point[i].vel_y;
            msg.velocity.z = point[i].vel_z;
            msg.acceleration.x = point[i].a_x;
            msg.acceleration.y = point[i].a_y;
            msg.acceleration.z = point[i].a_z;
            msg.yaw = point[i].yaw;
            msg.yaw_dot = point[i].yaw_rate;
            // ROS_INFO("MOVE TO: %f, %f, %f", msg.position.x, msg.position.y, msg.position.z);
            trajPub.publish(msg);
            ros::spinOnce();
            rate.sleep();
        }
        return;
    }

    void publishPoint(traj_point point)
    {
        quadrotor_msgs::PositionCommand msg;
        msg.header.stamp = ros::Time::now();
        msg.header.frame_id = "traj";
        msg.position.x = point.pos_x;
        msg.position.y = point.pos_y;
        msg.position.z = point.pos_z;
        msg.velocity.x = point.vel_x;
        msg.velocity.y = point.vel_y;
        msg.velocity.z = point.vel_z;
        msg.acceleration.x = point.a_x;
        msg.acceleration.y = point.a_y;
        msg.acceleration.z = point.a_z;
        msg.yaw = point.yaw;
        msg.yaw_dot = point.yaw_rate;
        // ROS_INFO("MOVE TO: %f, %f, %f", msg.position.x, msg.position.y, msg.position.z);
        trajPub.publish(msg);
        return;
    }

    // // land
    // std::function<void(double, double)> landOnCurPos = std::bind(
    //     static_cast<void (orbit::*)(Eigen::Vector3d, double, double, double)>(&orbit::land),
    //     &mOrbit, this->getPos(), std::placeholders::_1, std::placeholders::_2, this->getYaw());

    // // hover
    // std::function<void(double)> hoverOnCurPos = std::bind(
    //     static_cast<void (orbit::*)(Eigen::Vector3d, double, double)>(&orbit::hover),
    //     &mOrbit, curPose.pos, std::placeholders::_1, curPose.yaw);

    // // generate Yaw
    // std::function<void(double, double)> genYaw = std::bind(
    //     static_cast<void (orbit::*)(Eigen::Vector3d, double, double, double)>(&orbit::generateYaw),
    //     &mOrbit, Perceptor::getPos(), std::placeholders::_1, std::placeholders::_2, Perceptor::getYaw());

    // // generate circle
    // std::function<void(double, double, bool, int)> genCircle = std::bind(
    //     static_cast<void (orbit::*)(Eigen::Vector3d, double, double, double, bool, int)>(&orbit::generateCircle),
    //     &mOrbit, Perceptor::getPos(), std::placeholders::_1, Perceptor::getYaw(), std::placeholders::_2,
    //     std::placeholders::_3, std::placeholders::_4);

    // // generate relative line
    // std::function<void(Eigen::Vector3d, double, double)> genRelativeLine = std::bind(
    //     static_cast<void (orbit::*)(Eigen::Vector3d, Eigen::Vector3d, double, double, double)>(&orbit::generateLine),
    //     &mOrbit, Perceptor::getPos(), std::placeholders::_1, std::placeholders::_2, std::placeholders::_3, Perceptor::getYaw());

    // // generate absolute line
    // std::function<void(Eigen::Vector3d, double)> genAbsoluteLine = std::bind(
    //     static_cast<void (orbit::*)(Eigen::Vector3d, Eigen::Vector3d, double, double)>(&orbit::generateLine),
    //     &mOrbit, Perceptor::getPos(), std::placeholders::_1, std::placeholders::_2, Perceptor::getYaw());

    // // generate absolute bspline
    // std::function<void(const std::vector<Eigen::Vector3d> &, int, double, int)> genAbsoluteBsp = std::bind(
    //     static_cast<void (orbit::*)(const std::vector<Eigen::Vector3d> &, int, double, double, int)>(&orbit::generateBspline),
    //     &mOrbit, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3, Perceptor::getYaw(), std::placeholders::_4);

    // // generate relative bspline
    // std::function<void(const std::vector<Eigen::Vector3d> &, int, double, int)> genRelativeBsp = std::bind(
    //     static_cast<void (orbit::*)(Eigen::Vector3d, const std::vector<Eigen::Vector3d> &, int, double, double, int)>(&orbit::generateBspline),
    //     &mOrbit, Perceptor::getPos(), std::placeholders::_1, std::placeholders::_2, std::placeholders::_3, Perceptor::getYaw(), std::placeholders::_4);

    bool boot(std_srvs::SetBool::Request &req,
              std_srvs::SetBool::Response &res)
    {
        if (req.data)
        {
            res.message = "MISSION turned on";
        }
        else
        {
            res.message = "MISSION turned off";
        }

        res.success = true;
        // if (nh.getParam("yoloResult", number))
        // {
        //     ROS_INFO("got YOLO number %d", number);
        // }
        // else
        // {
        //     number = 0;
        // }
        // int point_num = 0;
        // if (nh.getParam("Task", point_num))
        // {
        //     ROS_INFO("got mission number %d", point_num);
        //     missionID = point_num + 1;
        //     nh.getParam("point1", target_1);
        //     nh.getParam("point2", target_2);
        // }
        // else
        // {
        //     ROS_INFO("else got mission number %d", missionID);
        //     missionID = 2;
        // }

        client = nh.serviceClient<std_srvs::SetBool>("/icarus/fsm/boot");
        ROS_INFO("mission got boot request");
        std_srvs::SetBool srv;
        srv.request.data = req.data;
        client.call(srv);
        is_boot = req.data;
        return true;
    };
};

Perceptor::Perceptor()
{
}
Perceptor::Perceptor(const ros::NodeHandle &n, int _sample_rate)
{
    nh = n;
    poseSub = nh.subscribe("/drone/Odometry", 100, &Perceptor::feedOdom, this);
    // objSub = nh.subscribe("/detect", 100, &Perceptor::feedObject, this);
    bootServ = nh.advertiseService("/icarus/mission/boot", &Perceptor::boot, this);
    // imgSub = nh.subscribe("/csi_image", 100, &Perceptor::feedImage, this);
    trajPub = nh.advertise<quadrotor_msgs::PositionCommand>("/icarus/cmd/traj", 1000);
    // stm32Pub = nh.advertise<std_msgs::UInt64>("/Stm32_drone", 1000);
    // firePub = nh.advertise<geometry_msgs::Twist>("/fire_pos", 1000);
    ROS_INFO("Perceptor launched");
    mOrbit = orbit(_sample_rate);
    sample_rate = _sample_rate;
    curPose.pos = Eigen::Vector3d(0, 0, 0);
    curPose.quat = Eigen::Quaterniond(1, 0, 0, 0);
    curPose.vel = Eigen::Vector3d(0, 0, 0);
    curPose.yaw = 0;
    curPose.yaw_rate = 0;
}
// void Perceptor::pubFire(double x, double y)
// {
//     geometry_msgs::Twist msg;
//     msg.linear.x = x + 0.1;
//     msg.linear.y = y + 1;
//     firePub.publish(msg);
// }

void Perceptor::feedOdom(const nav_msgs::OdometryConstPtr &msg)
{
    curPose.pos = Eigen::Vector3d(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);

    curPose.quat = Eigen::Quaterniond(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                                      msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
    curPose.vel = Eigen::Vector3d(msg->twist.twist.linear.x, msg->twist.twist.linear.y, msg->twist.twist.linear.z);

    curPose.yaw = fromQuaternion2yaw(curPose.quat);

    curPose.yaw_rate = msg->twist.twist.angular.z;

    curPose.timestamp = msg->header.stamp.toNSec();
}
// void Perceptor::sendCmd(int msgId)
// {
//     std_msgs::UInt64 msg;
//     uint8_t buf[8];
//     if (msgId == 0) // 机械爪张开
//     {
//         buf[0] = 0x0d;
//         buf[1] = 0x02;
//         buf[2] = 0x01;
//         buf[3] = 0x00;
//         buf[4] = 0x00;
//         buf[5] = 0x00;
//         buf[6] = 0x00;
//         buf[7] = 0x00;
//     }
//     else if (msgId == 1) // 亮灯
//     {
//         buf[0] = 0x12;
//         buf[1] = 0x01;
//         buf[2] = 0x00;
//         buf[3] = 0x00;
//         buf[4] = 0x00;
//         buf[5] = 0x00;
//         buf[6] = 0x00;
//         buf[7] = 0x00;
//     }
//     else if (msgId == 2) // 关灯
//     {
//         buf[0] = 0x12;
//         buf[1] = 0x00;
//         buf[2] = 0x00;
//         buf[3] = 0x00;
//         buf[4] = 0x00;
//         buf[5] = 0x00;
//         buf[6] = 0x00;
//         buf[7] = 0x00;
//     }
//     memcpy(&msg.data, &buf[0], 8);
//     stm32Pub.publish(msg);
// }

// void Perceptor::feedObject(const object_msgs::Object::ConstPtr &msg)
// {
//     // object obj;
//     // obj.id = id_cnt++;
//     // obj.attribute = 0;
//     // obj.name = "circle";
//     // obj.position = Eigen::Vector3d(msg->linear.x, msg->linear.y, msg->linear.z);
//     // obj.direction = Eigen::Vector3d(msg->angular.x, msg->angular.y, msg->angular.z);
//     // ROS_INFO("pos %f, %f, %f", obj.position(0), obj.position(1), obj.position(2));
//     // ROS_INFO("ang %f, %f, %f", obj.direction(0), obj.direction(1), obj.direction(2));
//     // if (obj.position(0) < 3.0 && obj.position(1) > -3.0)
//     //     objects.push_back(obj);
//     // return;
//     for (int i = 0; i < msg->num; i++)
//     {
//         object obj;
//         obj.timestamp = msg->header.stamp.toNSec();
//         obj.name = msg->header.frame_id;
//         // obj.attribute = msg->color[i];
//         obj.position = Eigen::Vector3d(msg->center[i].x, msg->center[i].y, msg->center[i].z);
//         // if ((obj.position.x() - curPose.pos.x()) > 0.8 || (obj.position.y() - curPose.pos.y()) > 0.8)
//         //     continue;

//         // if (obj.position.x() < 0 || obj.position.x() > 4 || obj.position.y() > 0 || obj.position.y() < -4.8)
//         //     continue;
//         // obj.direction = Eigen::Vector3d(msg->vector[i].x, msg->vector[i].y, msg->vector[i].z);
//         if (obj.name == "fire")
//             fireFlag = true;
//         if (obj.name == "4gon")
//             dymObjects.push_back(obj);
//         else
//             objects.push_back(obj);
//     }
// }

Eigen::Vector3d Perceptor::getPos()
{
    ros::spinOnce();
    return curPose.pos;
}

double Perceptor::getYaw()
{
    ros::spinOnce();
    return curPose.yaw;
}

// void Perceptor::detect(std::string name)
// {
//     objects.clear();
//     dymObjects.clear();
//     if (name == "circle")
//     {
//         client = nh.serviceClient<std_srvs::SetBool>("/switch_Decircle");
//         std_srvs::SetBool srv;
//         srv.request.data = true;
//         client.call(srv);
//     }
//     else if (name == "pole")
//     {
//         client = nh.serviceClient<std_srvs::SetBool>("/switch_DecPole");
//         std_srvs::SetBool srv;
//         srv.request.data = true;
//         client.call(srv);
//     }
//     else if (name == "shape")
//     {
//         client = nh.serviceClient<std_srvs::SetBool>("/switch_DecShape");
//         std_srvs::SetBool srv;
//         srv.request.data = true;
//         client.call(srv);
//     }
//     else if (name == "fire")
//     {
//         client = nh.serviceClient<std_srvs::SetBool>("/switch_DecFire");
//         std_srvs::SetBool srv;
//         srv.request.data = true;
//         client.call(srv);
//     }
// }

// void Perceptor::shut()
// {
//     client = nh.serviceClient<std_srvs::SetBool>("/switch_Decircle");
//     std_srvs::SetBool srv;
//     srv.request.data = false;
//     client.call(srv);
//     client = nh.serviceClient<std_srvs::SetBool>("/switch_DecPole");
//     srv.request.data = false;
//     client.call(srv);
//     client = nh.serviceClient<std_srvs::SetBool>("/switch_DecShape");
//     srv.request.data = false;
//     client.call(srv);
//     client = nh.serviceClient<std_srvs::SetBool>("/switch_DecFire");
//     srv.request.data = false;
//     client.call(srv);
// }

// bool Perceptor::getCircle(double *x, double *y, double *yaw)
// {
//     double mean_x;
//     double mean_y;
//     double sum_x;
//     double sum_y;
//     double sum_yaw;
//     if (objects.empty())
//         return false;
//     for (int i = 0; i < objects.size(); i++)
//     {
//         sum_x += objects[i].position(0);
//         sum_y += objects[i].position(1);
//     }
//     mean_x = sum_x / objects.size();
//     mean_y = sum_y / objects.size();
//     sum_x = 0;
//     sum_y = 0;
//     sum_yaw = 0;
//     int cnt = 0;
//     for (int i = 0; i < objects.size(); i++)
//     {
//         if (abs(objects[i].position(0) - mean_x) / abs(mean_x) > 0.2 || abs(objects[i].position(1) - mean_y) / abs(mean_y) > 0.2)
//             continue;
//         cnt++;
//         sum_x += objects[i].position(0);
//         sum_y += objects[i].position(1);
//         sum_yaw += atan(objects[i].direction(1) / objects[i].direction(0));
//         ROS_INFO("Y: %f, X:%f , yaw %f", objects[i].direction(1), objects[i].direction(0), atan(objects[i].direction(1) / objects[i].direction(0)));
//     }
//     if (cnt == 0)
//         return false;
//     *x = sum_x / cnt;
//     *y = sum_y / cnt;
//     *yaw = sum_yaw / cnt;
//     return true;
// }

// bool Perceptor::getPole(double *x, double *y)
// {
//     ROS_INFO("enter get pole");
//     double mean_x;
//     double mean_y;
//     double sum_x = 0;
//     double sum_y = 0;
//     if (objects.empty())
//         return false;
//     ROS_INFO("pole size: %d", objects.size());
//     for (int i = 0; i < objects.size(); i++)
//     {
//         sum_x += objects[i].position(0);
//         sum_y += objects[i].position(1);
//     }
//     ROS_INFO("sum up");
//     mean_x = sum_x / objects.size();
//     mean_y = sum_y / objects.size();
//     sum_x = 0;
//     sum_y = 0;
//     int cnt = 0;
//     ROS_INFO("divide");
//     for (int i = 0; i < objects.size(); i++)
//     {
//         if (abs(objects[i].position(0) - mean_x) / abs(mean_x) > 0.2 || abs(objects[i].position(1) - mean_y) / abs(mean_y) > 0.2)
//             continue;
//         cnt++;
//         sum_x += objects[i].position(0);
//         sum_y += objects[i].position(1);
//         ROS_INFO("Y: %f, X:%f ,", objects[i].position(1), objects[i].position(0));
//     }
//     if (cnt == 0)
//         return false;
//     *x = sum_x / cnt;
//     *y = sum_y / cnt;
//     return true;
// }

// void Perceptor::feedImage(const sensor_msgs::ImagePtr &msg)
// {
//     if (dumpImg == true)
//     {
//         csi_image = cv::Mat(msg->height, msg->width, CV_8UC3, const_cast<uchar *>(&msg->data[0]), msg->step);
//         cv::imwrite(imgFile, csi_image);
//         dumpImg = false;
//     }
// }

// void Perceptor::dumpImage(std::string path)
// {
//     std::string time = std::to_string(ros::Time::now().toSec());
//     imgFile = path + time + ".png";
//     dumpImg = true;
// }

void Perceptor::takeOff(double height, double time)
{
    ROS_INFO("take off!");
    mOrbit.take_off(height, time);
    publishPoints(mOrbit.traj);
}

void Perceptor::land(double time, double height_seg)
{
    ROS_INFO("land!");
    mOrbit.land(getPos(), height_seg, time, getYaw());
    // landOnCurPos(height_seg, time);
    publishPoints(mOrbit.traj);
}

void Perceptor::hover(double time)
{
    ROS_INFO("hover!");
    mOrbit.hover(getPos(), time, getYaw());
    // hoverOnCurPos(time);
    publishPoints(mOrbit.traj);
}

void Perceptor::moveTo(Eigen::Vector3d refpos, double time)
{
    ROS_INFO("moving!");
    mOrbit.generateLine(getPos(), refpos, time, getYaw());
    // genAbsoluteLine(refpos, time);
    publishPoints(mOrbit.traj);
}

void Perceptor::moveTowards(Eigen::Vector3d direction, double length, double time)
{
    ROS_INFO("moving!");
    mOrbit.generateLine(getPos(), direction, length, time, getYaw());
    // genRelativeLine(direction, length, time);
    publishPoints(mOrbit.traj);
}

void Perceptor::circle(double radius, double time, bool reverse, int n)
{
    // genCircle(radius, time, reverse, n);
    mOrbit.generateCircle(getPos(), radius, getYaw(), time, reverse, n);
    publishPoints(mOrbit.traj);
}
void Perceptor::rotate(double time, double yaw)
{
    ROS_INFO("rotate!");
    mOrbit.generateYaw(getPos(), time, yaw, getYaw());
    // genYaw(time, yaw);
    publishPoints(mOrbit.traj);
}

void Perceptor::waitBoot()
{
    ros::Rate rate(sample_rate);
    ROS_INFO("wait for boot command");
    while (!is_boot && ros::ok())
    {
        ros::spinOnce();
        rate.sleep();
    }
    // if (missionID == 1)
    //     ros::Duration(3).sleep();
    // if (missionID == 2)
    //     ros::Duration(6).sleep();
    ros::Duration(10).sleep();
    ROS_INFO("\033[36m System launched! \033[0m");
}

// state: 0:rdy 1:tracking 2:landing 3:tracking lost 4:timeout 5:done
// void Perceptor::subMissionOne(int *state, double timeout)
// {
//     bool flag = true;
//     object lastObj;
//     lastObj.timestamp = 0;
//     double lastVel_x = 0;
//     double lastVel_y = 0;
//     double lastX = 0;
//     double lastY = 0;
//     double lastlastX = 0;
//     double lastlastY = 0;
//     double alpha = 0.5;
//     while (flag)
//     {
//         if (*state == 5 || *state == 4)
//             flag = false;
//         ros::spinOnce();
//         ros::Rate rate(sample_rate);
//         rate.sleep();
//         uint64_t curTime = curPose.timestamp;
//         object obj;
//         if (dymObjects.empty() || static_cast<int64_t>(curTime - dymObjects.front().timestamp) <= -30000000)
//         {
//             *state = 3;
//             continue;
//         }
//         while (!dymObjects.empty())
//         {
//             obj = dymObjects.front();
//             dymObjects.pop_front();
//             if (abs(static_cast<int64_t>(curTime - obj.timestamp)) <= 25000000) // 0.025s
//                 break;
//         }
//         if (lastObj.timestamp > 1000000000) // already initialized
//         {
//             LOG(INFO) << "timestamp " << static_cast<double>(curTime) / 1000000000;
//             LOG(INFO) << "obj pos" << obj.position.x() << " " << obj.position.y() << " cur pos: " << curPose.pos.x() << " " << curPose.pos.y() << " " << curPose.pos.z();
//             traj_point point;
//             lastX = (1 - alpha) * lastX + alpha * obj.position.x();
//             lastY = (1 - alpha) * lastY + alpha * obj.position.y();
//             point.pos_x = lastX;
//             point.pos_y = lastY;
//             point.pos_z = 1.5;

//             // relative speed
//             double diff_x = lastX - lastlastX;
//             double diff_y = lastY - lastlastY;
//             lastlastX = lastX;
//             lastlastY = lastY;
//             double norm_diff_pos = sqrt(diff_x * diff_x + diff_y * diff_y);
//             double objAng = atan2(diff_y, diff_x);
//             double objTheta = objAng - curPose.yaw;

//             double time = (static_cast<double>(obj.timestamp - lastObj.timestamp) / 1000000000);
//             double vel_x = norm_diff_pos * cos(objTheta) / time;
//             double vel_y = norm_diff_pos * sin(objTheta) / time;
//             LOG(INFO) << "diff time " << time << " diff pos " << diff_x << " " << diff_y << " obj theta " << objTheta << " curPose.yaw" << curPose.yaw << "objAng " << objAng;
//             double filtered_x = (1 - 0.025) * lastVel_x + 0.025 * vel_x;
//             double filtered_y = (1 - 0.025) * lastVel_y + 0.025 * vel_y;
//             LOG(INFO) << "vel " << vel_x << " " << vel_y;
//             point.vel_x = filtered_x;
//             point.vel_y = filtered_y;
//             point.vel_z = 0;
//             point.a_x = 0;
//             point.a_y = 0;
//             point.a_z = 0;
//             if (point.vel_x == 0 && point.vel_y == 0)
//                 point.yaw = 0;
//             else if (point.vel_x == 0 && point.vel_y > 0)
//                 point.yaw = PI / 2;
//             else if (point.vel_x == 0 && point.vel_y < 0)
//                 point.yaw = -PI / 2;
//             else
//                 point.yaw = point.vel_y / point.vel_x;
//             point.yaw = 0;
//             point.yaw_rate = 0;
//             publishPoint(point);
//         }
//         else // not initialized
//         {
//             traj_point point;
//             point.pos_x = obj.position.x();
//             point.pos_y = obj.position.y();
//             point.pos_z = 1.5;
//             point.vel_x = 0;
//             point.vel_y = 0;
//             point.vel_z = 0;
//             point.a_x = 0;
//             point.a_y = 0;
//             point.a_z = 0;
//             point.yaw = 0;
//             point.yaw_rate = 0;
//             publishPoint(point);
//         }
//         lastObj = obj;
//     }
// }