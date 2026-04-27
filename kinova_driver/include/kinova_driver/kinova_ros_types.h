/**
 *      _____
 *     /  _  \
 *    / _/ \  \
 *   / / \_/   \
 *  /  \_/  _   \  ___  _    ___   ___   ____   ____   ___   _____  _   _
 *  \  / \_/ \  / /  _\| |  | __| / _ \ | ++ \ | ++ \ / _ \ |_   _|| | | |
 *   \ \_/ \_/ /  | |  | |  | ++ | |_| || ++ / | ++_/| |_| |  | |  | +-+ |
 *    \  \_/  /   | |_ | |_ | ++ |  _  || |\ \ | |   |  _  |  | |  | +-+ |
 *     \_____/    \___/|___||___||_| |_||_| \_\|_|   |_| |_|  |_|  |_| |_|
 *             ROBOTICS™
 *
 *  File: kinova_ros_types.h
 *  Desc: Wrappers around Kinova types.
 *  Auth: Alex Bencz
 *
 *  Copyright (c) 2013, Clearpath Robotics, Inc.
 *  All Rights Reserved
 */

#ifndef KINOVA_DRIVER_KINOVA_TYPES_H
#define KINOVA_DRIVER_KINOVA_TYPES_H

#include <kinova/KinovaTypes.h>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/wrench.hpp>
#include <kinova_msgs/msg/joint_angles.hpp>
#include <kinova_msgs/msg/finger_position.hpp>
#include <kinova_msgs/msg/kinova_pose.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

#include <string>


namespace kinova
{

tf2::Quaternion EulerXYZ2Quaternion(float tx, float ty, float tz);

tf2::Matrix3x3 EulerXYZ2Matrix3x3(float tx, float ty, float tz);

void getEulerXYZ(tf2::Matrix3x3 &Rot_matrix, float &txf, float &tyf, float &tzf);

void getEulerXYZ(tf2::Quaternion &q, float &tx, float &ty, float &tz);

bool valid_kinovaRobotType(const std::string &robotType);

class KinovaException : public std::exception {};


class KinovaCommException : public KinovaException
{
 public:
    explicit KinovaCommException(const std::string& message, const int error_code);
    ~KinovaCommException() throw() {}

    const char* what() const throw();
 private:
    std::string desc_;
};


class KinovaPose : public CartesianInfo
{
 public:
    KinovaPose() {}
    explicit KinovaPose(const geometry_msgs::msg::Pose &pose);
    explicit KinovaPose(const CartesianInfo &pose);

    geometry_msgs::msg::Pose   constructPoseMsg();
    kinova_msgs::msg::KinovaPose constructKinovaPoseMsg();
    geometry_msgs::msg::Wrench constructWrenchMsg();
    void getQuaternion(tf2::Quaternion &q);

    bool isCloseToOther(const KinovaPose &, float position_tolerance, float EulerAngle_tolerance) const;
};


class KinovaAngles : public AngularInfo
{
 public:
    KinovaAngles() {}
    explicit KinovaAngles(const kinova_msgs::msg::JointAngles &angles);
    explicit KinovaAngles(const AngularInfo &angles);

    kinova_msgs::msg::JointAngles constructAnglesMsg();
    bool isCloseToOther(const KinovaAngles &, float tolerance) const;
    void applyShortestAngleDistanceTo(KinovaAngles target_angle);
};


class FingerAngles : public FingersPosition
{
 public:
    FingerAngles() {}
    explicit FingerAngles(const kinova_msgs::msg::FingerPosition &position);
    explicit FingerAngles(const FingersPosition &angle);

    kinova_msgs::msg::FingerPosition constructFingersMsg();
    bool isCloseToOther(const FingerAngles &, float tolerance) const;
};

}  // namespace kinova
#endif  // KINOVA_DRIVER_KINOVA_TYPES_H
