#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <vector>
#include <string>
#include <memory>

namespace pyroki {

// Basic types
using Vector3d = Eigen::Vector3d;
using Vector6d = Eigen::Matrix<double, 6, 1>;
using VectorXd = Eigen::VectorXd;
using Matrix3d = Eigen::Matrix3d;
using Matrix6d = Eigen::Matrix<double, 6, 6>;
using Matrix6Xd = Eigen::Matrix<double, 6, Eigen::Dynamic>;
using MatrixXd = Eigen::MatrixXd;
using Quaterniond = Eigen::Quaterniond;
using Isometry3d = Eigen::Isometry3d;

// SE(3) pose representation: [qw, qx, qy, qz, px, py, pz]
using Pose3d = Eigen::Matrix<double, 7, 1>;

// Joint types
enum class JointType {
    REVOLUTE,
    CONTINUOUS,
    PRISMATIC,
    FIXED,
    UNKNOWN
};

// Convert string to JointType
inline JointType stringToJointType(const std::string& type_str) {
    if (type_str == "revolute") return JointType::REVOLUTE;
    if (type_str == "continuous") return JointType::CONTINUOUS;
    if (type_str == "prismatic") return JointType::PRISMATIC;
    if (type_str == "fixed") return JointType::FIXED;
    return JointType::UNKNOWN;
}

// Helper function to convert Isometry3d to Pose3d [qw, qx, qy, qz, px, py, pz]
inline Pose3d isometryToPose(const Isometry3d& transform) {
    Pose3d pose;
    Quaterniond q(transform.rotation());
    pose << q.w(), q.x(), q.y(), q.z(), 
            transform.translation().x(), 
            transform.translation().y(), 
            transform.translation().z();
    return pose;
}

// Helper function to convert Pose3d to Isometry3d
inline Isometry3d poseToIsometry(const Pose3d& pose) {
    Isometry3d transform = Isometry3d::Identity();
    transform.translation() = pose.tail<3>();
    transform.linear() = Quaterniond(pose(0), pose(1), pose(2), pose(3)).toRotationMatrix();
    return transform;
}

} // namespace pyroki
