#include "pyroki/robot.h"
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/spatial/se3.hpp>
#include <stdexcept>

namespace pyroki {

Robot Robot::fromURDFFile(const std::string& urdf_file_path) {
    Robot robot;
    // Build model from URDF file
    pinocchio::urdf::buildModel(urdf_file_path, robot.model_);
    // Create data structure for computations
    robot.data_ = std::make_shared<pinocchio::Data>(robot.model_);
    return robot;
}

Robot Robot::fromURDFString(const std::string& urdf_string) {
    Robot robot;
    // Build model from URDF string
    pinocchio::urdf::buildModelFromXML(urdf_string, robot.model_);
    // Create data structure for computations
    robot.data_ = std::make_shared<pinocchio::Data>(robot.model_);
    return robot;
}

VectorXd Robot::getDefaultConfig() const {
    // Return neutral configuration (zeros for most joints)
    return pinocchio::neutral(model_);
}

std::vector<Pose3d> Robot::forwardKinematics(const VectorXd& q) const {
    if (q.size() != model_.nq) {
        throw std::runtime_error("Configuration size mismatch: expected " + 
                                std::to_string(model_.nq) + ", got " + std::to_string(q.size()));
    }
    
    // Compute forward kinematics
    pinocchio::forwardKinematics(model_, *data_, q);
    
    // Update all frame placements
    pinocchio::updateFramePlacements(model_, *data_);
    
    // Convert all joint placements to Pose3d format
    std::vector<Pose3d> poses;
    poses.reserve(model_.njoints);
    
    for (int i = 0; i < model_.njoints; ++i) {
        const pinocchio::SE3& placement = data_->oMi[i];
        Pose3d pose;
        Eigen::Quaterniond q(placement.rotation());
        pose << q.w(), q.x(), q.y(), q.z(),
                placement.translation().x(),
                placement.translation().y(),
                placement.translation().z();
        poses.push_back(pose);
    }
    
    return poses;
}

Pose3d Robot::getFramePose(const VectorXd& q, int frame_idx) const {
    if (q.size() != model_.nq) {
        throw std::runtime_error("Configuration size mismatch");
    }
    
    if (frame_idx < 0 || frame_idx >= static_cast<int>(model_.nframes)) {
        throw std::runtime_error("Frame index out of range");
    }
    
    // Compute forward kinematics and update frames
    pinocchio::forwardKinematics(model_, *data_, q);
    pinocchio::updateFramePlacement(model_, *data_, frame_idx);
    
    // Get frame placement and convert to Pose3d
    const pinocchio::SE3& placement = data_->oMf[frame_idx];
    Pose3d pose;
    Eigen::Quaterniond quat(placement.rotation());
    pose << quat.w(), quat.x(), quat.y(), quat.z(),
            placement.translation().x(),
            placement.translation().y(),
            placement.translation().z();
    return pose;
}

Pose3d Robot::getFramePose(const VectorXd& q, const std::string& frame_name) const {
    int frame_idx = getFrameIndex(frame_name);
    return getFramePose(q, frame_idx);
}

Matrix6Xd Robot::computeFrameJacobian(const VectorXd& q, const std::string& frame_name) const {
    int frame_idx = getFrameIndex(frame_name);
    return computeFrameJacobian(q, frame_idx);
}

Matrix6Xd Robot::computeFrameJacobian(const VectorXd& q, int frame_idx) const {
    if (q.size() != model_.nq) {
        throw std::runtime_error("Configuration size mismatch");
    }
    
    if (frame_idx < 0 || frame_idx >= static_cast<int>(model_.nframes)) {
        throw std::runtime_error("Frame index out of range");
    }
    
    // Compute forward kinematics (needed for Jacobian)
    pinocchio::forwardKinematics(model_, *data_, q);
    
    // Compute Jacobian for the frame in WORLD frame
    Matrix6Xd J(6, model_.nv);
    J.setZero();
    pinocchio::computeFrameJacobian(model_, *data_, q, frame_idx, 
                                    pinocchio::WORLD, J);
    
    return J;
}

int Robot::getFrameIndex(const std::string& frame_name) const {
    if (!model_.existFrame(frame_name)) {
        throw std::runtime_error("Frame not found: " + frame_name);
    }
    return model_.getFrameId(frame_name);
}

} // namespace pyroki
