#pragma once

#include "types.h"
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <vector>
#include <string>
#include <memory>

namespace pyroki {

/**
 * Robot class wrapping Pinocchio model for forward kinematics and Jacobian computation
 */
class Robot {
public:
    Robot() = default;
    
    /**
     * Load robot from URDF file
     */
    static Robot fromURDFFile(const std::string& urdf_file_path);
    
    /**
     * Load robot from URDF string  
     */
    static Robot fromURDFString(const std::string& urdf_string);
    
    /**
     * Forward kinematics: compute world poses of all links
     * @param q Configuration vector (size = nq)
     * @return Vector of SE(3) poses for each link [qw, qx, qy, qz, px, py, pz]
     */
    std::vector<Pose3d> forwardKinematics(const VectorXd& q) const;
    
    /**
     * Get the pose of a specific frame/link by index
     */
    Pose3d getFramePose(const VectorXd& q, int frame_idx) const;
    
    /**
     * Get the pose of a specific frame/link by name
     */
    Pose3d getFramePose(const VectorXd& q, const std::string& frame_name) const;
    
    /**
     * Compute Jacobian for a specific frame in world frame
     * Returns 6xN matrix (linear velocity + angular velocity)
     */
    Matrix6Xd computeFrameJacobian(const VectorXd& q, const std::string& frame_name) const;
    
    /**
     * Compute Jacobian for a specific frame by index in world frame
     */
    Matrix6Xd computeFrameJacobian(const VectorXd& q, int frame_idx) const;
    
    // Getters
    int getNumJoints() const { return model_.nq; }
    int getNumVelocities() const { return model_.nv; }
    const pinocchio::Model& getModel() const { return model_; }
    pinocchio::Data& getData() const { return *data_; }
    
    /**
     * Get default joint configuration (neutral position)
     */
    VectorXd getDefaultConfig() const;
    
    /**
     * Get frame index by name
     */
    int getFrameIndex(const std::string& frame_name) const;

private:
    pinocchio::Model model_;
    mutable std::shared_ptr<pinocchio::Data> data_;
};

} // namespace pyroki
