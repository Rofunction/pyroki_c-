#pragma once

#include "pyroki/types.h"
#include "pyroki/robot.h"
#include <ceres/ceres.h>
#include <ceres/rotation.h>

namespace pyroki {
namespace costs {

/**
 * Pose residual cost function for Ceres with Pinocchio backend
 * Minimizes the difference between target pose and actual end-effector pose
 */
class PoseResidual : public ceres::CostFunction {
public:
    PoseResidual(const Robot* robot, 
                 const std::string& target_frame,
                 const Pose3d& target_pose,
                 double pos_weight = 1.0,
                 double ori_weight = 1.0)
        : robot_(robot),
          target_frame_(target_frame),
          target_pose_(target_pose),
          pos_weight_(pos_weight),
          ori_weight_(ori_weight) {
        
        set_num_residuals(6);
        mutable_parameter_block_sizes()->push_back(robot->getNumJoints());
    }
    
    virtual ~PoseResidual() {}
    
    virtual bool Evaluate(double const* const* parameters,
                         double* residuals,
                         double** jacobians) const override {
        // Extract configuration
        const double* config_ptr = parameters[0];
        Eigen::Map<const VectorXd> config(config_ptr, robot_->getNumJoints());
        
        // Compute current pose
        Pose3d actual_pose = robot_->getFramePose(config, target_frame_);
        
        // Compute pose error
        Isometry3d T_actual = poseToIsometry(actual_pose);
        Isometry3d T_target = poseToIsometry(target_pose_);
        Isometry3d T_error = T_actual.inverse() * T_target;
        
        // Extract position and orientation error
        Vector3d pos_error = T_error.translation();
        
        // Orientation error (axis-angle)
        Eigen::AngleAxisd aa(T_error.rotation());
        Vector3d ori_error = aa.angle() * aa.axis();
        
        // Apply weights
        residuals[0] = pos_error(0) * pos_weight_;
        residuals[1] = pos_error(1) * pos_weight_;
        residuals[2] = pos_error(2) * pos_weight_;
        residuals[3] = ori_error(0) * ori_weight_;
        residuals[4] = ori_error(1) * ori_weight_;
        residuals[5] = ori_error(2) * ori_weight_;
        
        // If Jacobian needed, use Pinocchio's analytical Jacobian
        if (jacobians != nullptr && jacobians[0] != nullptr) {
            // Get frame Jacobian from Pinocchio (6 x nv, [v_angular; v_linear])
            Matrix6Xd J_frame = robot_->computeFrameJacobian(config, target_frame_);
            
            // Get dimensions
            int nq = robot_->getNumJoints();
            int nv = robot_->getNumVelocities();
            
            // Ceres expects Jacobian w.r.t. configuration (nq), but Pinocchio gives w.r.t. velocity (nv)
            // For most robots nv = nq, but we need to handle the general case
            Eigen::Map<Eigen::Matrix<double, 6, Eigen::Dynamic, Eigen::RowMajor>> 
                J_map(jacobians[0], 6, nq);
            
            // Initialize to zero (important for any extra columns if nq > nv)
            J_map.setZero();
            
            // Copy Pinocchio Jacobian (reorder rows and apply weights)
            // Pinocchio: [angular; linear] → Ceres output: [linear; angular]
            if (nv <= nq) {
                // Standard case: fill first nv columns
                // Row 0-2: linear velocity (weighted)
                J_map.block(0, 0, 1, nv) = J_frame.row(3) * pos_weight_;  // dx
                J_map.block(1, 0, 1, nv) = J_frame.row(4) * pos_weight_;  // dy
                J_map.block(2, 0, 1, nv) = J_frame.row(5) * pos_weight_;  // dz
                
                // Row 3-5: angular velocity (weighted)
                J_map.block(3, 0, 1, nv) = J_frame.row(0) * ori_weight_;  // omega_x
                J_map.block(4, 0, 1, nv) = J_frame.row(1) * ori_weight_;  // omega_y
                J_map.block(5, 0, 1, nv) = J_frame.row(2) * ori_weight_;  // omega_z
            } else {
                // Unusual case: velocity space larger than config space
                // Just copy what we can
                int cols = std::min(nv, nq);
                J_map.block(0, 0, 1, cols) = J_frame.block(3, 0, 1, cols) * pos_weight_;
                J_map.block(1, 0, 1, cols) = J_frame.block(4, 0, 1, cols) * pos_weight_;
                J_map.block(2, 0, 1, cols) = J_frame.block(5, 0, 1, cols) * pos_weight_;
                J_map.block(3, 0, 1, cols) = J_frame.block(0, 0, 1, cols) * ori_weight_;
                J_map.block(4, 0, 1, cols) = J_frame.block(1, 0, 1, cols) * ori_weight_;
                J_map.block(5, 0, 1, cols) = J_frame.block(2, 0, 1, cols) * ori_weight_;
            }
        }
        
        return true;
    }
    
    static ceres::CostFunction* Create(const Robot* robot,
                                       const std::string& target_frame,
                                       const Pose3d& target_pose,
                                       double pos_weight = 1.0,
                                       double ori_weight = 1.0) {
        return new PoseResidual(robot, target_frame, target_pose,
                               pos_weight, ori_weight);
    }

private:
    const Robot* robot_;
    std::string target_frame_;
    Pose3d target_pose_;
    double pos_weight_;
    double ori_weight_;
};

/**
 * Joint limit residual - simple barrier near limits
 */
class JointLimitResidual : public ceres::CostFunction {
public:
    JointLimitResidual(int num_joints,
                       const VectorXd& lower_limits,
                       const VectorXd& upper_limits,
                       double weight = 1.0)
        : num_joints_(num_joints),
          lower_limits_(lower_limits),
          upper_limits_(upper_limits),
          weight_(weight) {
        
        set_num_residuals(num_joints);
        mutable_parameter_block_sizes()->push_back(num_joints);
    }
    
    virtual ~JointLimitResidual() {}
    
    virtual bool Evaluate(double const* const* parameters,
                         double* residuals,
                         double** jacobians) const override {
        const double* config = parameters[0];
        
        // Compute residuals
        for (int i = 0; i < num_joints_; ++i) {
            double upper_violation = std::max(0.0, config[i] - upper_limits_(i));
            double lower_violation = std::max(0.0, lower_limits_(i) - config[i]);
            residuals[i] = (upper_violation + lower_violation) * weight_;
        }
        
        // Compute Jacobian if requested
        if (jacobians != nullptr && jacobians[0] != nullptr) {
            Eigen::Map<Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>>
                J(jacobians[0], num_joints_, num_joints_);
            J.setZero();
            
            // Jacobian is diagonal: d(residual[i])/d(config[j]) = weight * sign if i==j, else 0
            for (int i = 0; i < num_joints_; ++i) {
                if (config[i] > upper_limits_(i)) {
                    J(i, i) = weight_;  // d(upper_violation)/dq = 1
                } else if (config[i] < lower_limits_(i)) {
                    J(i, i) = -weight_;  // d(lower_violation)/dq = -1
                }
                // else J(i,i) = 0 (no violation, gradient is zero)
            }
        }
        
        return true;
    }
    
    static ceres::CostFunction* Create(int num_joints,
                                       const VectorXd& lower_limits,
                                       const VectorXd& upper_limits,
                                       double weight = 1.0) {
        return new JointLimitResidual(num_joints, lower_limits, upper_limits, weight);
    }

private:
    int num_joints_;
    VectorXd lower_limits_;
    VectorXd upper_limits_;
    double weight_;
};

/**
 * Regularization residual (prefer rest configuration)
 */
class RestResidual : public ceres::CostFunction {
public:
    RestResidual(int num_joints, const VectorXd& rest_config, double weight = 0.01)
        : num_joints_(num_joints), rest_config_(rest_config), weight_(weight) {
        
        set_num_residuals(num_joints);
        mutable_parameter_block_sizes()->push_back(num_joints);
    }
    
    virtual ~RestResidual() {}
    
    virtual bool Evaluate(double const* const* parameters,
                         double* residuals,
                         double** jacobians) const override {
        const double* config = parameters[0];
        
        // Compute residuals
        for (int i = 0; i < num_joints_; ++i) {
            residuals[i] = (config[i] - rest_config_(i)) * weight_;
        }
        
        // Compute Jacobian if requested  
        if (jacobians != nullptr && jacobians[0] != nullptr) {
            Eigen::Map<Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>>
                J(jacobians[0], num_joints_, num_joints_);
            J.setZero();
            
            // Jacobian is diagonal: d(residual[i])/d(config[j]) = weight if i==j, else 0
            for (int i = 0; i < num_joints_; ++i) {
                J(i, i) = weight_;
            }
        }
        
        return true;
    }
    
    static ceres::CostFunction* Create(int num_joints,
                                       const VectorXd& rest_config, 
                                       double weight = 0.01) {
        return new RestResidual(num_joints, rest_config, weight);
    }

private:
    int num_joints_;
    VectorXd rest_config_;
    double weight_;
};

} // namespace costs
} // namespace pyroki
