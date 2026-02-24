#pragma once

#include "types.h"
#include "robot.h"
#include "costs/residuals.h"
#include <ceres/ceres.h>
#include <proxsuite/proxqp/dense/dense.hpp>

namespace pyroki {

/**
 * Nonlinear IK solver using Ceres (Levenberg-Marquardt)
 * 
 * Similar to the jaxls-based solver in Python version.
 * Uses trust-region optimization with analytical Jacobians from Pinocchio.
 * 
 * Pros: High accuracy, robust convergence
 * Cons: Slower than QP methods (not suitable for real-time control)
 * Use case: Offline trajectory planning, high-precision IK
 */
class NonlinearIKSolver {
public:
    struct Options {
        int max_iterations = 100;
        double function_tolerance = 1e-6;
        double gradient_tolerance = 1e-10;
        double parameter_tolerance = 1e-8;
        bool verbose = false;
    };
    
    NonlinearIKSolver(const Robot& robot) : robot_(robot) {}
    
    /**
     * Solve IK for a single target pose
     */
    bool solve(const Pose3d& target_pose,
               const std::string& target_frame,
               VectorXd& result_config,
               const Options& options);
    
    /**
     * Solve IK with initial guess
     */
    bool solve(const Pose3d& target_pose,
               const std::string& target_frame,
               const VectorXd& initial_config,
               VectorXd& result_config,
               const Options& options);
    
    /**
     * Solve IK with custom weights
     */
    bool solve(const Pose3d& target_pose,
               const std::string& target_frame,
               const VectorXd& initial_config,
               double pos_weight,
               double ori_weight,
               VectorXd& result_config,
               const Options& options);

private:
    const Robot& robot_;
};

/**
 * QP-based IK solver using velocity-level kinematics
 * 
 * Linearizes kinematics at each iteration and solves a quadratic program.
 * Uses proxsuite for fast QP solving.
 * 
 * Formulation:
 *   min ||J*dq - dx_desired||^2 + lambda*||dq||^2
 *   s.t. q_min <= q + dt*dq <= q_max
 * 
 * Where:
 *   J: Jacobian matrix (6 x nv) from Pinocchio
 *   dq: joint velocities (to be solved)
 *   dx_desired: desired task-space velocity (proportional to pose error)
 * 
 * Pros: Fast (suitable for real-time control), easy to add constraints
 * Cons: Lower accuracy than nonlinear methods
 * Use case: Real-time control, online planning
 */
class QPIKSolver {
public:
    struct Options {
        int max_iterations = 50;
        double position_tolerance = 1e-4;      // meters
        double orientation_tolerance = 1e-4;   // radians
        double dt = 0.1;                       // timestep for integration
        double damping = 1e-6;                 // regularization weight
        double position_gain = 1.0;            // proportional gain for position
        double orientation_gain = 1.0;         // proportional gain for orientation
        bool verbose = false;
    };
    
    QPIKSolver(const Robot& robot) : robot_(robot) {}
    
    /**
     * Solve IK using QP method
     */
    bool solve(const Pose3d& target_pose,
               const std::string& target_frame,
               VectorXd& result_config,
               const Options& options);
    
    /**
     * Solve IK with initial guess
     */
    bool solve(const Pose3d& target_pose,
               const std::string& target_frame,
               const VectorXd& initial_config,
               VectorXd& result_config,
               const Options& options);
    
    /**
     * Solve IK with custom gains
     */
    bool solve(const Pose3d& target_pose,
               const std::string& target_frame,
               const VectorXd& initial_config,
               double pos_gain,
               double ori_gain,
               VectorXd& result_config,
               const Options& options);

private:
    const Robot& robot_;
    
    /**
     * Compute pose error in SE(3)
     * Returns 6D error: [angular_error; linear_error]
     */
    Vector6d computePoseError(const Pose3d& current, const Pose3d& target) const;
};

// Type aliases for backward compatibility
using IKSolver = NonlinearIKSolver;

} // namespace pyroki
