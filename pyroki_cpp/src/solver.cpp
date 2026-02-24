#include "pyroki/solver.h"
#include <iostream>
#include <cmath>
#include <optional>

namespace pyroki {

// ============================================================================
// NonlinearIKSolver Implementation (Ceres-based)
// ============================================================================

bool NonlinearIKSolver::solve(const Pose3d& target_pose,
                               const std::string& target_frame,
                               VectorXd& result_config,
                               const Options& options) {
    // Use default configuration as initial guess
    VectorXd initial_config = robot_.getDefaultConfig();
    return solve(target_pose, target_frame, initial_config, 50.0, 10.0, result_config, options);
}

bool NonlinearIKSolver::solve(const Pose3d& target_pose,
                               const std::string& target_frame,
                               const VectorXd& initial_config,
                               double pos_weight,
                               double ori_weight,
                               VectorXd& result_config,
                               const Options& options) {
    // Initialize result with initial config
    result_config = initial_config;
    
    // Build problem
    ceres::Problem problem;
    
    // Add pose residual with analytical Jacobian from Pinocchio
    // Python默认权重 pos=50, ori=10
    ceres::CostFunction* pose_cost = 
        costs::PoseResidual::Create(&robot_, target_frame, target_pose, 
                                   pos_weight, ori_weight);
    problem.AddResidualBlock(pose_cost, nullptr, result_config.data());
    
    // Get joint limits from Pinocchio model
    const pinocchio::Model& model = robot_.getModel();
    VectorXd lower_limits = model.lowerPositionLimit;
    VectorXd upper_limits = model.upperPositionLimit;
    
    // Add joint limit residual if limits exist
    if (lower_limits.size() == model.nq && upper_limits.size() == model.nq) {
        ceres::CostFunction* limit_cost = 
            costs::JointLimitResidual::Create(model.nq, lower_limits, upper_limits, 10.0);
        problem.AddResidualBlock(limit_cost, nullptr, result_config.data());
        
        // Set parameter bounds
        for (int i = 0; i < model.nq; ++i) {
            problem.SetParameterLowerBound(result_config.data(), i, lower_limits(i));
            problem.SetParameterUpperBound(result_config.data(), i, upper_limits(i));
        }
    }
    
    // Add regularization
    VectorXd rest_config = robot_.getDefaultConfig();
    ceres::CostFunction* rest_cost = 
        costs::RestResidual::Create(model.nq, rest_config, 0.001); // 降低正则权重
    problem.AddResidualBlock(rest_cost, nullptr, result_config.data());
    
    // Configure solver with Levenberg-Marquardt algorithm
    ceres::Solver::Options solver_options;
    solver_options.max_num_iterations = options.max_iterations;
    solver_options.function_tolerance = options.function_tolerance;
    solver_options.gradient_tolerance = options.gradient_tolerance;
    solver_options.parameter_tolerance = options.parameter_tolerance;
    solver_options.linear_solver_type = ceres::DENSE_QR;
    solver_options.trust_region_strategy_type = ceres::LEVENBERG_MARQUARDT;
    solver_options.minimizer_progress_to_stdout = options.verbose;
    solver_options.check_gradients = false;  // Disable gradient checking for performance
    
    // Solve
    ceres::Solver::Summary summary;
    ceres::Solve(solver_options, &problem, &summary);
    
    if (options.verbose) {
        std::cout << summary.FullReport() << std::endl;
    } else if (!summary.IsSolutionUsable()) {
        std::cerr << "Ceres solver failed: " << summary.message << std::endl;
    }
    
    return summary.IsSolutionUsable();
}

// ============================================================================
// QPIKSolver Implementation (QP-based velocity-level)
// ============================================================================

Vector6d QPIKSolver::computePoseError(const Pose3d& current, const Pose3d& target) const {
    Isometry3d T_current = poseToIsometry(current);
    Isometry3d T_target = poseToIsometry(target);
    
    // Pose error: T_error = T_target * T_current^-1 (in current frame)
    Isometry3d T_error = T_current.inverse() * T_target;
    
    // Linear error (position difference in world frame)
    Vector3d pos_error = T_target.translation() - T_current.translation();
    
    // Angular error (axis-angle representation)
    Eigen::AngleAxisd aa(T_error.rotation());
    Vector3d ori_error = aa.angle() * aa.axis();
    
    // Return [angular; linear] format (Pinocchio convention)
    Vector6d error;
    error << ori_error, pos_error;
    return error;
}

bool QPIKSolver::solve(const Pose3d& target_pose,
                       const std::string& target_frame,
                       VectorXd& result_config,
                       const Options& options) {
    // Use default configuration as initial guess
    VectorXd initial_config = robot_.getDefaultConfig();
    return solve(target_pose, target_frame, initial_config, result_config, options);
}

bool QPIKSolver::solve(const Pose3d& target_pose,
                       const std::string& target_frame,
                       const VectorXd& initial_config,
                       VectorXd& result_config,
                       const Options& options) {
    return solve(target_pose, target_frame, initial_config, 
                options.position_gain, options.orientation_gain, 
                result_config, options);
}

bool QPIKSolver::solve(const Pose3d& target_pose,
                       const std::string& target_frame,
                       const VectorXd& initial_config,
                       double pos_gain,
                       double ori_gain,
                       VectorXd& result_config,
                       const Options& options) {
    
    const pinocchio::Model& model = robot_.getModel();
    int nv = model.nv;
    
    // Initialize current configuration
    result_config = initial_config;
    
    // Get joint limits
    VectorXd q_min = model.lowerPositionLimit;
    VectorXd q_max = model.upperPositionLimit;
    
    if (options.verbose) {
        std::cout << "=== QP-based IK Solver ===" << std::endl;
        std::cout << "DOF: " << nv << std::endl;
        std::cout << "Max iterations: " << options.max_iterations << std::endl;
    }
    
    bool converged = false;
    
    for (int iter = 0; iter < options.max_iterations; ++iter) {
        // Compute current pose
        Pose3d current_pose = robot_.getFramePose(result_config, target_frame);
        
        // Compute pose error
        Vector6d error = computePoseError(current_pose, target_pose);
        
        // Apply gains to error (becomes desired velocity)
        Vector6d dx_desired;
        dx_desired.head<3>() = error.head<3>() * ori_gain;  // angular
        dx_desired.tail<3>() = error.tail<3>() * pos_gain;  // linear
        
        // Check convergence
        double pos_error = error.tail<3>().norm();
        double ori_error = error.head<3>().norm();
        
        if (options.verbose && iter % 10 == 0) {
            std::cout << "Iter " << iter 
                      << " | pos_err: " << pos_error 
                      << " | ori_err: " << ori_error << std::endl;
        }
        
        if (pos_error < options.position_tolerance && 
            ori_error < options.orientation_tolerance) {
            converged = true;
            if (options.verbose) {
                std::cout << "✓ Converged at iteration " << iter << std::endl;
            }
            break;
        }
        
        // Compute Jacobian
        Matrix6Xd J = robot_.computeFrameJacobian(result_config, target_frame);
        
        // Setup QP problem: min 0.5 * dq^T * H * dq + g^T * dq
        // where H = J^T*J + lambda*I, g = -J^T*dx_desired
        MatrixXd H = J.transpose() * J + options.damping * MatrixXd::Identity(nv, nv);
        VectorXd g = -J.transpose() * dx_desired;
        
        // Velocity bounds based on joint limits
        VectorXd dq_min = (q_min - result_config) / options.dt;
        VectorXd dq_max = (q_max - result_config) / options.dt;
        
        // Clamp velocity bounds (reasonable range)
        double max_vel = 10.0;  // rad/s or m/s
        dq_min = dq_min.cwiseMax(-max_vel);
        dq_max = dq_max.cwiseMin(max_vel);
        
        // Solve QP using proxsuite
        // QP formulation: min 0.5*x'Hx + g'x  s.t. l_box <= x <= u_box
        // proxsuite: box constraints支持（部分版本第4个参数为bool）
        proxsuite::proxqp::dense::QP<double> qp(nv, 0, 0, true);
        qp.init(H, g, 
            std::nullopt, std::nullopt,  // A, b (equality constraints)
            std::nullopt, std::nullopt, std::nullopt,  // C, l, u (inequality constraints)
            dq_min, dq_max);  // box constraints (variable bounds)
        qp.settings.eps_abs = 1.e-6;
        qp.settings.eps_rel = 0.;
        qp.settings.verbose = false;
        qp.solve();
        
        // Check if QP solved successfully
        if (qp.results.info.status != proxsuite::proxqp::QPSolverOutput::PROXQP_SOLVED) {
            if (options.verbose) {
                std::cout << "✗ QP solver failed at iteration " << iter << std::endl;
            }
            return false;
        }
        
        // Get solution (joint velocities)
        VectorXd dq = qp.results.x;
        
        // Integrate: q_new = q + dt * dq
        result_config += options.dt * dq;
        
        // Clamp to joint limits
        result_config = result_config.cwiseMax(q_min).cwiseMin(q_max);
    }
    
    if (!converged && options.verbose) {
        std::cout << "✗ Failed to converge within " << options.max_iterations 
                  << " iterations" << std::endl;
    }
    
    return converged;
}

} // namespace pyroki
