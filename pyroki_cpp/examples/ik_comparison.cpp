#include <pyroki/robot.h>
#include <pyroki/solver.h>
#include <iostream>
#include <iomanip>
#include <chrono>
#include <vector>
#include <filesystem>

using namespace pyroki;
namespace fs = std::filesystem;

void printPose(const std::string& title, const Pose3d& pose) {
    std::cout << title << std::endl;
    std::cout << std::fixed << std::setprecision(4);
    std::cout << "  Position (x,y,z): [" 
              << pose(4) << ", " << pose(5) << ", " << pose(6) << "]" << std::endl;
    std::cout << "  Quaternion (w,x,y,z): [" 
              << pose(0) << ", " << pose(1) << ", " 
              << pose(2) << ", " << pose(3) << "]" << std::endl;
}

void testSingleArm(const Robot& robot, const std::string& ee_frame) {
    const pinocchio::Model& model = robot.getModel();
    
    std::cout << "\n" << std::string(70, '=') << std::endl;
    std::cout << "Testing End-Effector: " << ee_frame << std::endl;
    std::cout << std::string(70, '=') << std::endl;
    
    // Get current pose
    VectorXd default_config = robot.getDefaultConfig();
    Pose3d current_pose = robot.getFramePose(default_config, ee_frame);
    
    printPose("\nCurrent Pose:", current_pose);
    
    // Create target pose (offset from current)
    Pose3d target_pose = current_pose;
    target_pose(4) -= 0.05;  // 5cm in X
    target_pose(5) -= 0.05;  // 5cm in Y
    target_pose(6) -= 0.05;  // 5cm in Z
    
    printPose("Target Pose:", target_pose);
    
    // =============================================================
    // Method 1: Ceres-based nonlinear least squares (Levenberg-Marquardt)
    // =============================================================
    std::cout << "\n--- Method 1: Ceres Nonlinear Least Squares ---" << std::endl;
    
    NonlinearIKSolver ceres_solver(robot);
    NonlinearIKSolver::Options ceres_options;
    ceres_options.verbose = false;
    ceres_options.max_iterations = 100;
    
    VectorXd ceres_result;
    auto ceres_start = std::chrono::high_resolution_clock::now();
    bool ceres_success = ceres_solver.solve(target_pose, ee_frame, default_config,
                                           1.0, 1.0, ceres_result, ceres_options);
    auto ceres_end = std::chrono::high_resolution_clock::now();
    auto ceres_duration = std::chrono::duration_cast<std::chrono::microseconds>(ceres_end - ceres_start);
    
    if (ceres_success) {
        Pose3d ceres_achieved = robot.getFramePose(ceres_result, ee_frame);
        Vector3d ceres_pos_error = target_pose.tail<3>() - ceres_achieved.tail<3>();
        
        std::cout << "✓ Success" << std::endl;
        std::cout << "  Time: " << ceres_duration.count() / 1000.0 << " ms" << std::endl;
        std::cout << "  Position error: " << ceres_pos_error.norm() * 1000.0 << " mm" << std::endl;
    } else {
        std::cout << "✗ Failed" << std::endl;
    }
    
    // =============================================================
    // Method 2: QP-based velocity-level IK
    // =============================================================
    std::cout << "\n--- Method 2: QP Velocity-Level IK ---" << std::endl;
    
    QPIKSolver qp_solver(robot);
    QPIKSolver::Options qp_options;
    qp_options.verbose = false;
    qp_options.max_iterations = 100;
    qp_options.position_tolerance = 1e-4;
    qp_options.orientation_tolerance = 1e-4;
    qp_options.dt = 0.1;
    qp_options.damping = 1e-6;
    qp_options.position_gain = 5.0;
    qp_options.orientation_gain = 3.0;
    
    VectorXd qp_result;
    auto qp_start = std::chrono::high_resolution_clock::now();
    bool qp_success = qp_solver.solve(target_pose, ee_frame, default_config,
                                     qp_result, qp_options);
    auto qp_end = std::chrono::high_resolution_clock::now();
    auto qp_duration = std::chrono::duration_cast<std::chrono::microseconds>(qp_end - qp_start);
    
    if (qp_success) {
        Pose3d qp_achieved = robot.getFramePose(qp_result, ee_frame);
        Vector3d qp_pos_error = target_pose.tail<3>() - qp_achieved.tail<3>();
        
        std::cout << "✓ Success" << std::endl;
        std::cout << "  Time: " << qp_duration.count() / 1000.0 << " ms" << std::endl;
        std::cout << "  Position error: " << qp_pos_error.norm() * 1000.0 << " mm" << std::endl;
    } else {
        std::cout << "✗ Failed" << std::endl;
    }
    
    // Summary for this arm
    std::cout << "\n--- Summary for " << ee_frame << " ---" << std::endl;
    if (ceres_success && qp_success) {
        double speedup = (double)ceres_duration.count() / qp_duration.count();
        std::cout << "Both methods succeeded!" << std::endl;
        std::cout << "Ceres: " << ceres_duration.count() / 1000.0 << " ms" << std::endl;
        std::cout << "QP:    " << qp_duration.count() / 1000.0 << " ms" << std::endl;
        
        if (speedup > 1.0) {
            std::cout << "QP is " << std::fixed << std::setprecision(2) 
                     << speedup << "x faster" << std::endl;
        } else {
            std::cout << "Ceres is " << std::fixed << std::setprecision(2) 
                     << (1.0/speedup) << "x faster" << std::endl;
        }
        
        // Configuration difference
        VectorXd config_diff = ceres_result - qp_result;
        std::cout << "Config difference (RMS): " 
                 << std::sqrt(config_diff.squaredNorm() / model.nq) 
                 << " rad" << std::endl;
    } else if (ceres_success) {
        std::cout << "Only Ceres succeeded" << std::endl;
    } else if (qp_success) {
        std::cout << "Only QP succeeded" << std::endl;
    } else {
        std::cout << "Both methods failed" << std::endl;
    }
}

int main(int argc, char** argv) {
    // Fixed URDF path relative to project root
    std::string urdf_file = "../config/robot_description/tars/urdf/robot.urdf";
    
    // Check if custom path provided
    if (argc >= 2) {
        urdf_file = argv[1];
    }
    
    // Check if file exists
    if (!fs::exists(urdf_file)) {
        std::cerr << "Error: URDF file not found: " << urdf_file << std::endl;
        std::cerr << "Please run from project root directory or provide valid path" << std::endl;
        return 1;
    }
    
    // End-effector frames (default: dual arm)
    std::vector<std::string> ee_frames;
    if (argc >= 3) {
        // User specified frame(s)
        for (int i = 2; i < argc; ++i) {
            ee_frames.push_back(argv[i]);
        }
    } else {
        // Default: test both arms
        ee_frames = {"right_wrist_roll_link", "left_wrist_roll_link"};
    }
    
    try {
        std::cout << "\n" << std::string(70, '=') << std::endl;
        std::cout << "=== IK Solver Comparison: Ceres vs QP ===" << std::endl;
        std::cout << std::string(70, '=') << std::endl;
        std::cout << "Loading robot from: " << urdf_file << std::endl;
        
        Robot robot = Robot::fromURDFFile(urdf_file);
        const pinocchio::Model& model = robot.getModel();
        
        std::cout << "Robot loaded successfully!" << std::endl;
        std::cout << "  DOF: " << model.nq << std::endl;
        std::cout << "  Frames: " << model.nframes << std::endl;
        std::cout << "\nTesting " << ee_frames.size() << " end-effector(s):" << std::endl;
        for (const auto& frame : ee_frames) {
            std::cout << "  - " << frame << std::endl;
        }
        
        // Test each end-effector
        for (const auto& ee_frame : ee_frames) {
            // Verify frame exists
            if (!model.existFrame(ee_frame)) {
                std::cerr << "\nWarning: Frame '" << ee_frame << "' not found in model!" << std::endl;
                std::cerr << "Available frames:" << std::endl;
                for (size_t i = 0; i < model.frames.size(); ++i) {
                    std::cerr << "  - " << model.frames[i].name << std::endl;
                }
                continue;
            }
            
            testSingleArm(robot, ee_frame);
        }
        
        std::cout << "\n" << std::string(70, '=') << std::endl;
        std::cout << "All tests completed!" << std::endl;
        std::cout << std::string(70, '=') << std::endl;
        
    } catch (const std::exception& e) {
        std::cerr << "\nError: " << e.what() << std::endl;
        return 1;
    }
    
    return 0;
}
