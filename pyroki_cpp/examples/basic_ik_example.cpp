#include <pyroki/robot.h>
#include <pyroki/solver.h>
#include <iostream>
#include <iomanip>
#include <filesystem>

using namespace pyroki;
namespace fs = std::filesystem;

int main(int argc, char** argv) {
    // Fixed URDF path (relative to project root)
    std::string urdf_file = "config/robot_description/tars/urdf/robot.urdf";
    std::string ee_frame = "right_wrist_roll_link";  // Default end-effector
    
    // Allow custom path and frame
    if (argc >= 2) {
        urdf_file = argv[1];
    }
    if (argc >= 3) {
        ee_frame = argv[2];
    }
    
    // Check file exists
    if (!fs::exists(urdf_file)) {
        std::cerr << "Error: URDF file not found: " << urdf_file << std::endl;
        std::cerr << "Please run from project root directory" << std::endl;
        return 1;
    }
    
    try {
        std::cout << "=== Basic IK Example (Ceres Solver) ===" << std::endl;
        std::cout << "Loading robot from: " << urdf_file << std::endl;
        Robot robot = Robot::fromURDFFile(urdf_file);
        
        const pinocchio::Model& model = robot.getModel();
        
        std::cout << "Robot loaded successfully!" << std::endl;
        std::cout << "  Joints (nq): " << model.nq << std::endl;
        std::cout << "  Velocities (nv): " << model.nv << std::endl;
        std::cout << "  Frames: " << model.nframes << std::endl;
        
        // Verify frame exists
        if (!model.existFrame(ee_frame)) {
            std::cerr << "Error: Frame '" << ee_frame << "' not found!" << std::endl;
            return 1;
        }
        
        std::cout << "\nEnd-effector frame: " << ee_frame << std::endl;
        
        // Get current end-effector pose at default config
        VectorXd default_config = robot.getDefaultConfig();
        Pose3d current_pose = robot.getFramePose(default_config, ee_frame);
        
        std::cout << "\n=== Current End-Effector Pose ===" << std::endl;
        std::cout << std::fixed << std::setprecision(4);
        std::cout << "Quaternion (w,x,y,z): [" 
                  << current_pose(0) << ", " << current_pose(1) << ", " 
                  << current_pose(2) << ", " << current_pose(3) << "]" << std::endl;
        std::cout << "Position (x,y,z): [" 
                  << current_pose(4) << ", " << current_pose(5) << ", " 
                  << current_pose(6) << "]" << std::endl;
        
        // Create a target pose (slight offset from current)
        Pose3d target_pose = current_pose;
        target_pose(4) += 0.05;  // Move 5cm in X
        target_pose(5) += 0.03;  // Move 3cm in Y
        target_pose(6) += 0.02;  // Move 2cm in Z
        
        std::cout << "\n=== Target End-Effector Pose ===" << std::endl;
        std::cout << "Quaternion (w,x,y,z): [" 
                  << target_pose(0) << ", " << target_pose(1) << ", " 
                  << target_pose(2) << ", " << target_pose(3) << "]" << std::endl;
        std::cout << "Position (x,y,z): [" 
                  << target_pose(4) << ", " << target_pose(5) << ", " 
                  << target_pose(6) << "]" << std::endl;
        
        std::cout << "\n=== Solving IK ===" << std::endl;
        
        // Solve IK
        IKSolver solver(robot);
        IKSolver::Options options;
        options.verbose = true;
        options.max_iterations = 100;
        
        VectorXd result_config;
        bool success = solver.solve(target_pose, ee_frame, default_config, 
                                   1.0, 1.0, result_config, options);
        
        if (success) {
            std::cout << "\n✓ IK solved successfully!" << std::endl;
            std::cout << "\nResult configuration:" << std::endl;
            std::cout << result_config.transpose() << std::endl;
            
            // Verify result
            Pose3d achieved_pose = robot.getFramePose(result_config, ee_frame);
            std::cout << "\n=== Achieved End-Effector Pose ===" << std::endl;
            std::cout << "Quaternion (w,x,y,z): [" 
                      << achieved_pose(0) << ", " << achieved_pose(1) << ", " 
                      << achieved_pose(2) << ", " << achieved_pose(3) << "]" << std::endl;
            std::cout << "Position (x,y,z): [" 
                      << achieved_pose(4) << ", " << achieved_pose(5) << ", " 
                      << achieved_pose(6) << "]" << std::endl;
            
            // Compute error
            Vector3d pos_error = target_pose.tail<3>() - achieved_pose.tail<3>();
            std::cout << "\nPosition error (m): " << pos_error.norm() << std::endl;
            std::cout << "Error vector: [" << pos_error.transpose() << "]" << std::endl;
            
            // Check joint limits
            bool within_limits = true;
            for (int i = 0; i < model.nq; ++i) {
                if (result_config(i) < model.lowerPositionLimit(i) ||
                    result_config(i) > model.upperPositionLimit(i)) {
                    within_limits = false;
                    std::cout << "Warning: Joint " << i << " (" << model.names[i+1] 
                              << ") exceeds limits!" << std::endl;
                }
            }
            
            if (within_limits) {
                std::cout << "✓ All joints within limits" << std::endl;
            }
            
        } else {
            std::cout << "\n✗ IK failed to converge!" << std::endl;
            return 1;
        }
        
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
    
    return 0;
}
