#include "pyroki/robot.h"
#include "pyroki/solver.h"
#include <iostream>

int main() {
    std::string urdf_path = "../config/robot_description/panda/urdf/panda.urdf";
    pyroki::Robot robot(urdf_path);

    // 目标末端
    std::string target_link = "panda_hand";
    // Python示例目标位置
    Eigen::Vector3d target_pos(0.61, 0.0, 0.56);
    Eigen::Vector4d target_wxyz(0, 0, 1, 0);

    // 构造目标位姿
    pyroki::Pose3d target_pose;
    target_pose.position = target_pos;
    target_pose.orientation = target_wxyz;

    // IK求解器
    pyroki::NonlinearIKSolver solver(robot);
    pyroki::NonlinearIKSolver::Options options;
    options.max_iterations = 100;
    options.position_tolerance = 1e-3;
    options.orientation_tolerance = 1e-3;
    options.verbose = true;

    Eigen::VectorXd result_config;
    bool success = solver.solve(target_pose, target_link, result_config, options);
    if (success) {
        std::cout << "IK求解成功! 结果配置: " << result_config.transpose() << std::endl;
    } else {
        std::cout << "IK求解失败!" << std::endl;
    }
    return 0;
}
