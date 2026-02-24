#include <pyroki/robot.h>
#include <iostream>
#include <iomanip>

using namespace pyroki;

int main(int argc, char** argv) {
    std::string urdf_file = "../config/robot_description/tars/urdf/robot.urdf";
    if (argc >= 2) {
        urdf_file = argv[1];
    }
    
    try {
        std::cout << "=== Robot Model Information ===" << std::endl;
        std::cout << "Loading: " << urdf_file << "\n" << std::endl;
        
        Robot robot = Robot::fromURDFFile(urdf_file);
        const pinocchio::Model& model = robot.getModel();
        
        std::cout << "=== Dimensions ===" << std::endl;
        std::cout << "nq (configuration dim):  " << model.nq << std::endl;
        std::cout << "nv (velocity dim):       " << model.nv << std::endl;
        std::cout << "njoints (num joints):    " << model.njoints << std::endl;
        std::cout << "nbodies:                 " << model.nbodies << std::endl;
        std::cout << "nframes:                 " << model.nframes << std::endl;
        
        std::cout << "\n=== Root Joint ===" << std::endl;
        if (model.njoints > 0) {
            std::cout << "Root joint name: " << model.names[0] << std::endl;
            std::cout << "Root joint type: " << model.joints[0].shortname() << std::endl;
        }
        
        std::cout << "\n=== Joint Information ===" << std::endl;
        std::cout << std::left << std::setw(5) << "ID" 
                  << std::setw(35) << "Name" 
                  << std::setw(20) << "Type"
                  << std::setw(8) << "nq"
                  << std::setw(8) << "nv"
                  << std::setw(10) << "idx_q"
                  << std::setw(10) << "idx_v"
                  << std::endl;
        std::cout << std::string(100, '-') << std::endl;
        
        for (int i = 0; i < model.njoints; ++i) {
            std::cout << std::left << std::setw(5) << i
                      << std::setw(35) << model.names[i]
                      << std::setw(20) << model.joints[i].shortname()
                      << std::setw(8) << model.joints[i].nq()
                      << std::setw(8) << model.joints[i].nv()
                      << std::setw(10) << model.joints[i].idx_q()
                      << std::setw(10) << model.joints[i].idx_v()
                      << std::endl;
        }
        
        std::cout << "\n=== Key Frames ===" << std::endl;
        std::vector<std::string> key_frames = {
            "right_wrist_roll_link", 
            "left_wrist_roll_link",
            "right_arm_ee_link",
            "left_arm_ee_link"
        };
        
        for (const auto& frame_name : key_frames) {
            if (model.existFrame(frame_name)) {
                int frame_id = model.getFrameId(frame_name);
                const auto& frame = model.frames[frame_id];
                std::cout << "  " << frame_name << " (id=" << frame_id 
                          << ", parent=" << frame.parent << ")" << std::endl;
            } else {
                std::cout << "  " << frame_name << " - NOT FOUND" << std::endl;
            }
        }
        
        std::cout << "\n=== Configuration Space ===" << std::endl;
        std::cout << "Default config size: " << robot.getDefaultConfig().size() << std::endl;
        std::cout << "Default config:\n" << robot.getDefaultConfig().transpose() << std::endl;
        
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
    
    return 0;
}
