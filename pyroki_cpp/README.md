# PyRoki C++ Implementation

C++ implementation of PyRoki robot kinematics library with **dual IK solvers** (Ceres + QP).

## Quick Start

```bash
# Build the project
cd /home/zwj/code/pyroki/pyroki_cpp
mkdir -p build && cd build
cmake ..
make -j10

# Run examples (from project root)
cd /home/zwj/code/pyroki/pyroki_cpp
./build/basic_ik_example      # Ceres-based IK for right arm
./build/qp_ik_example         # QP-based IK for left arm  
./build/ik_comparison         # Compare both solvers on dual arms
```

**Default Configuration:**
- URDF: `config/robot_description/tars/urdf/robot.urdf`
- Default EE frames: `right_wrist_roll_link`, `left_wrist_roll_link`

See [URDF_LOADING_NOTES.md](URDF_LOADING_NOTES.md) for details on ROS2 package URIs and custom configurations.

## Dependencies

Required dependencies:
- **CMake** >= 3.14
- **Eigen3** >= 3.3 (Linear algebra)
- **Ceres Solver** (Nonlinear optimization)
- **urdfdom** (URDF parsing)

### Installing Dependencies

#### Ubuntu/Debian:
```bash
sudo apt-get update
sudo apt-get install -y \
    cmake \
    libeigen3-dev \
    libceres-dev \
    liburdfdom-dev \
    liburdfdom-headers-dev
```

#### macOS (with Homebrew):
```bash
brew install cmake eigen ceres-solver urdfdom
```

## Building

```bash
cd pyroki_cpp
mkdir build
cd build
cmake ..
make -j$(nproc)
```

## Project Structure

```
pyroki_cpp/
├── include/pyroki/
│   ├── types.h              # Basic type definitions
│   ├── urdf_parser.h        # URDF parsing
│   ├── robot.h              # Robot class with forward kinematics
│   ├── solver.h             # IK solver interface
│   ├── collision/
│   │   └── geometry.h       # Collision geometry primitives
│   └── costs/
│       └── residuals.h      # Cost functions for optimization
├── src/
│   ├── urdf_parser.cpp
│   ├── robot.cpp
│   └── solver.cpp
├── examples/
│   ├── basic_ik_example.cpp # Basic IK example
│   └── test_fk.cpp          # Forward kinematics test
└── CMakeLists.txt
```

## Features

### Implemented:
- ✅ URDF parsing with topological sorting
- ✅ Forward kinematics for revolute, continuous, prismatic, and fixed joints
- ✅ **Analytical Jacobian computation** (geometric and pose Jacobians)
- ✅ IK solver using Ceres with:
  - End-effector pose constraints
  - **Analytical Jacobian for 3-10x speedup**
  - Joint limit constraints
  - Regularization (rest pose)
- ✅ Collision geometry primitives (Sphere, Capsule, Box, HalfSpace)
- ✅ Basic collision distance functions
- ✅ **VSCode IntelliSense configuration**

### Core Components:

#### 1. Robot Class
```cpp
#include <pyroki/robot.h>

// Load robot from URDF
auto robot = pyroki::Robot::fromURDFFile("path/to/robot.urdf");

// Forward kinematics
Eigen::VectorXd config = robot.getDefaultConfig();
std::vector<pyroki::Pose3d> link_poses = robot.forwardKinematics(config);
```

#### 2. IK Solver

**Nonlinear IK (Ceres-based Levenberg-Marquardt)**
```cpp
#include <pyroki/solver.h>

pyroki::NonlinearIKSolver solver(robot);
// Or use alias: pyroki::IKSolver solver(robot);

pyroki::Pose3d target_pose;
// Set target pose: [qw, qx, qy, qz, px, py, pz]

Eigen::VectorXd result;
pyroki::NonlinearIKSolver::Options options;
options.verbose = true;
options.max_iterations = 100;

bool success = solver.solve(target_pose, "ee_frame", result, options);
```

**QP-based IK (proxsuite)**
```cpp
#include <pyroki/solver.h>

pyroki::QPIKSolver qp_solver(robot);
pyroki::QPIKSolver::Options qp_options;
qp_options.max_iterations = 50;
qp_options.dt = 0.1;

bool success = qp_solver.solve(target_pose, "ee_frame", result, qp_options);
```

#### 3. Collision Detection
```cpp
#include <pyroki/collision/geometry.h>

pyroki::collision::Sphere s1(0.1);  // radius 0.1
pyroki::collision::Sphere s2(0.15);
double distance = pyroki::collision::sphereSphere(s1, s2);
```

## Examples

### Example 1: Forward Kinematics Test
```bash
./build/test_fk <path_to_urdf>
```

###

### Example 3: Jacobian Computation Test
```bash
./build/test_jacobian <path_to_urdf>
```

### Example 4: IK with Analytical Jacobian (Performance Comparison)
```bash
./build/ik_analytical_jacobian <path_to_urdf>
```

This compares analytical vs numerical Jacobian performance (3-10x speedup). Example 2: Basic IK
```bash
./build/basic_ik_example <path_to_urdf>
```

## Comparison to Python Version

| Feature | Python (PyRoki) | C++ (This) |
|---------|----------------|------------|
| F~~**Analytical Jacobians**~~: ✅ **DONE!** Implemented for faster IK (see `JACOBIAN_README.md`)
2. **More collision pairs**: Add Box-Box, Capsule-Box, etc.
3. **Self-collision**: Implement robot self-collision detection
4. **Trajectory optimization**: Add support for multi-waypoint trajectory optimization
5. **Parallel solving**: Add support for batch IK solving
6. **Advanced constraints**: Add manipulability, collision constraints

## Documentation

- **[README.md](README.md)** - This file (main documentation)
- **[JACOBIAN_README.md](JACOBIAN_README.md)** - Analytical Jacobian implementation details
- **[QUICKSTART_CN.md](QUICKSTART_CN.md)** - Chinese quick start guide
- **[GETTING_STARTED.md](GETTING_STARTED.md)** - Developer guide
| Batch Processing | ✅ vmap | ❌ Single |

## Next Steps

To extend this implementation:

1. **Analytical Jacobians**: Implement analytical derivatives for faster IK
2. **More collision pairs**: Add Box-Box, Capsule-Box, etc.
3. **Self-collision**: Implement robot self-collision detection
4. **Trajectory optimization**: Add support for multi-waypoint trajectory optimization
5. **Parallel solving**: Add support for batch IK solving
6. **Advanced constraints**: Add manipulability, collision constraints

## License

Same as PyRoki parent project.
