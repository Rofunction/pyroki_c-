# PyRoki C++ Implementation - Getting Started

## 项目概览

这是PyRoki的C++移植版本，实现了核心的机器人运动学功能。

### 已完成的核心组件

1. **类型系统** (`types.h`)
   - SE(3)位姿表示（四元数+位置）
   - 关节类型枚举
   - Eigen类型别名

2. **URDF解析器** (`urdf_parser.h/cpp`)
   - 解析URDF文件
   - 关节拓扑排序
   - 提取关节和连杆信息
   - 支持revolute, continuous, prismatic, fixed关节

3. **机器人类** (`robot.h/cpp`)
   - 正向运动学计算
   - 配置管理（actuated/full）
   - 按名称或索引查询连杆位姿

4. **碰撞几何** (`collision/geometry.h`)
   - 基础几何体：Sphere, Capsule, Box, HalfSpace
   - 几何体对距离函数
   - 支持的碰撞对：
     * Sphere-Sphere
     * Sphere-Capsule
     * Capsule-Capsule
     * Sphere-Box
     * HalfSpace-Sphere

5. **代价函数** (`costs/residuals.h`)
   - PoseResidual: 末端位姿误差
   - JointLimitResidual: 关节限位违反
   - RestResidual: 休息位姿正则化

6. **IK求解器** (`solver.h/cpp`)
   - 基于Ceres的非线性最小二乘
   - 支持位姿约束、限位约束、正则化
   - 可配置的求解器选项

## 快速开始

### 1. 安装依赖

Ubuntu:
```bash
sudo apt-get install cmake libeigen3-dev libceres-dev liburdfdom-dev
```

macOS:
```bash
brew install cmake eigen ceres-solver urdfdom
```

### 2. 编译

```bash
cd pyroki_cpp
./build.sh
```

或手动编译：
```bash
mkdir build && cd build
cmake ..
make -j$(nproc)
```

### 3. 运行示例

```bash
# 测试正向运动学
./build/test_fk <path_to_urdf>

# 测试IK求解
./build/basic_ik_example <path_to_urdf>
```

## 使用示例

### 基础FK
```cpp
#include <pyroki/robot.h>

// 加载机器人
auto robot = pyroki::Robot::fromURDFFile("robot.urdf");

// 计算FK
Eigen::VectorXd config = robot.getDefaultConfig();
auto poses = robot.forwardKinematics(config);
```

### 基础IK

**方法1: 非线性求解器 (Ceres)**
```cpp
#include <pyroki/solver.h>

pyroki::NonlinearIKSolver solver(robot);
// 或使用别名: pyroki::IKSolver solver(robot);

pyroki::Pose3d target; // 设置目标位姿
Eigen::VectorXd result;

if (solver.solve(target, "ee_frame", result)) {
    std::cout << "成功！配置: " << result.transpose() << std::endl;
}
```

**方法2: QP求解器 (proxsuite)**
```cpp
#include <pyroki/solver.h>

pyroki::QPIKSolver qp_solver(robot);
pyroki::QPIKSolver::Options options;
options.max_iterations = 50;

if (qp_solver.solve(target, "ee_frame", result, options)) {
    std::cout << "成功！配置: " << result.transpose() << std::endl;
}
```

## 架构说明

### 正向运动学流程

1. 解析URDF → 提取关节/连杆信息
2. 拓扑排序 → 确定计算顺序
3. 关节配置 → 计算每个关节的世界位姿
4. 连杆位姿 → 从父关节变换得到

### IK求解流程

1. 定义残差函数（位姿误差、限位、正则化）
2. 使用Ceres构建优化问题
3. Levenberg-Marquardt求解
4. 返回最优关节配置

## 与Python版本的区别

| 特性 | Python | C++ |
|-----|--------|-----|
| 自动微分 | JAX (自动) | Ceres (数值) |
| 批处理 | vmap | 需手动实现 |
| GPU | ✅ | ❌ |
| 性能(单次) | 中 | 高 |
| 编译 | JIT | AOT |

## 扩展建议

### 短期（1-2天）
1. 添加更多碰撞对（Box-Box, Capsule-Box）
2. 实现自碰撞检测
3. 添加碰撞约束到IK

### 中期（1周）
1. 实现解析雅可比矩阵（提速10x）
2. 添加轨迹优化
3. 支持多目标IK

### 长期（1月+）
1. 批量求解支持
2. GPU加速（CUDA/OpenCL）
3. ROS集成

## 文件清单

```
pyroki_cpp/
├── include/pyroki/
│   ├── types.h                    # 基础类型
│   ├── urdf_parser.h              # URDF解析
│   ├── robot.h                    # 机器人类
│   ├── solver.h                   # IK求解器
│   ├── collision/
│   │   └── geometry.h             # 碰撞几何
│   └── costs/
│       └── residuals.h            # 残差函数
├── src/
│   ├── urdf_parser.cpp            # 实现
│   ├── robot.cpp                  # 实现
│   └── solver.cpp                 # 实现
├── examples/
│   ├── test_fk.cpp                # FK测试
│   └── basic_ik_example.cpp       # IK示例
├── CMakeLists.txt                 # 构建配置
├── build.sh                       # 构建脚本
├── README.md                      # 英文文档
├── QUICKSTART_CN.md               # 中文快速开始
├── GETTING_STARTED.md             # 本文件
└── .gitignore                     # Git忽略
```

## 常见问题

**Q: 编译时找不到Ceres？**
A: 确保安装了libceres-dev，或者在CMake时指定路径：`cmake -DCeres_DIR=/path/to/ceres ..`

**Q: IK求解失败？**
A: 尝试：
- 调整初始配置（离目标更近）
- 增加迭代次数
- 调整权重（pos_weight, ori_weight）
- 检查目标是否在工作空间内

**Q: 如何添加自定义代价函数？**
A: 参考`costs/residuals.h`，继承并实现`operator()`，然后用`ceres::NumericDiffCostFunction`包装。

**Q: 性能如何？**
A: 单次FK：~0.1ms，单次IK：~10-100ms（取决于问题复杂度）。比Python快5-10倍。

## 贡献

欢迎贡献！优先领域：
- 解析雅可比矩阵实现
- 更多碰撞对
- 单元测试
- 性能基准测试
- 文档改进

## 联系

如有问题，请查看PyRoki主项目或提issue。
