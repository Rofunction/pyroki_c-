#pragma once

/**
 * PyRoki C++ - Robot Kinematics and Inverse Kinematics Library
 * 
 * Main header file including all components
 * Built on top of Pinocchio for high-performance kinematics
 */

// Core types and robot model
#include "pyroki/types.h"
#include "pyroki/robot.h"

// IK Solvers (unified header with both Ceres and QP solvers)
#include "pyroki/solver.h"   // NonlinearIKSolver (Ceres LM) + QPIKSolver (proxsuite)

// Collision geometry
#include "pyroki/collision/geometry.h"

// Cost functions for Ceres IK solver
#include "pyroki/costs/residuals.h"
