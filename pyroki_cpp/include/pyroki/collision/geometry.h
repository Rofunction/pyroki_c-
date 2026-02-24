#pragma once

#include "pyroki/types.h"
#include <algorithm>

namespace pyroki {
namespace collision {

/**
 * Base class for collision geometry
 */
class CollGeom {
public:
    virtual ~CollGeom() = default;
    
    Isometry3d transform;  // World transform
    
    CollGeom(const Isometry3d& tf = Isometry3d::Identity()) : transform(tf) {}
};

/**
 * Sphere collision geometry
 */
class Sphere : public CollGeom {
public:
    double radius;
    
    Sphere(double r = 0.0, const Isometry3d& tf = Isometry3d::Identity())
        : CollGeom(tf), radius(r) {}
    
    Vector3d center() const {
        return transform.translation();
    }
};

/**
 * Capsule collision geometry (cylinder with hemispherical ends)
 */
class Capsule : public CollGeom {
public:
    double radius;
    double height;  // Height of cylindrical part (not including caps)
    
    Capsule(double r = 0.0, double h = 0.0, const Isometry3d& tf = Isometry3d::Identity())
        : CollGeom(tf), radius(r), height(h) {}
    
    // Get endpoints of the capsule axis
    Vector3d point1() const {
        return transform * Vector3d(0, 0, -height / 2.0);
    }
    
    Vector3d point2() const {
        return transform * Vector3d(0, 0, height / 2.0);
    }
};

/**
 * Box collision geometry
 */
class Box : public CollGeom {
public:
    Vector3d size;  // Full dimensions (not half-extents)
    
    Box(const Vector3d& s = Vector3d::Zero(), const Isometry3d& tf = Isometry3d::Identity())
        : CollGeom(tf), size(s) {}
    
    Vector3d halfExtents() const {
        return size / 2.0;
    }
};

/**
 * Half-space (infinite plane)
 */
class HalfSpace : public CollGeom {
public:
    Vector3d normal;  // Normal vector pointing into free space
    double offset;    // Distance from origin
    
    HalfSpace(const Vector3d& n = Vector3d::UnitZ(), double d = 0.0,
              const Isometry3d& tf = Isometry3d::Identity())
        : CollGeom(tf), normal(n.normalized()), offset(d) {}
};

// Collision distance functions (positive = separated, negative = penetrating)

/**
 * Distance between two spheres
 */
inline double sphereSphere(const Sphere& s1, const Sphere& s2) {
    double center_dist = (s1.center() - s2.center()).norm();
    return center_dist - s1.radius - s2.radius;
}

/**
 * Distance from sphere to half-space
 */
inline double halfspaceSphere(const HalfSpace& hs, const Sphere& s) {
    Vector3d world_normal = hs.transform.linear() * hs.normal;
    double point_dist = world_normal.dot(s.center()) - hs.offset;
    return point_dist - s.radius;
}

/**
 * Distance between sphere and capsule
 */
inline double sphereCapsule(const Sphere& s, const Capsule& cap) {
    Vector3d p1 = cap.point1();
    Vector3d p2 = cap.point2();
    Vector3d center = s.center();
    
    // Find closest point on capsule axis to sphere center
    Vector3d axis = p2 - p1;
    double axis_length = axis.norm();
    
    if (axis_length < 1e-10) {
        // Degenerate capsule, treat as sphere
        return (center - p1).norm() - s.radius - cap.radius;
    }
    
    axis /= axis_length;
    double t = axis.dot(center - p1);
    t = std::clamp(t, 0.0, axis_length);
    
    Vector3d closest_point = p1 + t * axis;
    double dist = (center - closest_point).norm();
    
    return dist - s.radius - cap.radius;
}

/**
 * Distance between two capsules
 */
inline double capsuleCapsule(const Capsule& c1, const Capsule& c2) {
    Vector3d p1 = c1.point1();
    Vector3d p2 = c1.point2();
    Vector3d q1 = c2.point1();
    Vector3d q2 = c2.point2();
    
    // Line segment distance
    Vector3d u = p2 - p1;
    Vector3d v = q2 - q1;
    Vector3d w = p1 - q1;
    
    double a = u.dot(u);
    double b = u.dot(v);
    double c = v.dot(v);
    double d = u.dot(w);
    double e = v.dot(w);
    
    double denom = a * c - b * b;
    double s = 0.0, t = 0.0;
    
    if (denom < 1e-10) {
        // Parallel segments
        s = 0.0;
        t = e / c;
    } else {
        s = (b * e - c * d) / denom;
        t = (a * e - b * d) / denom;
    }
    
    s = std::clamp(s, 0.0, 1.0);
    t = std::clamp(t, 0.0, 1.0);
    
    Vector3d closest1 = p1 + s * u;
    Vector3d closest2 = q1 + t * v;
    
    double dist = (closest1 - closest2).norm();
    return dist - c1.radius - c2.radius;
}

/**
 * Distance from sphere to box (simplified)
 */
inline double sphereBox(const Sphere& s, const Box& box) {
    // Transform sphere center to box local coordinates
    Vector3d local_center = box.transform.inverse() * s.center();
    Vector3d half_extents = box.halfExtents();
    
    // Find closest point on box to sphere center
    Vector3d closest_point;
    for (int i = 0; i < 3; ++i) {
        closest_point(i) = std::clamp(local_center(i), -half_extents(i), half_extents(i));
    }
    
    // Transform back to world coordinates
    Vector3d world_closest = box.transform * closest_point;
    double dist = (s.center() - world_closest).norm();
    
    return dist - s.radius;
}

/**
 * Generic collision distance function
 */
inline double collisionDistance(const CollGeom& geom1, const CollGeom& geom2) {
    // Type checking and dispatching
    const Sphere* s1 = dynamic_cast<const Sphere*>(&geom1);
    const Sphere* s2 = dynamic_cast<const Sphere*>(&geom2);
    const Capsule* c1 = dynamic_cast<const Capsule*>(&geom1);
    const Capsule* c2 = dynamic_cast<const Capsule*>(&geom2);
    const HalfSpace* hs = dynamic_cast<const HalfSpace*>(&geom1);
    const Box* b = dynamic_cast<const Box*>(&geom2);
    
    if (s1 && s2) {
        return sphereSphere(*s1, *s2);
    } else if (hs && s2) {
        return halfspaceSphere(*hs, *s2);
    } else if (s1 && c2) {
        return sphereCapsule(*s1, *c2);
    } else if (c1 && s2) {
        return sphereCapsule(*s2, *c1);
    } else if (c1 && c2) {
        return capsuleCapsule(*c1, *c2);
    } else if (s1 && b) {
        return sphereBox(*s1, *b);
    }
    
    // Unsupported pair
    return 0.0;
}

} // namespace collision
} // namespace pyroki
