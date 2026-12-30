#pragma once

#include <stdint.h>

struct Vec3 {
    float x;
    float y;
    float z;
};

struct JointAngles {
    float q1_deg;  // J1 Body yaw (CCW+ around +z)
    float q2_deg;  // J2 Coxa/Femur pitch (CW+ toward belly, CCW- upward)
    float q3_deg;  // J3 Tibia pitch (CW+ toward belly, CCW- upward)
};

struct LegGeom {
    float l1;
    float l2;
    float l3;
};

struct LegMount {
    Vec3 offset;
    float yaw_rad;  // +pi/2 for Left legs (FL, RL), -pi/2 for Right legs (FR, RR)
};

namespace LegKinematics {

Vec3 bodyToLocal(const Vec3& body_p, const LegMount& mount);
Vec3 localToBody(const Vec3& local_p, const LegMount& mount);
Vec3 forwardLocal(const JointAngles& q, const LegGeom& geom);

// Analytic elbow-up IK (q3 in [0, 180] deg). Returns true if reachable without clamping.
bool solveLocalIk(const Vec3& local_p, const LegGeom& geom, JointAngles& q_out);
bool solveBodyIk(
    const Vec3& body_p,
    const LegMount& mount,
    const LegGeom& geom,
    JointAngles& q_out
);

}  // namespace LegKinematics
