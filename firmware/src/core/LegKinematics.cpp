#include "core/LegKinematics.hpp"

#include <math.h>

namespace {

constexpr float kRadToDeg = 57.2957795f;
constexpr float kDegToRad = 0.0174532925f;
constexpr float kEpsM = 0.001f;  // 1 mm safety margin from exact singularities

float clampFloat(float val, float min_v, float max_v) {
    if (val < min_v) {
        return min_v;
    }
    if (val > max_v) {
        return max_v;
    }
    return val;
}

}  // namespace

namespace LegKinematics {

Vec3 bodyToLocal(const Vec3& body_p, const LegMount& mount) {
    float dx = body_p.x - mount.offset.x;
    float dy = body_p.y - mount.offset.y;
    float dz = body_p.z - mount.offset.z;

    // R_z(-psi) rotates body-frame delta into local shoulder frame F_{0,i}.
    float c = cosf(mount.yaw_rad);
    float s = sinf(mount.yaw_rad);
    return Vec3{c * dx + s * dy, -s * dx + c * dy, dz};
}

Vec3 localToBody(const Vec3& local_p, const LegMount& mount) {
    float c = cosf(mount.yaw_rad);
    float s = sinf(mount.yaw_rad);
    return Vec3{
        mount.offset.x + c * local_p.x - s * local_p.y,
        mount.offset.y + s * local_p.x + c * local_p.y,
        mount.offset.z + local_p.z,
    };
}

Vec3 forwardLocal(const JointAngles& q, const LegGeom& geom) {
    float q1 = q.q1_deg * kDegToRad;
    float q2 = q.q2_deg * kDegToRad;
    float q23 = (q.q2_deg + q.q3_deg) * kDegToRad;

    float r = geom.l1 + geom.l2 * cosf(q2) + geom.l3 * cosf(q23);
    // Right-hand rule around +y (into screen): +q2/+q3 rotates downward (-z).
    float z = -geom.l2 * sinf(q2) - geom.l3 * sinf(q23);
    return Vec3{r * cosf(q1), r * sinf(q1), z};
}

bool solveLocalIk(const Vec3& local_p, const LegGeom& geom, JointAngles& q_out) {
    float r = sqrtf(local_p.x * local_p.x + local_p.y * local_p.y);
    float q1 = (r > 1e-5f) ? atan2f(local_p.y, local_p.x) : 0.0f;

    float d = r - geom.l1;
    float z_down = -local_p.z;  // positive downward toward belly
    float dist_sq = d * d + z_down * z_down;
    float dist = sqrtf(dist_sq);

    float min_reach = fabsf(geom.l2 - geom.l3) + kEpsM;
    float max_reach = (geom.l2 + geom.l3) - kEpsM;
    bool reachable = true;

    // Project out-of-workspace targets radially onto the nearest valid shell.
    if (dist > max_reach) {
        float scale = max_reach / dist;
        d *= scale;
        z_down *= scale;
        dist_sq = max_reach * max_reach;
        reachable = false;
    } else if (dist < min_reach) {
        if (dist > 1e-5f) {
            float scale = min_reach / dist;
            d *= scale;
            z_down *= scale;
        } else {
            d = min_reach;
            z_down = 0.0f;
        }
        dist_sq = min_reach * min_reach;
        reachable = false;
    }

    float denom = 2.0f * geom.l2 * geom.l3;
    float c3 = clampFloat((dist_sq - geom.l2 * geom.l2 - geom.l3 * geom.l3) / denom, -1.0f, 1.0f);
    float s3 = sqrtf(clampFloat(1.0f - c3 * c3, 0.0f, 1.0f));  // elbow-up: q3 in [0, pi]

    float q3 = atan2f(s3, c3);
    float q2 = atan2f(z_down, d) - atan2f(geom.l3 * s3, geom.l2 + geom.l3 * c3);

    q_out.q1_deg = q1 * kRadToDeg;
    q_out.q2_deg = q2 * kRadToDeg;
    q_out.q3_deg = q3 * kRadToDeg;
    return reachable;
}

bool solveBodyIk(
    const Vec3& body_p,
    const LegMount& mount,
    const LegGeom& geom,
    JointAngles& q_out
) {
    Vec3 local_p = bodyToLocal(body_p, mount);
    return solveLocalIk(local_p, geom, q_out);
}

}  // namespace LegKinematics
