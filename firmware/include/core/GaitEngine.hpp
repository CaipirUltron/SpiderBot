#pragma once

#include <stdint.h>

#include "config/HardwareCfg.hpp"
#include "core/LegKinematics.hpp"

enum class GaitType : uint8_t {
    Crawl,
    Trot,
};

struct BodyTwist {
    float vx;  // m/s (+X front)
    float vy;  // m/s (+Y left)
    float wz;  // rad/s (+Z CCW from above)
};

struct GaitCfg {
    LegGeom geom;
    LegMount mounts[HardwareCfg::kLegCount];
    float stance_r;
    float stance_z;
    float step_h;
    float sway_amp;
};

class GaitEngine {
public:
    void init(const GaitCfg& cfg);

    void setType(GaitType type) { m_type = type; }
    GaitType type() const { return m_type; }

    void setTwist(const BodyTwist& twist) { m_twist = twist; }
    const BodyTwist& twist() const { return m_twist; }

    void setPeriodMs(uint16_t period_ms) { m_period_ms = period_ms; }
    uint16_t periodMs() const { return m_period_ms; }

    void resetPhase() { m_phase = 0.0f; }
    Vec3 nominalFoot(uint8_t leg_idx) const;

    void update(float dt_s, JointAngles q_out[HardwareCfg::kLegCount]);

private:
    GaitCfg m_cfg = {};
    GaitType m_type = GaitType::Crawl;
    BodyTwist m_twist = {};
    uint16_t m_period_ms = 4000;
    float m_phase = 0.0f;
};
