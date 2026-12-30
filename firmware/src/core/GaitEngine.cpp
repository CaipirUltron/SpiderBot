#include "core/GaitEngine.hpp"

#include <math.h>

namespace {

constexpr float kPi = 3.14159265f;
constexpr float kTwoPi = 6.2831853f;
constexpr float kMaxStrideM = 0.045f;  // 45 mm max horizontal foot stride per step

// Leg order: 0=FL, 1=RL, 2=FR, 3=RR.
constexpr float kCrawlPhase[HardwareCfg::kLegCount] = {0.00f, 0.25f, 0.50f, 0.75f};
constexpr float kTrotPhase[HardwareCfg::kLegCount] = {0.00f, 0.50f, 0.50f, 0.00f};

}  // namespace

void GaitEngine::init(const GaitCfg& cfg) {
    m_cfg = cfg;
    m_phase = 0.0f;
}

Vec3 GaitEngine::nominalFoot(uint8_t leg_idx) const {
    if (leg_idx >= HardwareCfg::kLegCount) {
        return Vec3{};
    }
    Vec3 local_nom{m_cfg.stance_r, 0.0f, m_cfg.stance_z};
    return LegKinematics::localToBody(local_nom, m_cfg.mounts[leg_idx]);
}

void GaitEngine::update(float dt_s, JointAngles q_out[HardwareCfg::kLegCount]) {
    float period_s = static_cast<float>(m_period_ms) * 0.001f;
    if (period_s > 0.05f && dt_s > 0.0f) {
        m_phase += dt_s / period_s;
        while (m_phase >= 1.0f) {
            m_phase -= 1.0f;
        }
    }

    float beta = (m_type == GaitType::Crawl) ? 0.75f : 0.50f;
    const float* phases = (m_type == GaitType::Crawl) ? kCrawlPhase : kTrotPhase;
    float stance_s = beta * period_s;

    // Precompute Crawl CM sway: shift feet horizontally toward the lifting leg so
    // the body CM shifts away into the opposite 3-leg support triangle.
    float sway_x = 0.0f;
    float sway_y = 0.0f;
    if (m_type == GaitType::Crawl && m_cfg.sway_amp > 0.0f) {
        for (uint8_t leg = 0; leg < HardwareCfg::kLegCount; ++leg) {
            float phi = m_phase + phases[leg];
            if (phi >= 1.0f) {
                phi -= 1.0f;
            }
            if (phi >= beta) {
                float u_sw = (phi - beta) / (1.0f - beta);
                float w = sinf(kPi * u_sw);
                Vec3 nom = nominalFoot(leg);
                float norm = sqrtf(nom.x * nom.x + nom.y * nom.y);
                if (norm > 1e-4f) {
                    sway_x += (nom.x / norm) * m_cfg.sway_amp * w;
                    sway_y += (nom.y / norm) * m_cfg.sway_amp * w;
                }
            }
        }
    }

    for (uint8_t leg = 0; leg < HardwareCfg::kLegCount; ++leg) {
        Vec3 nom = nominalFoot(leg);

        // No-slip stance velocity: p_dot = -(v_B + omega_B x p_nom).
        float v_st_x = -m_twist.vx + m_twist.wz * nom.y;
        float v_st_y = -m_twist.vy - m_twist.wz * nom.x;
        float dx = -stance_s * v_st_x;
        float dy = -stance_s * v_st_y;

        // Clamp horizontal stride length so extreme velocity/period pairs stay reachable.
        float stride = sqrtf(dx * dx + dy * dy);
        if (stride > kMaxStrideM) {
            float scale = kMaxStrideM / stride;
            dx *= scale;
            dy *= scale;
        }

        float phi = m_phase + phases[leg];
        if (phi >= 1.0f) {
            phi -= 1.0f;
        }

        float alpha = 0.0f;
        float lift = 0.0f;
        if (phi < beta) {
            // Stance: linear no-slip sweep from +0.5*stride to -0.5*stride.
            float u_st = phi / beta;
            alpha = 0.5f - u_st;
        } else {
            // Swing: cycloid horizontal advance + smooth sin^2 vertical clearance.
            float u_sw = (phi - beta) / (1.0f - beta);
            alpha = -0.5f + u_sw - sinf(kTwoPi * u_sw) / kTwoPi;
            float s = sinf(kPi * u_sw);
            lift = m_cfg.step_h * s * s;
        }

        Vec3 target{
            nom.x + alpha * dx + sway_x,
            nom.y + alpha * dy + sway_y,
            nom.z + lift,
        };
        LegKinematics::solveBodyIk(target, m_cfg.mounts[leg], m_cfg.geom, q_out[leg]);
    }
}
