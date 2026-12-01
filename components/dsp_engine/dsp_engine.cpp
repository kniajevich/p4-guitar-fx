#include "dsp_engine.hpp"
#include <cmath>
#include <algorithm>

GuitarDspEngine::GuitarDspEngine() {
    m_ir_taps.fill(0.0f);
    m_ir_history.fill(0.0f);
    m_ir_taps[0] = 1.0f; // Unit impulse by default
}

void GuitarDspEngine::init(uint32_t sample_rate) {
    m_sample_rate = sample_rate ? sample_rate : 48000;
    m_gate_env = 0.0f;
    m_gate_gain = 1.0f;
    m_dc_x = 0.0f;
    m_dc_y = 0.0f;
    m_ir_history.fill(0.0f);
    m_ir_pos = 0;

    m_cur_gate_db = m_target_gate_db.load(std::memory_order_relaxed);
    m_cur_drive   = m_target_drive.load(std::memory_order_relaxed);
    m_cur_bias    = m_target_bias.load(std::memory_order_relaxed);
    m_cur_tone_db = m_target_tone_db.load(std::memory_order_relaxed);
    m_cur_cab_mix = m_target_cab_mix.load(std::memory_order_relaxed);
    m_cur_master  = m_target_master.load(std::memory_order_relaxed);

    m_tone_eq.setPeaking(1450.0f, m_cur_tone_db, 0.8f, static_cast<float>(m_sample_rate));
    resetTelemetry();
}

void GuitarDspEngine::loadImpulse(const float* ir_taps, size_t tap_count) {
    m_ir_taps.fill(0.0f);
    const size_t n = std::min(tap_count, MAX_IR_TAPS);
    if (!ir_taps || n == 0) {
        m_ir_taps[0] = 1.0f;
        m_ir_len = 1;
        return;
    }
    for (size_t i = 0; i < n; ++i) {
        m_ir_taps[i] = ir_taps[i];
    }
    m_ir_len = n;
}

void GuitarDspEngine::resetTelemetry() {
    m_last_us.store(0, std::memory_order_relaxed);
    m_max_us.store(0, std::memory_order_relaxed);
    m_blocks.store(0, std::memory_order_relaxed);
}

void GuitarDspEngine::processBlock(const float* in_mono, float* out_l, float* out_r, size_t frames, uint32_t elapsed_us) {
    if (m_bypass.load(std::memory_order_relaxed)) {
        for (size_t i = 0; i < frames; ++i) {
            const float s = in_mono[i];
            out_l[i] = s;
            out_r[i] = s;
        }
        m_last_us.store(elapsed_us, std::memory_order_relaxed);
        m_blocks.fetch_add(1, std::memory_order_relaxed);
        return;
    }

    const float fs = static_cast<float>(m_sample_rate);
    const float block_smoo = 1.0f - std::exp(-static_cast<float>(frames) / (0.015f * fs));

    // k-rate smoothing & coefficient calculation
    m_cur_gate_db += block_smoo * (m_target_gate_db.load(std::memory_order_relaxed) - m_cur_gate_db);
    m_cur_drive   += block_smoo * (m_target_drive.load(std::memory_order_relaxed)   - m_cur_drive);
    m_cur_bias    += block_smoo * (m_target_bias.load(std::memory_order_relaxed)    - m_cur_bias);
    m_cur_cab_mix += block_smoo * (m_target_cab_mix.load(std::memory_order_relaxed) - m_cur_cab_mix);
    m_cur_master  += block_smoo * (m_target_master.load(std::memory_order_relaxed)  - m_cur_master);

    const float tg_tone = m_target_tone_db.load(std::memory_order_relaxed);
    if (std::abs(tg_tone - m_cur_tone_db) > 0.02f) {
        m_cur_tone_db += block_smoo * (tg_tone - m_cur_tone_db);
        m_tone_eq.setPeaking(1450.0f, m_cur_tone_db, 0.8f, fs);
    }

    const float gate_thresh = std::pow(10.0f, m_cur_gate_db / 20.0f);
    const float env_attack  = 1.0f - std::exp(-static_cast<float>(frames) / (0.002f * fs));
    const float env_release = 1.0f - std::exp(-static_cast<float>(frames) / (0.040f * fs));

    const float cur_drive   = m_cur_drive;
    const float cur_bias    = m_cur_bias;
    const float cur_cab_mix = m_cur_cab_mix;
    const float cur_dry_cab = 1.0f - cur_cab_mix;
    const float cur_master  = m_cur_master;

    const float tanh_bias = fastTanh(cur_bias);
    const float max_neg   = std::abs(fastTanh(-1.0f * cur_drive + cur_bias) - tanh_bias) + 1e-6f;
    const float inv_neg   = 1.0f / max_neg;
    const float r_dc      = 1.0f - (2.0f * 3.141592653589793f * 20.0f / fs);

    const size_t ir_len = m_ir_len;

    // a-rate per-sample low-latency chain
    for (size_t i = 0; i < frames; ++i) {
        const float x = in_mono[i];

        // 1. Noise gate with envelope follower
        const float abs_x = std::abs(x);
        const float coeff = (abs_x > m_gate_env) ? env_attack : env_release;
        m_gate_env += coeff * (abs_x - m_gate_env);
        const float target_gate = (m_gate_env >= gate_thresh) ? 1.0f : 0.0f;
        m_gate_gain += 0.05f * (target_gate - m_gate_gain);
        const float gated = x * m_gate_gain;

        // 2. Asymmetric overdrive + DC blocker (20 Hz)
        const float stage1 = fastTanh(gated * cur_drive);
        const float plate  = (fastTanh(stage1 + cur_bias) - tanh_bias) * inv_neg;
        const float dc_free = plate - m_dc_x + r_dc * m_dc_y;
        m_dc_x = plate;
        m_dc_y = dc_free;

        // 3. Tone shaping EQ
        const float toned = m_tone_eq.process(dc_free);

        // 4. Short IR cabinet convolution via circular history buffer
        m_ir_history[m_ir_pos] = toned;
        float conv_acc = 0.0f;
        size_t idx = m_ir_pos;
        for (size_t tap = 0; tap < ir_len; ++tap) {
            conv_acc += m_ir_history[idx] * m_ir_taps[tap];
            idx = (idx == 0) ? (MAX_IR_TAPS - 1) : (idx - 1);
        }
        m_ir_pos = (m_ir_pos + 1 >= MAX_IR_TAPS) ? 0 : (m_ir_pos + 1);

        const float cab_out = toned * cur_dry_cab + conv_acc * cur_cab_mix;

        // 5. Master gain & soft limiter
        const float y = fastTanh(cab_out * cur_master);
        out_l[i] = y;
        out_r[i] = y;
    }

    m_last_us.store(elapsed_us, std::memory_order_relaxed);
    uint32_t prev_max = m_max_us.load(std::memory_order_relaxed);
    while (elapsed_us > prev_max && !m_max_us.compare_exchange_weak(prev_max, elapsed_us, std::memory_order_relaxed)) {}
    m_blocks.fetch_add(1, std::memory_order_relaxed);
}
