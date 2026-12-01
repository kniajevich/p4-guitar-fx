#pragma once

#include <cstdint>
#include <cstddef>
#include <cmath>
#include <atomic>
#include <array>

class GuitarDspEngine {
public:
    static constexpr size_t MAX_IR_TAPS = 256;

    struct Telemetry {
        uint32_t last_block_us = 0;
        uint32_t max_block_us  = 0;
        uint32_t blocks_processed = 0;
    };

    static GuitarDspEngine& instance() {
        static GuitarDspEngine s_instance;
        return s_instance;
    }

    void init(uint32_t sample_rate);
    void loadImpulse(const float* ir_taps, size_t tap_count);
    void resetTelemetry();

    void processBlock(const float* in_mono, float* out_l, float* out_r, size_t frames, uint32_t elapsed_us);

    // Parameter setters (atomic, safe from UI/control tasks)
    void setGateThresholdDb(float db) { m_target_gate_db.store(db, std::memory_order_relaxed); }
    void setDrive(float drive)          { m_target_drive.store(drive, std::memory_order_relaxed); }
    void setBias(float bias)            { m_target_bias.store(bias, std::memory_order_relaxed); }
    void setToneGainDb(float db)        { m_target_tone_db.store(db, std::memory_order_relaxed); }
    void setCabMix(float mix)           { m_target_cab_mix.store(mix, std::memory_order_relaxed); }
    void setMasterGain(float gain)      { m_target_master.store(gain, std::memory_order_relaxed); }
    void setBypass(bool bypass)         { m_bypass.store(bypass, std::memory_order_relaxed); }

    Telemetry getTelemetry() const {
        Telemetry t;
        t.last_block_us = m_last_us.load(std::memory_order_relaxed);
        t.max_block_us  = m_max_us.load(std::memory_order_relaxed);
        t.blocks_processed = m_blocks.load(std::memory_order_relaxed);
        return t;
    }

private:
    GuitarDspEngine();
    ~GuitarDspEngine() = default;

    // Pade [3/2] approximation for fast saturation with hard domain clamp
    static inline float fastTanh(float x) {
        if (x <= -3.0f) return -1.0f;
        if (x >= 3.0f)  return 1.0f;
        const float x2 = x * x;
        return x * (27.0f + x2) / (27.0f + 9.0f * x2);
    }

    struct BiquadDF2T {
        float b0 = 1.0f, b1 = 0.0f, b2 = 0.0f;
        float a1 = 0.0f, a2 = 0.0f;
        float s1 = 0.0f, s2 = 0.0f;

        inline void setPeaking(float f0, float gain_db, float q, float fs) {
            const float a = std::pow(10.0f, gain_db / 40.0f);
            const float w0 = 2.0f * 3.141592653589793f * f0 / fs;
            const float alpha = std::sin(w0) / (2.0f * q);
            const float cos_w0 = std::cos(w0);
            const float a0 = 1.0f + alpha / a;

            b0 = (1.0f + alpha * a) / a0;
            b1 = (-2.0f * cos_w0) / a0;
            b2 = (1.0f - alpha * a) / a0;
            a1 = (-2.0f * cos_w0) / a0;
            a2 = (1.0f - alpha / a) / a0;
        }

        inline float process(float x) {
            const float y = b0 * x + s1;
            s1 = b1 * x - a1 * y + s2;
            s2 = b2 * x - a2 * y;
            return y;
        }
    };

    uint32_t m_sample_rate = 48000;

    // Gate & filter states
    float m_gate_env = 0.0f;
    float m_gate_gain = 1.0f;
    float m_dc_x = 0.0f;
    float m_dc_y = 0.0f;
    BiquadDF2T m_tone_eq;

    // Short IR ring buffer (preallocated, zero heap in RT loop)
    std::array<float, MAX_IR_TAPS> m_ir_taps{};
    std::array<float, MAX_IR_TAPS> m_ir_history{};
    size_t m_ir_len = 1;
    size_t m_ir_pos = 0;

    // Smoothed k-rate state
    float m_cur_gate_db = -55.0f;
    float m_cur_drive   = 2.2f;
    float m_cur_bias    = 0.12f;
    float m_cur_tone_db = 1.5f;
    float m_cur_cab_mix = 1.0f;
    float m_cur_master  = 0.7f;

    // Atomic targets
    std::atomic<float> m_target_gate_db{-55.0f};
    std::atomic<float> m_target_drive{2.2f};
    std::atomic<float> m_target_bias{0.12f};
    std::atomic<float> m_target_tone_db{1.5f};
    std::atomic<float> m_target_cab_mix{1.0f};
    std::atomic<float> m_target_master{0.7f};
    std::atomic<bool>  m_bypass{false};

    // Telemetry counters
    std::atomic<uint32_t> m_last_us{0};
    std::atomic<uint32_t> m_max_us{0};
    std::atomic<uint32_t> m_blocks{0};
};
