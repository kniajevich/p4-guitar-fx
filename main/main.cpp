#include <cstdio>
#include <cstdint>
#include <cstring>
#include <array>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "driver/i2s_std.h"
#include "dsp_engine.hpp"

static const char* TAG = "p4_guitar_fx";

// Low-latency block configuration: 64 stereo frames @ 48 kHz = ~1.33 ms per block
static constexpr uint32_t SAMPLE_RATE = 48000;
static constexpr size_t   DMA_FRAMES  = 64;
static constexpr size_t   DMA_DESC_NB = 4;

// Adjust GPIO pins to match target ESP32-P4 wiring
static constexpr gpio_num_t PIN_I2S_BCLK = GPIO_NUM_7;
static constexpr gpio_num_t PIN_I2S_WS   = GPIO_NUM_8;
static constexpr gpio_num_t PIN_I2S_DOUT = GPIO_NUM_9;
static constexpr gpio_num_t PIN_I2S_DIN  = GPIO_NUM_10;

static i2s_chan_handle_t tx_chan = nullptr;
static i2s_chan_handle_t rx_chan = nullptr;

static bool init_i2s_low_latency() {
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num  = DMA_DESC_NB;
    chan_cfg.dma_frame_num = DMA_FRAMES;
    chan_cfg.auto_clear    = true;

    if (i2s_new_channel(&chan_cfg, &tx_chan, &rx_chan) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create I2S channel pair");
        return false;
    }

    i2s_std_config_t std_cfg = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = PIN_I2S_BCLK,
            .ws   = PIN_I2S_WS,
            .dout = PIN_I2S_DOUT,
            .din  = PIN_I2S_DIN,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv   = false,
            },
        },
    };

    if (i2s_channel_init_std_mode(tx_chan, &std_cfg) != ESP_OK ||
        i2s_channel_init_std_mode(rx_chan, &std_cfg) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize I2S standard mode");
        return false;
    }

    if (i2s_channel_enable(rx_chan) != ESP_OK || i2s_channel_enable(tx_chan) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enable I2S channels");
        return false;
    }

    return true;
}

static void audio_rt_task(void* arg) {
    (void)arg;

    std::array<int32_t, DMA_FRAMES * 2> rx_i2s{};
    std::array<int32_t, DMA_FRAMES * 2> tx_i2s{};
    std::array<float, DMA_FRAMES> in_mono{};
    std::array<float, DMA_FRAMES> out_l{};
    std::array<float, DMA_FRAMES> out_r{};

    constexpr float kFrom32Bit = 1.0f / 2147483648.0f;
    constexpr float kTo32Bit   = 2147483647.0f;

    uint32_t last_block_elapsed_us = 0;

    while (true) {
        size_t bytes_read = 0;
        esp_err_t rx_err = i2s_channel_read(rx_chan, rx_i2s.data(), sizeof(rx_i2s), &bytes_read, portMAX_DELAY);
        if (rx_err != ESP_OK || bytes_read == 0) {
            continue;
        }

        const int64_t t_start = esp_timer_get_time();

        // Take left channel as instrument mono input
        for (size_t i = 0; i < DMA_FRAMES; ++i) {
            in_mono[i] = static_cast<float>(rx_i2s[i * 2]) * kFrom32Bit;
        }

        GuitarDspEngine::instance().processBlock(in_mono.data(), out_l.data(), out_r.data(), DMA_FRAMES, last_block_elapsed_us);

        for (size_t i = 0; i < DMA_FRAMES; ++i) {
            const float clamped_l = (out_l[i] > 1.0f) ? 1.0f : ((out_l[i] < -1.0f) ? -1.0f : out_l[i]);
            const float clamped_r = (out_r[i] > 1.0f) ? 1.0f : ((out_r[i] < -1.0f) ? -1.0f : out_r[i]);
            tx_i2s[i * 2]     = static_cast<int32_t>(clamped_l * kTo32Bit);
            tx_i2s[i * 2 + 1] = static_cast<int32_t>(clamped_r * kTo32Bit);
        }

        const int64_t t_end = esp_timer_get_time();
        last_block_elapsed_us = (t_end > t_start) ? static_cast<uint32_t>(t_end - t_start) : 0;

        size_t bytes_written = 0;
        i2s_channel_write(tx_chan, tx_i2s.data(), sizeof(tx_i2s), &bytes_written, portMAX_DELAY);
    }
}

static void telemetry_task(void* arg) {
    (void)arg;
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(2000));
        const auto tel = GuitarDspEngine::instance().getTelemetry();
        ESP_LOGI(TAG, "DSP telemetry: blocks=%u last=%u us max=%u us (budget ~1333 us @ 64 frames)",
                 tel.blocks_processed, tel.last_block_us, tel.max_block_us);
    }
}

extern "C" void app_main(void) {
    ESP_LOGI(TAG, "Starting p4_guitar_fx low-latency engine");
    GuitarDspEngine::instance().init(SAMPLE_RATE);

    if (!init_i2s_low_latency()) {
        ESP_LOGE(TAG, "Halting due to I2S init failure");
        return;
    }

    // Pin audio RT task to core 1 with high priority
    xTaskCreatePinnedToCore(audio_rt_task, "audio_rt", 8192, nullptr, configMAX_PRIORITIES - 2, nullptr, 1);
    xTaskCreatePinnedToCore(telemetry_task, "dsp_tel", 4096, nullptr, 3, nullptr, 0);
}
