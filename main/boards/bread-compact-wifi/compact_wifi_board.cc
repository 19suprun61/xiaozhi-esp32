#include "wifi_board.h"
#include "codecs/no_audio_codec.h"
#include "display/oled_display.h"
#include "system_reset.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "mcp_server.h"
#include "lamp_controller.h"
#include "led/single_led.h"
#include "assets/lang_config.h"

#include <esp_log.h>
#include <esp_http_client.h>
#include <esp_audio_dec_default.h>
#include <esp_audio_dec.h>
#include <esp_heap_caps.h>
#include <driver/i2c_master.h>
#include <driver/gpio.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include <iot_knob.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <atomic>
#include <vector>
#include <string>
#include <cstring>

#ifdef SH1106
#include <esp_lcd_panel_sh1106.h>
#endif

#define TAG "CompactWifiBoard"

struct RadioStation {
    const char* name;
    const char* url;
};

static const RadioStation kStations[] = {
    {"Radio NV", "http://" "91.218.212.84:8000" "/radionv.mp3"},
    {"Радіо Промінь", "http://" "91.218.213.49:8000" "/ur2-mp3"},
    {"Українське радіо", "http://" "91.218.213.49:8000" "/ur1-mp3"}
};
static constexpr int kStationCount = sizeof(kStations) / sizeof(kStations[0]);

class InternetRadioPlayer {
public:
    void Play(int index = 0) {
        if (index < 0) index = kStationCount - 1;
        if (index >= kStationCount) index = 0;
        Stop();
        current_index_ = index;
        running_ = true;
        Board::GetInstance().SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);
        xTaskCreatePinnedToCore(TaskEntry, "web_radio", 12288, this, 4, &task_handle_, 1);
    }

    void Next() {
        Play((current_index_ + 1) % kStationCount);
    }

    void Stop() {
        running_ = false;
        if (task_handle_ != nullptr) {
            for (int i = 0; i < 40 && task_handle_ != nullptr; ++i) {
                vTaskDelay(pdMS_TO_TICKS(50));
            }
        }
        auto& app = Application::GetInstance();
        app.GetAudioService().EnableWakeWordDetection(true);
    }

    bool IsPlaying() const { return running_; }
    int CurrentIndex() const { return current_index_; }

private:
    std::atomic<bool> running_{false};
    int current_index_ = 0;
    TaskHandle_t task_handle_ = nullptr;

    static void TaskEntry(void* arg) {
        static_cast<InternetRadioPlayer*>(arg)->Run();
    }

    void Run() {
        static bool dec_registered = false;
        if (!dec_registered) {
            esp_audio_dec_register_default();
            dec_registered = true;
        }

        auto& app = Application::GetInstance();
        app.GetAudioService().EnableWakeWordDetection(false);

        const char* url = kStations[current_index_].url;
        ESP_LOGI(TAG, "Starting radio [%s]: %s", kStations[current_index_].name, url);

        constexpr size_t kRingSize = 131072; // 128 KB ring buffer in PSRAM
        uint8_t* ring = static_cast<uint8_t*>(heap_caps_malloc(kRingSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (!ring) {
            ring = static_cast<uint8_t*>(malloc(32768));
        }
        size_t ring_cap = ring ? kRingSize : 32768;

        auto codec = Board::GetInstance().GetAudioCodec();
        int out_rate = codec->output_sample_rate();
        if (out_rate <= 0) out_rate = 24000;

        while (running_ && ring) {
            if (app.GetDeviceState() != kDeviceStateIdle) {
                running_ = false;
                break;
            }

            esp_audio_dec_cfg_t dec_cfg = {};
            dec_cfg.type = ESP_AUDIO_TYPE_MP3;
            esp_audio_dec_handle_t decoder = nullptr;
            if (esp_audio_dec_open(&dec_cfg, &decoder) != ESP_AUDIO_ERR_OK || !decoder) {
                vTaskDelay(pdMS_TO_TICKS(500));
                continue;
            }

            esp_http_client_config_t http_cfg = {};
            http_cfg.url = url;
            http_cfg.timeout_ms = 8000;
            http_cfg.buffer_size = 16384;
            http_cfg.user_agent = "ESP32-Radio/1.0";
            esp_http_client_handle_t client = esp_http_client_init(&http_cfg);

            if (esp_http_client_open(client, 0) == ESP_OK) {
                esp_http_client_fetch_headers(client);
                size_t valid_bytes = 0;
                double phase = 0.0;
                std::vector<uint8_t> out_buf(16384);
                bool prebuffered = false;
                int empty_reads = 0;

                while (running_) {
                    if (app.GetDeviceState() != kDeviceStateIdle) {
                        running_ = false;
                        break;
                    }

                    if (valid_bytes < ring_cap - 8192) {
                        int to_read = static_cast<int>(ring_cap - valid_bytes);
                        if (to_read > 8192) to_read = 8192;
                        int r = esp_http_client_read(client, reinterpret_cast<char*>(ring + valid_bytes), to_read);
                        if (r > 0) {
                            valid_bytes += r;
                            empty_reads = 0;
                        } else if (r == 0) {
                            if (++empty_reads > 50) break;
                            vTaskDelay(pdMS_TO_TICKS(20));
                        } else {
                            break;
                        }
                    }

                    if (!prebuffered) {
                        if (valid_bytes < 24576) {
                            vTaskDelay(pdMS_TO_TICKS(20));
                            continue;
                        }
                        prebuffered = true;
                    }

                    if (valid_bytes < 1024) {
                        prebuffered = false;
                        continue;
                    }

                    esp_audio_dec_in_raw_t raw = {};
                    raw.buffer = ring;
                    raw.len = valid_bytes > 4096 ? 4096 : valid_bytes;

                    esp_audio_dec_out_frame_t frame = {};
                    frame.buffer = out_buf.data();
                    frame.len = out_buf.size();

                    esp_audio_err_t err = esp_audio_dec_process(decoder, &raw, &frame);

                    if (raw.consumed > 0 && raw.consumed <= valid_bytes) {
                        memmove(ring, ring + raw.consumed, valid_bytes - raw.consumed);
                        valid_bytes -= raw.consumed;
                    } else if (err != ESP_AUDIO_ERR_OK) {
                        memmove(ring, ring + 1, valid_bytes - 1);
                        valid_bytes -= 1;
                    }

                    if (err == ESP_AUDIO_ERR_OK && frame.decoded_size > 0) {
                        esp_audio_dec_info_t info = {};
                        int in_rate = 44100;
                        int channels = 2;
                        if (esp_audio_dec_get_info(decoder, &info) == ESP_AUDIO_ERR_OK) {
                            if (info.sample_rate > 0) in_rate = info.sample_rate;
                            if (info.channel > 0) channels = info.channel;
                        }

                        const int16_t* src = reinterpret_cast<const int16_t*>(out_buf.data());
                        int total_samples = frame.decoded_size / sizeof(int16_t);
                        int in_frames = total_samples / channels;

                        std::vector<int16_t> mono(in_frames);
                        for (int i = 0; i < in_frames; ++i) {
                            if (channels >= 2) {
                                mono[i] = static_cast<int16_t>((static_cast<int32_t>(src[i * channels]) + src[i * channels + 1]) / 2);
                            } else {
                                mono[i] = src[i];
                            }
                        }

                        double step = static_cast<double>(in_rate) / static_cast<double>(out_rate);
                        std::vector<int16_t> pcm;
                        pcm.reserve(static_cast<size_t>(in_frames / step) + 4);
                        while (phase < in_frames) {
                            pcm.push_back(mono[static_cast<int>(phase)]);
                            phase += step;
                        }
                        phase -= in_frames;

                        if (!pcm.empty() && running_ && app.GetDeviceState() == kDeviceStateIdle) {
                            codec->EnableOutput(true);
                            codec->OutputData(pcm);
                        }
                    }
                }
                esp_http_client_close(client);
            }
            esp_http_client_cleanup(client);
            esp_audio_dec_close(decoder);
            if (running_) {
                vTaskDelay(pdMS_TO_TICKS(500));
            }
        }

        if (ring) free(ring);
        running_ = false;
        task_handle_ = nullptr;
        app.GetAudioService().EnableWakeWordDetection(true);
        vTaskDelete(nullptr);
    }
};

static InternetRadioPlayer g_radio;

class CompactWifiBoard : public WifiBoard {
private:
    i2c_master_bus_handle_t display_i2c_bus_;
    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    Display* display_ = nullptr;
    Button boot_button_;
    Button touch_button_;
    knob_handle_t knob_ = nullptr;

    void InitializeDisplayI2c() {
        i2c_master_bus_config_t bus_config = {
            .i2c_port = (i2c_port_t)0,
            .sda_io_num = DISPLAY_SDA_PIN,
            .scl_io_num = DISPLAY_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags = {
                .enable_internal_pullup = 1,
            },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &display_i2c_bus_));
    }

    void InitializeSsd1306Display() {
        esp_lcd_panel_io_i2c_config_t io_config = {
            .dev_addr = 0x3C,
            .scl_speed_hz = 400 * 1000,
            .control_phase_bytes = 1,
            .lcd_cmd_bits = 8,
            .lcd_param_bits = 8,
            .on_color_trans_done = nullptr,
            .user_ctx = nullptr,
            .flags = {
                .dc_low_on_data = 0,
                .disable_control_phase = 0,
            },
        };
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(display_i2c_bus_, &io_config, &panel_io_));

        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = GPIO_NUM_NC;
        panel_config.bits_per_pixel = 1;

        esp_lcd_panel_ssd1306_config_t ssd1306_config = {
            .height = static_cast<uint8_t>(DISPLAY_HEIGHT),
        };
        panel_config.vendor_config = &ssd1306_config;

#ifdef SH1106
        ESP_ERROR_CHECK(esp_lcd_new_panel_sh1106(panel_io_, &panel_config, &panel_));
#else
        ESP_ERROR_CHECK(esp_lcd_new_panel_ssd1306(panel_io_, &panel_config, &panel_));
#endif
        ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_));
        if (esp_lcd_panel_init(panel_) != ESP_OK) {
            display_ = new NoDisplay();
            return;
        }
        ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel_, false));
        ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_, true));
        display_ = new OledDisplay(panel_io_, panel_, DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
    }

    static void OnKnobLeft(void* arg, void* data) {
        auto* board = static_cast<CompactWifiBoard*>(data);
        auto codec = board->GetAudioCodec();
        int volume = codec->output_volume() - 5;
        if (volume < 0) volume = 0;
        codec->SetOutputVolume(volume);
    }

    static void OnKnobRight(void* arg, void* data) {
        auto* board = static_cast<CompactWifiBoard*>(data);
        auto codec = board->GetAudioCodec();
        int volume = codec->output_volume() + 5;
        if (volume > 100) volume = 100;
        codec->SetOutputVolume(volume);
    }

    void InitializeKnob() {
        gpio_set_direction(VOLUME_UP_BUTTON_GPIO, GPIO_MODE_INPUT);
        gpio_set_direction(VOLUME_DOWN_BUTTON_GPIO, GPIO_MODE_INPUT);
        gpio_pullup_en(VOLUME_UP_BUTTON_GPIO);
        gpio_pullup_en(VOLUME_DOWN_BUTTON_GPIO);

        knob_config_t cfg = {
            .default_direction = 0,
            .gpio_encoder_a = VOLUME_UP_BUTTON_GPIO,
            .gpio_encoder_b = VOLUME_DOWN_BUTTON_GPIO,
        };
        knob_ = iot_knob_create(&cfg);
        if (knob_) {
            iot_knob_register_cb(knob_, KNOB_LEFT, OnKnobLeft, this);
            iot_knob_register_cb(knob_, KNOB_RIGHT, OnKnobRight, this);
        }
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            if (g_radio.IsPlaying()) {
                g_radio.Stop();
                return;
            }
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        });

        boot_button_.OnDoubleClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() != kDeviceStateIdle) {
                app.SetDeviceState(kDeviceStateIdle);
            }
            if (g_radio.IsPlaying()) {
                g_radio.Next();
            } else {
                g_radio.Play(0);
            }
        });

        touch_button_.OnPressDown([this]() {
            if (g_radio.IsPlaying()) g_radio.Stop();
            Application::GetInstance().StartListening();
        });
        touch_button_.OnPressUp([this]() {
            Application::GetInstance().StopListening();
        });
    }

    void InitializeTools() {
        static LampController lamp(LAMP_GPIO);
        auto& mcp = McpServer::GetInstance();

        mcp.AddTool("self.radio.play",
            "Turn on and play Ukrainian radio station: 0=Radio NV, 1=Radio Promin (music), 2=Ukrainske Radio",
            PropertyList({
                Property("station", kPropertyTypeInteger, 0, 0, kStationCount - 1)
            }),
            [](const PropertyList& props) -> ReturnValue {
                int idx = props["station"].value<int>();
                auto& app = Application::GetInstance();
                app.Schedule([idx]() {
                    for (int i = 0; i < 150; ++i) {
                        vTaskDelay(pdMS_TO_TICKS(100));
                        if (Application::GetInstance().GetDeviceState() == kDeviceStateIdle) {
                            vTaskDelay(pdMS_TO_TICKS(1800));
                            break;
                        }
                    }
                    if (Application::GetInstance().GetDeviceState() == kDeviceStateIdle) {
                        g_radio.Play(idx);
                    }
                });
                return std::string("Playing ") + kStations[idx].name;
            });

        mcp.AddTool("self.radio.stop",
            "Turn off and stop radio playback",
            PropertyList(),
            [](const PropertyList& props) -> ReturnValue {
                g_radio.Stop();
                return std::string("Radio stopped");
            });
    }

public:
    CompactWifiBoard() :
        boot_button_(BOOT_BUTTON_GPIO),
        touch_button_(TOUCH_BUTTON_GPIO) {
        InitializeDisplayI2c();
        InitializeSsd1306Display();
        InitializeButtons();
        InitializeKnob();
        InitializeTools();
    }

    virtual void SetPowerSaveLevel(PowerSaveLevel level) override {
        if (g_radio.IsPlaying() && level == PowerSaveLevel::LOW_POWER) {
            WifiBoard::SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);
            return;
        }
        WifiBoard::SetPowerSaveLevel(level);
    }

    virtual Led* GetLed() override {
        static SingleLed led(BUILTIN_LED_GPIO);
        return &led;
    }

    virtual AudioCodec* GetAudioCodec() override {
#ifdef AUDIO_I2S_METHOD_SIMPLEX
        static NoAudioCodecSimplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT, AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
#else
        static NoAudioCodecDuplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_BCLK, AUDIO_I2S_GPIO_WS, AUDIO_I2S_GPIO_DOUT, AUDIO_I2S_GPIO_DIN);
#endif
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }
};

DECLARE_BOARD(CompactWifiBoard);
