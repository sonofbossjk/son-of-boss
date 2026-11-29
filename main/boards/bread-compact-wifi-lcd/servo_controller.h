// Son of Boss - head servo (SG90 / MG90S) controlled by the AI through MCP tools.
#ifndef __SERVO_CONTROLLER_H__
#define __SERVO_CONTROLLER_H__

#include "mcp_server.h"

#include <driver/ledc.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

class ServoController {
private:
    gpio_num_t gpio_num_;
    int angle_ = 90;
    static constexpr ledc_timer_t kTimer = LEDC_TIMER_2;
    static constexpr ledc_channel_t kChannel = LEDC_CHANNEL_2;
    static constexpr ledc_timer_bit_t kResolution = LEDC_TIMER_14_BIT;
    static constexpr uint32_t kMaxDuty = (1 << 14) - 1;
    static constexpr int kPeriodUs = 20000;  // 50 Hz
    static constexpr int kMinPulseUs = 500;
    static constexpr int kMaxPulseUs = 2500;

    void Write(int angle) {
        if (angle < 0) angle = 0;
        if (angle > 180) angle = 180;
        angle_ = angle;
        int pulse = kMinPulseUs + (kMaxPulseUs - kMinPulseUs) * angle / 180;
        uint32_t duty = (uint32_t)((uint64_t)pulse * kMaxDuty / kPeriodUs);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, kChannel, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, kChannel);
    }

    void MoveSmooth(int target, int step_delay_ms = 8) {
        int step = target > angle_ ? 2 : -2;
        while ((step > 0 && angle_ < target) || (step < 0 && angle_ > target)) {
            int next = angle_ + step;
            if ((step > 0 && next > target) || (step < 0 && next < target)) next = target;
            Write(next);
            vTaskDelay(pdMS_TO_TICKS(step_delay_ms));
        }
    }

public:
    ServoController(gpio_num_t gpio_num) : gpio_num_(gpio_num) {
        if (gpio_num_ == GPIO_NUM_NC) {
            return;
        }
        ledc_timer_config_t timer = {};
        timer.speed_mode = LEDC_LOW_SPEED_MODE;
        timer.duty_resolution = kResolution;
        timer.timer_num = kTimer;
        timer.freq_hz = 50;
        timer.clk_cfg = LEDC_AUTO_CLK;
        ESP_ERROR_CHECK(ledc_timer_config(&timer));

        ledc_channel_config_t channel = {};
        channel.gpio_num = gpio_num_;
        channel.speed_mode = LEDC_LOW_SPEED_MODE;
        channel.channel = kChannel;
        channel.timer_sel = kTimer;
        channel.duty = 0;
        channel.hpoint = 0;
        ESP_ERROR_CHECK(ledc_channel_config(&channel));
        Write(90);

        auto& mcp_server = McpServer::GetInstance();

        mcp_server.AddTool("self.head.nod",
            "Nod your head (gat dau) a few times, e.g. to say yes, agree, greet, or show you are happy.",
            PropertyList(), [this](const PropertyList& properties) -> ReturnValue {
                for (int i = 0; i < 2; i++) {
                    MoveSmooth(65);
                    MoveSmooth(115);
                }
                MoveSmooth(90);
                return true;
            });

        mcp_server.AddTool("self.head.set_angle",
            "Tilt your head to an angle. 90 is straight, smaller looks down, larger looks up.",
            PropertyList(std::vector<Property>{Property("angle", kPropertyTypeInteger, 90, 0, 180)}),
            [this](const PropertyList& properties) -> ReturnValue {
                MoveSmooth(properties["angle"].value<int>());
                return true;
            });

        mcp_server.AddTool("self.head.get_angle", "Get the current head angle (0-180).",
            PropertyList(), [this](const PropertyList& properties) -> ReturnValue {
                return angle_;
            });
    }
};

#endif  // __SERVO_CONTROLLER_H__
