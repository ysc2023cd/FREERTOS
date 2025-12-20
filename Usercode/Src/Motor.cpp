#include "Motor.h"
#include <cmath>
#define PI 3.1415926535
#define INTENSITY_MAX 16384
extern uint8_t stop_flag;
void Motor::canRxMsgCallback(const uint8_t rx_data[8])
{
    //位运算解码
    ecd_received = (int16_t)(rx_data[0] << 8 | rx_data[1]);
    ecd_angle_ = linearMapping(ecd_received, 0, 8191, 0, 360);
    rotate_speed_ = static_cast<float>((int16_t)(rx_data[2] << 8 | rx_data[3]));
    current_received = (int16_t)(rx_data[4] << 8 | rx_data[5]);
    current_ = linearMapping(current_received, -16384, 16384, -3, 3);
    temp_ = rx_data[6];
    //角度解算
    delta_ecd_angle_ = ecd_angle_ - last_ecd_angle_;
    if (delta_ecd_angle_ > 180) delta_ecd_angle_ = 360 - delta_ecd_angle_;
    else if (delta_ecd_angle_ < -180) delta_ecd_angle_ = 360 + delta_ecd_angle_;
    delta_angle_ = delta_ecd_angle_ / ratio_;
    last_ecd_angle_ = ecd_angle_;
    angle_ += delta_angle_;

    fdb_angle_ = angle_;
    fdb_speed_ = rotate_speed_ ;
}

float Motor::linearMapping(int in, int in_min, int in_max, float out_min, float out_max)
{
    return (in - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

float Motor::FeedforwardIntensityCalc(float current_angle) {
    // float m = 0.5;
    // float g = 9.81f;
    // float l = 0.05524;
    // float torque = m * g * l * sinf(current_angle * PI / 180.0f);
    // feedforward_intensity_ = torque / 0.3f ;
    feedforward_intensity_ = 0;
    return feedforward_intensity_;
}

void Motor::SetPosition(float target_position, float feedforward_speed, float feedforward_intensity) {
    control_method_ = POSITION_SPEED;
    target_angle_ = target_position;
    feedforward_speed_ = feedforward_speed;
    feedforward_intensity_ = feedforward_intensity;

}
void Motor::SetSpeed(float target_speed, float feedforward_intensity) {
    control_method_ = SPEED;
    target_speed_ = target_speed;
    feedforward_intensity_ = feedforward_intensity;
}

void Motor::SetIntensity(float intensity) {
    control_method_ = TORQUE;
    output_intensity_ = intensity;
}

int Motor::Handle() {
    if (stop_flag==1) {
        output_intensity_ = 0;
        spid_.reset();
        ppid_.reset();
    }else {
        switch (control_method_) {
            case POSITION_SPEED: {
                    // 位置环：计算期望速度（含前馈）
                    FeedforwardIntensityCalc(angle_);
                    target_speed_ = ppid_.calc(target_angle_, fdb_angle_);
                    target_speed_ += feedforward_speed_;  // 前馈速度
                    // 速度环：计算输出
                    output_intensity_ = spid_.calc(target_speed_, fdb_speed_) + feedforward_intensity_;
                break;
            }

            case SPEED: {
                // 速度环直接计算
                FeedforwardIntensityCalc(angle_);
                output_intensity_ = spid_.calc(target_speed_, fdb_speed_) + feedforward_intensity_;
                break;
            }

            case TORQUE: {
                // 直接输出
                FeedforwardIntensityCalc(angle_);
                output_intensity_ += feedforward_intensity_;
                break;
            }
        }
    }
    int16_t intensity = output_intensity_ / 3 * 16384;
    if (intensity > INTENSITY_MAX) {
        intensity = INTENSITY_MAX;
    }
    else if (intensity < -INTENSITY_MAX) {
        intensity = -INTENSITY_MAX;
    }
    tx_data[0] = (uint8_t)(intensity >> 8 & 0xFF);
    tx_data[1] = (uint8_t)(intensity);
    return intensity;
}