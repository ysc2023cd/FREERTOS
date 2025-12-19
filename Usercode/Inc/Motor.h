#ifndef MOTOR_H
#define MOTOR_H

#include "main.h"
#include "pid.h"
class Motor{
private:
    const float ratio_ ;//减速比
    float angle_ ;
    float delta_angle_ ;
    float ecd_angle_ ;
    float last_ecd_angle_ ;
    float delta_ecd_angle_ ;
    float rotate_speed_ ;
    float current_ ;
    float temp_ ;

    //PID
    PID spid_, ppid_;

    float target_speed_, fdb_speed_, feedforward_speed_;
    float feedforward_intensity_, output_intensity_;

    // 编码器相关变量
    int16_t ecd_received = 0;
    int16_t current_received = 0;

public:
    float target_angle_, fdb_angle_;
    uint8_t tx_data[8] = {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00};
    enum CONTROL_METHOD{
        TORQUE,
        SPEED,
        POSITION_SPEED,
      } control_method_;
    explicit Motor(const float ratio,CONTROL_METHOD control_method,PID ppid,PID spid)
    : ratio_(ratio),control_method_(control_method),ppid_(ppid),spid_(spid),
      angle_(0.0f),
      delta_angle_(0.0f),
      ecd_angle_(0.0f),
      last_ecd_angle_(0.0f) {}

    void canRxMsgCallback(const uint8_t rx_data[8]);
    float linearMapping(int in, int in_min, int in_max, float out_min, float out_max);

    float FeedforwardIntensityCalc(float current_angle);
    void SetPosition(float target_position, float feedforward_speed = 0, float feedforward_intensity = 0);
    void SetSpeed(float target_speed, float feedforward_intensity = 0);
    void SetIntensity(float intensity);
    int Handle();
};

#endif //FREERTOS_MOTOR_H