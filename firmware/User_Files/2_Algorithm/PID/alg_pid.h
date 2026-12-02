/**
 * @file alg_pid.h
 * @brief 位置误差到力矩输出的 PID 控制。
 */

#ifndef ALG_PID_H
#define ALG_PID_H

class Class_PID
{
public:
    void Reset() { integral = 0.0f; }
    float Step(float error, float error_speed, float dt, float limit,
               float slew, float &last_torque);

private:
    float integral = 0.0f;
};

#endif
