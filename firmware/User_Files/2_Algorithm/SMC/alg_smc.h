/**
 * @file alg_smc.h
 * @brief 超螺旋滑模力矩控制。
 */

#ifndef ALG_SMC_H
#define ALG_SMC_H

class Class_SMC
{
public:
    void Reset() { integral = 0.0f; }

    float Step(float &last_torque, float ref, float ref_speed, float position,
               float speed, float dt, float limit, float slew);
    float Step_Demo(float &last_torque, float ref, float ref_speed, float position,
                    float speed, float dt, float limit, float slew);

private:
    struct Struct_Gains
    {
        float inertia, lambda, k1, k2, phi;
    };

    float integral = 0.0f;

    float Calculate(const Struct_Gains &gains, float &last_torque, float ref, float ref_speed,
                    float position, float speed, float dt, float limit, float slew, bool rate_aware);
};

#endif
