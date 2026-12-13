/******************************************************************************************************
 * Update the PID parameters.
 *
 * @param[in] pid         A pointer to the pid object.
 * @param[in] measured    The measured value
 * @param[in] updateError Set to TRUE if error should be calculated.
 *                        Set to False if pidSetError() has been used.
 * @return PID algorithm output
 *******************************************************************************************************/
#include "Mid_IMU.h"
#include "Mid_Math.h"
#include <math.h>

static float NormAccz;

typedef volatile struct
{
    float q0;
    float q1;
    float q2;
    float q3;
} Quaternion;

void GetAngle(const _st_Mpu *pMpu, _st_AngE *pAngE, float dt)
{
    volatile struct V
    {
        float x;
        float y;
        float z;
    } Gravity, Acc, Gyro, AccGravity;

    static struct V GyroIntegError = {0};
    static float KpDef = 0.8f;
    static float KiDef = 0.0003f;
    static Quaternion NumQ = {1, 0, 0, 0};
    float q0_t, q1_t, q2_t, q3_t;
    //float NormAcc;
    float NormQuat;
    float HalfTime = dt * 0.5f;

    // Extract the gravity vector from the rotation matrix.
    Gravity.x = 2 * (NumQ.q1 * NumQ.q3 - NumQ.q0 * NumQ.q2);
    Gravity.y = 2 * (NumQ.q0 * NumQ.q1 + NumQ.q2 * NumQ.q3);
    Gravity.z = 1 - 2 * (NumQ.q1 * NumQ.q1 + NumQ.q2 * NumQ.q2);
    // Normalize acceleration.
    NormQuat = Q_rsqrt(squa(MPU6050.accX) + squa(MPU6050.accY) + squa(MPU6050.accZ));

    Acc.x = pMpu->accX * NormQuat;
    Acc.y = pMpu->accY * NormQuat;
    Acc.z = pMpu->accZ * NormQuat;
    //Cross product error
    AccGravity.x = (Acc.y * Gravity.z - Acc.z * Gravity.y);
    AccGravity.y = (Acc.z * Gravity.x - Acc.x * Gravity.z);
    AccGravity.z = (Acc.x * Gravity.y - Acc.y * Gravity.x);
    //Integrate the acceleration correction.
    GyroIntegError.x += AccGravity.x * KiDef;
    GyroIntegError.y += AccGravity.y * KiDef;
    GyroIntegError.z += AccGravity.z * KiDef;
    //Apply the correction to angular velocity.
    Gyro.x = pMpu->gyroX * Gyro_Gr + KpDef * AccGravity.x + GyroIntegError.x; //Radians
    Gyro.y = pMpu->gyroY * Gyro_Gr + KpDef * AccGravity.y + GyroIntegError.y;
    Gyro.z = pMpu->gyroZ * Gyro_Gr + KpDef * AccGravity.z + GyroIntegError.z;
    // Update the quaternion using first-order integration.

    q0_t = (-NumQ.q1 * Gyro.x - NumQ.q2 * Gyro.y - NumQ.q3 * Gyro.z) * HalfTime;
    q1_t = (NumQ.q0 * Gyro.x - NumQ.q3 * Gyro.y + NumQ.q2 * Gyro.z) * HalfTime;
    q2_t = (NumQ.q3 * Gyro.x + NumQ.q0 * Gyro.y - NumQ.q1 * Gyro.z) * HalfTime;
    q3_t = (-NumQ.q2 * Gyro.x + NumQ.q1 * Gyro.y + NumQ.q0 * Gyro.z) * HalfTime;

    NumQ.q0 += q0_t;
    NumQ.q1 += q1_t;
    NumQ.q2 += q2_t;
    NumQ.q3 += q3_t;
    // Normalize the quaternion.
    NormQuat = Q_rsqrt(squa(NumQ.q0) + squa(NumQ.q1) + squa(NumQ.q2) + squa(NumQ.q3));
    NumQ.q0 *= NormQuat;
    NumQ.q1 *= NormQuat;
    NumQ.q2 *= NormQuat;
    NumQ.q3 *= NormQuat;

    {
        /*Z direction in body coordinates*/
        float vecxZ = 2 * NumQ.q0 * NumQ.q2 - 2 * NumQ.q1 * NumQ.q3;     /*Matrix element (3,1)*/
        float vecyZ = 2 * NumQ.q2 * NumQ.q3 + 2 * NumQ.q0 * NumQ.q1;     /*Matrix element (3,2)*/
        float veczZ = 1 - 2 * NumQ.q1 * NumQ.q1 - 2 * NumQ.q2 * NumQ.q2; /*Matrix element (3,3)*/
#ifdef YAW_GYRO
        *(float *)pAngE =
            atan2f(2 * NumQ.q1 * NumQ.q2 + 2 * NumQ.q0 * NumQ.q3, 1 - 2 * NumQ.q2 * NumQ.q2 - 2 * NumQ.q3 * NumQ.q3) *
            RtA; //yaw
#else
        float yaw_G = pMpu->gyroZ * Gyro_G;   //Convert gyro Z to degrees per second at +/-2000 dps.
        if((yaw_G > 1.0f) || (yaw_G < -1.0f)) //Ignore small yaw rates as noise.
        {
            pAngE->yaw += yaw_G * dt; //Integrate yaw rate.
        }
#endif
        pAngE->pitch = asin(vecxZ) * RtA; //Pitch

        pAngE->roll = atan2f(vecyZ, veczZ) * RtA; //Roll

        NormAccz = pMpu->accX * vecxZ + pMpu->accY * vecyZ +
                   pMpu->accZ * veczZ; /*Vertical acceleration projected from body axes*/
    }
}

float GetAccz(void)
{
    return NormAccz;
}
