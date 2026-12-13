//========================================================================
//	Hobby Electronics Studio - https://devotee.taobao.com/
//	STM32 quadcopter QQ group 810149456
//	Author: Xiao Liu
//	Phone: 13728698082
//	Email: 1042763631@qq.com
//	Date: 2018-05-17
//	Version 1.0
//========================================================================
//Kit: https://devotee.taobao.com/
//                 Hobby Electronics Studio
//Original license notice
//
//         For educational use only. Commercial use is prohibited and may result in legal action.
//
//
//
#include "Driver_IMU_MPU6050.h"
#include "Driver_I2C.h"
#include "Driver_Delay.h"

#define FAILED 1
#define SMPLRT_DIV 0x19   //Gyro sample divider, e.g. 0x07 for 125 Hz with a 1 kHz source
#define CONFIGL 0x1A      //Low-pass filter, e.g. 0x06 for 5 Hz
#define GYRO_CONFIG 0x1B  //Gyro range and self-test, 0x18 for +/-2000 dps
#define ACCEL_CONFIG 0x1C //Accelerometer self-test, range and high-pass filter
#define ACCEL_ADDRESS 0x3B
#define ACCEL_XOUT_H 0x3B
#define ACCEL_XOUT_L 0x3C
#define ACCEL_YOUT_H 0x3D
#define ACCEL_YOUT_L 0x3E
#define ACCEL_ZOUT_H 0x3F
#define ACCEL_ZOUT_L 0x40
#define TEMP_OUT_H 0x41
#define TEMP_OUT_L 0x42
#define GYRO_XOUT_H 0x43
#define GYRO_ADDRESS 0x43
#define GYRO_XOUT_L 0x44
#define GYRO_YOUT_H 0x45
#define GYRO_YOUT_L 0x46
#define GYRO_ZOUT_H 0x47
#define GYRO_ZOUT_L 0x48
#define PWR_MGMT_1 0x6B //Power management, 0x00 for normal operation
#define WHO_AM_I 0x75   //Read-only WHO_AM_I, default 0x68
#define MPU6050_PRODUCT_ID 0x68
#define MPU6052C_PRODUCT_ID 0x72

//#define   MPU6050_is_DRY()      GPIO_ReadOutBit(HT_GPIOC, GPIO_PIN_0)// Data-ready interrupt input
#ifdef USE_I2C_HARDWARE

#define MPU6050_ADDRESS 0xD0 //0x68
#else
#define MPU6050_ADDRESS 0xD0 //I2C write address byte. Add 1 for reads.
#endif

int8_t mpu6050_rest(void)
{
    if(IIC_Write_One_Byte(MPU6050_ADDRESS, PWR_MGMT_1, 0x80) == FAILED)
    {
        return FAILED; //Reset
    }
    delay_ms(20);
    return 0;
}

int8_t mpu6050_configure(void)
{
    uint8_t result;
    result = IIC_Write_One_Byte(MPU6050_ADDRESS, PWR_MGMT_1, 0x80); //Reset
    delay_ms(100);
    result += IIC_Write_One_Byte(MPU6050_ADDRESS, SMPLRT_DIV, 0x02);   //Gyro sample rate divider
    result += IIC_Write_One_Byte(MPU6050_ADDRESS, PWR_MGMT_1, 0x03);   //Use the gyro Z clock reference.
    result += IIC_Write_One_Byte(MPU6050_ADDRESS, CONFIGL, 0x03);      //Low-pass filter, 0x03 for 42 Hz
    result += IIC_Write_One_Byte(MPU6050_ADDRESS, GYRO_CONFIG, 0x18);  //+-2000deg/s
    result += IIC_Write_One_Byte(MPU6050_ADDRESS, ACCEL_CONFIG, 0x09); //+-4G
    if(result != 0)
    {
        return FAILED;
    }
    result = IIC_Read_One_Byte(MPU6050_ADDRESS, WHO_AM_I);
    if(result != MPU6050_PRODUCT_ID)
    {
        return FAILED;
    }
    return 0;
}

int8_t mpu6050_read_raw(uint8_t buffer[12])
{
    return IIC_read_Bytes(MPU6050_ADDRESS, ACCEL_XOUT_H, buffer, 6) ||
           IIC_read_Bytes(MPU6050_ADDRESS, GYRO_XOUT_H, &buffer[6], 6);
}
