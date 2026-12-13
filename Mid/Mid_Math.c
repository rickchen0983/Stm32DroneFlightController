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

#include "Mid_Math.h"
#include <math.h>
#include "Mid_System.h"

const float BB_PI = 3.1415926535;
const float RtA = 57.2957795f;
const float AtR = 0.0174532925f;
const float Gyro_G = 0.03051756f * 2; //Gyro scale for +/-2000 dps is 4000/65536 dps per count.
const float Gyro_Gr = 0.0005326f * 2; //Multiply degrees per second by pi/180 for radians per second.
////in  -+500
////out exp -+500
//int16_t Math_AngelEXP(int16_t in){
//	int16_t tmp2 ,tmp,value;
//	tmp = Math_min(Math_abs(in),500); //[0 , +500]
//	tmp2 = tmp/100;
//	value =	Angel_EXP[tmp2] + (tmp-tmp2*100) * (Angel_EXP[tmp2+1]-Angel_EXP[tmp2]) / 100;
//	if(in<0)value = -value;
//	return value;
//}

////Map throttle input.
//int16_t Math_ThrEXP(int16_t RCThr){
//	int16_t tmp2 ,tmp,value;
//	if(RCThr <1000)return RCThr; // Bypass exponential mapping below minimum throttle.
//	tmp = Math_Constrain(RCThr,1000,2000);
//  	tmp = (unsigned int)(tmp-1000)*1000/(2000-1000); // [1000;2000] -> [0;1000]
//  	tmp2 = tmp/100;
//  	value = ThrottleEXP[tmp2] + (tmp-tmp2*100) * (ThrottleEXP[tmp2+1]-ThrottleEXP[tmp2]) / 100; // [0;1000] -> expo -> [MINTHROTTLE;MAXTHROTTLE]
//  	return value;
//}

/*====================================================================================================*/
/*====================================================================================================*
**Q_rsqrt
**Fast trigonometric approximation
**Input: number  
**Output: result
**Notes: none
**====================================================================================================*/
/*====================================================================================================*/
//Linear approximation
//Q (4/BB_PI x - 4/BB_PI^2 x^2) + P (4/BB_PI x - 4/BB_PI^2 x^2)^2
#ifndef TAPYOR
float sine(float x) // Input range (-pi, pi)
{
    const float Q = 0.775;
    const float P = 0.225;
    const float B = 4 / BB_PI;
    const float C = -4 / (BB_PI * BB_PI);
    float y = B * x + C * x * fabs(x);
    return (Q * y + P * y * fabs(y));
}
#else
//Fourth-order Taylor error grows near pi.
//sinx= x- x^3/3! + x^5/5! - x^7/7!+ x^9/9! . = sum (-1)^n x^(2n+1)/(2n+1)!
float sine(float x)
{
    float t = x;
    float result = x;
    float X2 = x * x;
    uint8_t cnt = 1;

    do
    {
        t = -t;
        t *= X2;
        result += t / ((cnt << 1) + 1);
        cnt++;
    } while(cnt < 5); //Sixth order

    return result;
}
#endif
//http://wenku.baidu.com/link?url=jUswZ3G2z26IUS72IkeZrizc5V9VdR1sTF8xGCOHPFW0P70bGjjm5zhNxvRT36X31TMoFf6S-9lMoIkK4pPwExAaEZGtRpWggdQAzpg3Fsu
//cos(x)=sin(BB_PI/2+x)=sin(BB_PI/2-x)
//cos(x-BB_PI/2)=sin(x)
float cosine(float x)
{
    return sine(x + BB_PI / 2); //Use the quadrant to determine the sign.
}

//Arctangent Maclaurin series, intended for angles below 70 degrees.
//http://www.zybang.com/question/246f9997776f7d5cc636b10aff27a1cb.html
float arctan(float x) //  (-1 , +1)    Series approximation
{
    float t = x;
    float result = 0;
    float X2 = x * x;
    unsigned char cnt = 1;
    do
    {
        result += t / ((cnt << 1) - 1);
        t = -t;
        t *= X2;
        cnt++;
    } while(cnt <= 6); //Finish the series expansion.
    return result;
}

//Arcsine Maclaurin series for -1 < x < 1, most accurate below 42 degrees.
//http://xuxzmail.blog.163.com/blog/static/25131916200971794014536/
const float PI_2 = 1.570796f;

float arcsin(float x) //Expansion about zero for -1 < x < 1
{
    float d = 1;
    float t = x;
    unsigned char cnt = 1;
    float result = 0;
    float X2 = x * x;

    if(x >= 1.0f)
    {
        return PI_2;
    }
    if(x <= -1.0f)
    {
        return -PI_2;
    }
    do
    {
        result += t / (d * ((cnt << 1) - 1));
        t *= X2 * ((cnt << 1) - 1); //
        d *= (cnt << 1);            //2 4 6 8 10 ...
        cnt++;
    } while(cnt <= 6);

    return result;
}

//Clamp input to the valid domain.
float safe_asin(float v)
{
    if(isnan(v))
    {
        return 0.0;
    }
    if(v >= 1.0f)
    {
        return BB_PI / 2;
    }
    if(v <= -1.0f)
    {
        return -BB_PI / 2;
    }
    return asinf(v);
}

/*====================================================================================================*/
/*====================================================================================================*
**Q_rsqrt
**Fast inverse square root 
**Input: number  
**Output: result
**Notes: none
**====================================================================================================*/
/*====================================================================================================*/
float Q_rsqrt(float number)
{
    long i;
    float x2, y;
    const float threehalfs = 1.5F;

    x2 = number * 0.5F;
    y = number;
    i = *(long *)&y;
    i = 0x5f3759df - (i >> 1);
    y = *(float *)&i;
    y = y * (threehalfs - (x2 * y * y)); // First Newton iteration
    return y;
}

/**************************Implementation********************************************
*array_astrict_lower(int16_t *array, int16_t value)
*Clamp array values to the lower bound.
array points to the destination.
*             value      
No return value
*******************************************************************************/
void array_astrict(int16_t *array, int16_t lower, int16_t upper)
{
    int16_t length = sizeof(array);
    uint16_t i = 0;
    for(i = 0; i < length; i++)
    {
        if(*(array + i) < lower)
        {
            *(array + i) = lower;
        }
        else if(*(array + i) > upper)
        {
            *(array + i) = upper;
        }
    }
}

/**************************Implementation********************************************
*array_assign(int16_t *array, int16_t value)
*Assign array values.
array points to the destination. 
*             value      
No return value
*******************************************************************************/
void array_assign(int16_t *array, int16_t value)
{
    uint16_t length = sizeof(array);
    uint16_t i = 0;
    for(i = 0; i < length; i++)
    {
        *(array + i) = value;
    }
}

/**************************Implementation********************************************
*data_limit(float data, float toplimit, float lowerlimit)
*Clamp the input.
data is the input value. 
*             toplimit is the upper bound.
*             lowerlimit is the lower bound.
No return value
*******************************************************************************/
float data_limit(float data, float toplimit, float lowerlimit)
{
    if(data > toplimit)
    {
        data = toplimit;
    }
    else if(data < lowerlimit)
    {
        data = lowerlimit;
    }
    return data;
}

/***********************************************
  * @brief Adaptive gain parameter
  * @param  None
  * @retval None
************************************************/
float VariableParameter(float error)
{
    float result = 0;

    if(error < 0)
    {
        error = -error;
    }
    if(error > 0.6f)
    {
        error = 0.6f;
    }
    result = 1 - 1.667f * error;
    if(result < 0)
    {
        result = 0;
    }
    return result;
}

float middle_3(float input)
{
    static float last, previous;
    float a = last, b = previous;
    previous = last;
    last = input;
    if(a > b)
    {
        float tmp = a;
        a = b;
        b = tmp;
    }
    return input < a ? a : (input > b ? b : input);
}

/**************************Implementation********************************************
*rad(double angle)
*Convert degrees to radians.
Input: degrees
Output: radians
*******************************************************************************/
//float Rad(float angle)
//{
//    return angle * AtR ;
//}
/**************************Implementation********************************************
*degree(double rad)
*Convert radians to degrees.	
Input: radians
Output: degrees
*******************************************************************************/

float my_deathzoom_2(float x, float zoom)
{
    float t;

    if(x > -zoom && x < zoom)
    {
        t = 0;
    }
    else
    {
        t = x;
    }
    return (t);
}

float my_deathzoom(float x, float zoom)
{
    float t;
    if(x > 0)
    {
        t = x - zoom;
        if(t < 0)
        {
            t = 0;
        }
    }
    else
    {
        t = x + zoom;
        if(t > 0)
        {
            t = 0;
        }
    }
    return (t);
}

/******************* (C) COPYRIGHT 2012 WildFire Team *****END OF FILE************/
