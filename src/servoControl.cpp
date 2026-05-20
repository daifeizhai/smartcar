#include "servoControl.hpp"
#include "camera.h"
#include "global.h"

ServoControl::ServoControl(PwmController& servo, PIDController& servoPID, cv::Size imgSize, int foresee, int servoMin, int servoMax):
                servo(servo), servoPID(servoPID), imgSize(imgSize), foresee(foresee), servoMin(servoMin), servoMax(servoMax)
{

}

ServoControl::~ServoControl()
{

}

void ServoControl::servoControl(std::vector<int> mLine)
{
    double error = getError(mLine);

    servoPID.setPID(kp, ki, kd);
    double steerOutput = servoPID.update(error);

    // 将归一化的 PID 输出映射到 PWM 占空比（纳秒）
    // error 范围 [-1, 1]，PID 输出量级约 [-2, 2]
    // 乘以 7.5 得到 ±15% 的 PWM 周期，即 ±450,000ns 的转向范围
    double steerPercent = steerOutput * 7.5;
    steerPercent = std::clamp(steerPercent, -15.0, 15.0);
    int servoduty = static_cast<int>(steerPercent / 100.0 * servo.readPeriod() + servo_mid);
    servoduty = std::clamp(servoduty, servoMin, servoMax);
    servo.setDutyCycle(servoduty);
}

double ServoControl::getError(std::vector<int> mLine)
{
    double error = 0;
    error = ((float)(mLine[foresee]-(imgSize.width/2)))/imgSize.width; // 归一化误差，范围约为 [-0.5, 0.5]
    error *= -2; // 扩大误差范围到 [-1, 1]
    // std::cout << "error: " << error << std::endl;
    return error;
}