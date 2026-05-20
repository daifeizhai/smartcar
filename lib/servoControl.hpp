#pragma once

#include <iostream>
#include <opencv2/core.hpp>

#include "PIDController.h"
#include "PwmController.h"

class ServoControl {
public:
    ServoControl(PwmController& servo, PIDController& servoPID, cv::Size imgSize, int foresee = 45, int servoMin = 1000000, int servoMax = 2000000);
    ~ServoControl();
    int foresee = 45; // 预见距离（行数）
    void servoControl(std::vector<int> mLine);
    double getError(std::vector<int> mLine);
private:
    PwmController& servo;
    PIDController& servoPID;
    double error;
    cv::Size imgSize;
    int servoMin = 1000000; // 舵机最小占空比
    int servoMax = 2000000; // 舵机最大占空比
};

