#pragma once

#include <opencv2/core.hpp>
#include <iostream>

class ImgCorrect
{
private:
    std::string configPath;
    cv::Mat cameraMatrix, distCoeffs;
    cv::Mat correctMap1, correctMap2;//畸变映射表
 
public:
    ImgCorrect();
    ImgCorrect(std::string ConfigPath);
    ~ImgCorrect(void);
    int imgCorrectInit(cv::Size imgSize);
    int getCorrectConfig();
    int getCorrectMap(cv::Size frameSize);
    int imgcorrect(cv::Mat& frame, cv::Rect roi = cv::Rect(0, 10, 320, 220));
};