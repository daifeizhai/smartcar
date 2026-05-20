#include <opencv2/opencv.hpp>

#include "imgCorrect.hpp"

ImgCorrect::ImgCorrect(std::string ConfigPath)
{
    configPath = ConfigPath;
}
ImgCorrect::ImgCorrect()
{

}
ImgCorrect::~ImgCorrect(void)
{

}
int ImgCorrect::imgCorrectInit(cv::Size imgSize)
{
    if(getCorrectConfig() != 0) {
        return -1;
    }
    if(getCorrectMap(imgSize) != 0) {
        return -1;
    }
    return 0;
}

int ImgCorrect::getCorrectConfig()
{
    if (configPath.empty()) {
        std::cout << "未提供标定参数路径，跳过畸变校正！" << std::endl;
        return -1;
    }
    // ===== 读取标定参数 =====
    cv::FileStorage fs(configPath, cv::FileStorage::READ);
    fs["cameraMatrix"] >> cameraMatrix;
    fs["distCoeffs"] >> distCoeffs;
    fs.release();

    if (cameraMatrix.empty() || distCoeffs.empty()) {
        std::cout << "标定参数读取失败！" << std::endl;
        return -1;
    }

    // ===== 调整相机矩阵 =====
    // 这里由于图像分辨率是标定时的一半，所以需要调整相机矩阵中的焦距和主点坐标
    // 如果你的图像分辨率和标定时一致，可以不调整
    cameraMatrix.at<double>(0,0) *= 0.5; // fx
    cameraMatrix.at<double>(1,1) *= 0.5; // fy
    cameraMatrix.at<double>(0,2) *= 0.5; // cx
    cameraMatrix.at<double>(1,2) *= 0.5; // cy
    return 0;
}

int ImgCorrect::getCorrectMap(cv::Size frameSize)
{
    // ===== 优化相机矩阵 =====
    cv::Rect roi;
    double alpha = 0.6; 
    cv::Mat newCameraMatrix = cv::getOptimalNewCameraMatrix(
        cameraMatrix,
        distCoeffs,
        frameSize,
        alpha,
        frameSize,
        &roi
    );
    std::cout << roi << std::endl;
    // ===== 初始化映射（只做一次）=====
    cv::initUndistortRectifyMap(
        cameraMatrix,
        distCoeffs,
        cv::Mat(),
        newCameraMatrix,
        frameSize,
        CV_16SC2,
        correctMap1,
        correctMap2
    );
    if (correctMap1.empty() || correctMap2.empty()) {
        std::cout << "映射表未初始化！" << std::endl;
        return -1;
    }
    return 0;
}

int ImgCorrect::imgcorrect(cv::Mat& frame, cv::Rect roi)
{
    if (correctMap1.empty() || correctMap2.empty()) {
        std::cout << "映射表未初始化！" << std::endl;
        return -1;
    }
    cv::remap(frame, frame, correctMap1, correctMap2, cv::INTER_LINEAR);

    // 自己调整ROI
    // cv::Rect roi(0, 10, 320, 220);//根据优化相机矩阵计算得到的 ROI，裁剪掉畸变校正后图像的黑色边缘
    // 裁剪
    frame = frame(roi);
    return 0;
}
