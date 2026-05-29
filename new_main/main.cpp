#include <atomic>
#include <csignal>
#include <iostream>
#include <opencv2/opencv.hpp>

#include "Timer.h"
#include "camera.h"
#include "control.h"
#include "global.h"
#include "vl53l0x.h"
#include "wonderEcho.h"
#include "imgProcess.hpp"
#include "element.hpp"
#include "servoControl.hpp"
#include "PIDController.h"
#include "PwmController.h"

std::atomic<bool> running(true);
void signalHandler(int signal)
{
    running.store(false);
}

int main(void)
{
    std::signal(SIGINT, signalHandler);
    
    servo_mid = readDoubleFromFile(servo_mid_file);
    double dest_fps = readDoubleFromFile(destfps_file);
    int dest_frame_duration = CameraInit(0, dest_fps, 320, 240);
    cv::VideoCapture cap = getCameraCapture();
    std::cout << "camera_delay_ms: " << dest_frame_duration << std::endl;
    
    if (dest_frame_duration != -1) {
        wonderEchoInit();
        // vl53l0xInit();
        // std::cout << "Vl53l0x Service started!\n";

        ControlInit();
        std::cout << "Control Initialized!\n";

        target_speed = readDoubleFromFile(speed_file);
        servo_mid = readDoubleFromFile(servo_mid_file);

        mortor_kp = readDoubleFromFile(mortor_kp_file);
        mortor_ki = readDoubleFromFile(mortor_ki_file);
        mortor_kd = readDoubleFromFile(mortor_kd_file);

        kp = readDoubleFromFile(kp_file);
        ki = readDoubleFromFile(ki_file);
        kd = readDoubleFromFile(kd_file);

        int foresee = readDoubleFromFile(foresee_file);

        Timer MortorTimer(8, std::bind(controlMain));
        MortorTimer.start();
        std::cout << "Control Service started!\n";

        //如果需要图像校正，实例化ImgProcess的时候需要传入内参在久久派的路径以及原始图像尺寸，如下
        //ImgProcess imgProcess("/home/root/config/calibration.yaml", cv::Size(cap.get(cv::CAP_PROP_FRAME_WIDTH), cap.get(cv::CAP_PROP_FRAME_HEIGHT)));
        //默认不启用畸变校正
        ImgProcess imgProcess;
        Element element;
        PIDController& servoPID = getServoPID();
        PwmController& servo = getServo();
        cv::Size resizeSize = cv::Size(150, 100);
        ServoControl servoControl(servo, servoPID, resizeSize, foresee, 1000000, 2000000);
        cv::Mat img, rawImg, binarizeImg;
        std::vector<int> lLine, rLine, mLine;
        auto start_time = std::chrono::high_resolution_clock::now(); // 重置计时
        bool time_flag = false;
        auto red_stop_start = std::chrono::high_resolution_clock::now();
        bool red_stop_flag = false;
        // 主循环，直到用户输入 Ctrl+C
        while (running.load()) {
            // std::this_thread::sleep_for(std::chrono::milliseconds(500));
            bool frameDisplayed = false;
            cap >> rawImg;
            if (rawImg.empty()) {
                std::cerr << "frame is empty" << std::endl;
                continue;
            }

            imgProcess.imgGetRoiAndResize(rawImg, img, resizeSize);
            imgProcess.imgBinarize(img, binarizeImg);
            //两种不同的边界检测算法，自己使用对比一下效果后选择一个即可
            imgProcess.getBorder(binarizeImg, lLine, rLine, mLine);
            // imgProcess.getBorder1(binarizeImg, lLine, rLine, mLine);

            // // 自己选择是否打开
            // if (element.find_circle_and_inner_contours(img)) {
            //      std::cout << "Found a circle with inner contours." << std::endl;
            // }
            if(element.findRed(img)) {
                red_stop_start = std::chrono::high_resolution_clock::now();
                red_stop_flag = true;
                stopFlag = true;
                std::cout << "Found red." << std::endl;
            }
            else if(red_stop_flag) {
                auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(
                    std::chrono::high_resolution_clock::now() - red_stop_start).count();
                if (elapsed <= 0) {
                    stopFlag = true;
                } else {
                    red_stop_flag = false;
                }
            }
            else if(element.findSidewalk(img) && !time_flag) {
                wonderEchoSend(0xFF, 0x01);
                start_time = std::chrono::high_resolution_clock::now(); // 重置计时
                time_flag = true;
                std::cout << "Found sidewalk." << std::endl;
            }
            else if(element.findCross(img, lLine, rLine)) { // 十字需要自己根据车辆修改解决方案
                element.crossDeal(mLine);
                std::cout << "Detected crosswalk." << std::endl;
            }            
            else if(time_flag){
                auto now = std::chrono::high_resolution_clock::now();
                auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(now - start_time).count();

                if (elapsed < 3) {
                    printf("斑马线停车中 (%lds)\n", elapsed);
                    imgProcess.showCrosswalkText();
                    stopFlag = true;
                    frameDisplayed = true;
                }
                else if (elapsed >= 3 && elapsed <= 50) {
                    //printf("准备继续行驶 (%lds)\n", elapsed);
                    stopFlag = false;
                    // motorController[0]->updateduty(...); // 恢复行驶
                } 
                else { // elapsed > 50
                    printf("时间重置 (%lds)\n", elapsed);
                    time_flag = 0;
                }
            }
            else{
                stopFlag = false;
            }
            servoControl.servoControl(mLine);
            // std::cout << "stopFlag: " << stopFlag << std::endl;
            if (!frameDisplayed && readFlag(showImg_file)) {
                imgProcess.showImg(binarizeImg, lLine, rLine, mLine);
            }
            imgProcess.fpsUpdate();
        }
        std::cout << "Stopping!\n";
        stopFlag = true;
        std::this_thread::sleep_for(std::chrono::milliseconds(500));

        MortorTimer.stop();
        std::cout << "Control Timer stopped!\n";

        ControlExit();
        std::cout << "Control Service stopped!\n";

        cameraDeInit();
        std::cout << "Camera Service stopped!\n";

        // vl53l0xStop();
        // std::cout << "Vl53l0x Service stopped!\n";
    }
    return 0;
}