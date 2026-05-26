#include <opencv2/opencv.hpp>

#include "imgProcess.hpp"
#include "frame_buffer.h"
#include "camera.h"

//修改为自己久久派上存储的内参路径,如果不需要校正，实例化的时候直接不传内参路径即可，默认不启用畸变校正
ImgProcess::ImgProcess(std::string ConfigPath, cv::Size imgSize): ImgCorrect(ConfigPath)
{
    last_time_ = std::chrono::steady_clock::now();
    frame_count_ = 0;

    if (ImgCorrect::imgCorrectInit(imgSize) != 0) {
        std::cerr << "Failed to initialize image correction." << std::endl;
        enableImgCorrect = false; // 禁用畸变校正
    } else {
        std::cout << "Image correction initialized successfully." << std::endl;
        enableImgCorrect = true; // 启用畸变校正
    }
}

ImgProcess::ImgProcess()
{
    last_time_ = std::chrono::steady_clock::now();
    frame_count_ = 0;
    enableImgCorrect = false; // 默认不启用畸变校正
}

ImgProcess::~ImgProcess()
{

}

void ImgProcess::imgGetRoiAndResize(cv::Mat &inputImg, cv::Mat &outputImg, cv::Size resizeSize, cv::Rect roi, cv::Rect imgCorrectRoi) 
{
    if (enableImgCorrect) {
        ImgCorrect::imgcorrect(inputImg, imgCorrectRoi);
        cv::resize(inputImg, outputImg, resizeSize);
    } else {
        // 自己选择是否使用roi区域裁切，默认直接缩放整个图像
        // cv::Mat roiImg = inputImg(roi);
        // cv::resize(roiImg, outputImg, resizeSize);
        cv::resize(inputImg, outputImg, resizeSize);
    }
}

void ImgProcess::fpsUpdate() 
{
    auto now = std::chrono::steady_clock::now();
    frame_count_++;
    auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_time_).count();

    if (duration_ms >= 1000) {
        double fps = frame_count_ / (duration_ms / 1000.0);
        std::cout << "curretFps: " << fps << " FPS" << std::endl;
        last_time_ = now;
        frame_count_ = 0;
    }
}

int ImgProcess::imgBinarize(cv::Mat &inputImg, cv::Mat &binarizeImg)
{
    cv::Mat hsvImg;
    cv::cvtColor(inputImg, hsvImg, cv::COLOR_BGR2HSV);

    std::vector<cv::Mat> hsvChannels;
    cv::split(hsvImg, hsvChannels);
    
    std::vector<cv::Mat> binarizeChannels(3);

    cv::threshold(hsvChannels[0], binarizeChannels[0], 0, 255, cv::THRESH_BINARY_INV | cv::THRESH_OTSU);
    cv::threshold(hsvChannels[1], binarizeChannels[1], 0, 255, cv::THRESH_BINARY_INV | cv::THRESH_OTSU);
    // cv::threshold(hsvChannels[2], binarizeChannels[2], 0, 255, cv::THRESH_BINARY_INV | cv::THRESH_OTSU);
    cv::bitwise_or(binarizeChannels[0], binarizeChannels[1], binarizeImg);

    return 0;
}

void ImgProcess::getBorder(cv::Mat &binarizeImg, 
                             std::vector<int> &lLine, 
                             std::vector<int> &rLine, 
                             std::vector<int> &mLine)
{
    // 确保输入为单通道 8 位图像
    CV_Assert(binarizeImg.type() == CV_8UC1);

    int h = binarizeImg.rows;
    int w = binarizeImg.cols;

    // 初始化输出数组
    lLine.assign(h, -1);
    rLine.assign(h, -1);
    mLine.resize(h);

    // 从底部向上扫描
    for (int i = h - 1; i >= 10; --i) {
        int max_start = -1;
        int max_end = -1;
        int max_len = 0;

        int current_start = -1;
        int current_len = 0;

        // 遍历当前行的所有像素
        for (int j = 0; j < w; ++j) {
            if (binarizeImg.at<uchar>(i, j) > 0) {
                if (current_len == 0) {
                    current_start = j;
                }
                ++current_len;

                // 遇到行尾或下一个像素为 0，则表示一个白段的结束
                if (j == w - 1 || binarizeImg.at<uchar>(i, j + 1) == 0) {
                    // 与上一行的线段进行位置约束，允许弯道时的横向偏移
                    const int tolerance = 8;
                    if (i == h - 1 ||
                        (lLine[i + 1] - tolerance <= j && rLine[i + 1] + tolerance >= current_start)) 
                    {
                        if (current_len >= max_len) {
                            max_len = current_len;
                            max_start = current_start;
                            max_end = j;
                        }
                    }
                    current_len = 0; // 重置当前段
                }
            } else {
                current_len = 0; // 遇到黑色像素则终止当前段
            }
        }

        // 如果找到了至少一个白段，记录边界
        if (max_len > 0) {
            lLine[i] = max_start;
            rLine[i] = max_end;
        }
    }

    // 生成中线（从底部向上填充）
    for (int i = h - 1; i >= 0; --i) {
        if (lLine[i] != -1 && rLine[i] != -1) {
            mLine[i] = (lLine[i] + rLine[i]) / 2;
        } else {
            if (i < h - 1) {
                mLine[i] = mLine[i + 1]; // 继承下一行的中线
            } else {
                mLine[i] = w / 2;            // 图像最底部默认中线为中心
            }
        }
    }
}

void ImgProcess::getBorder1(cv::Mat &binarizeImg,
                              std::vector<int> &lLine,
                              std::vector<int> &rLine,
                              std::vector<int> &mLine)  
{
    const int rows = binarizeImg.rows;
    const int cols = binarizeImg.cols;

    lLine.resize(rows);
    rLine.resize(rows);
    mLine.resize(rows);

    // 从图像最底部开始，设定初始边界
    lLine[rows - 1] = 0;
    rLine[rows - 1] = cols - 1;

    int validRow = 0;  
    int i = 0;
    for (i = rows - 2; i >= 0; i--) {
        int left_prev = lLine[i + 1];
        int right_prev = rLine[i + 1];

        // ========== 左边界 ==========
        if (binarizeImg.at<uchar>(i, left_prev) < 127) {
            // 上一行边界点本身为黑，寻找右边最近的白块
            int j;
            for (j = left_prev + 1; j < cols - 2; j++) {
                if (binarizeImg.at<uchar>(i, j + 2) > 127 &&
                    binarizeImg.at<uchar>(i, j + 1) > 127 &&
                    binarizeImg.at<uchar>(i, j) > 127) {
                    lLine[i] = j;
                    break;
                }
            }
            if (j >= cols - 2)      // 没找到则给中间值
                lLine[i] = cols / 2;
        } else {
            // 上一行边界点为白，向左寻找最近的黑色区域边缘
            lLine[i] = 0;
            int j;
            for (j = left_prev - 1; j > 1; j--) {
                if (binarizeImg.at<uchar>(i, j - 2) < 127 &&
                    binarizeImg.at<uchar>(i, j - 1) < 127 &&
                    binarizeImg.at<uchar>(i, j) < 127) {
                    lLine[i] = j + 1;
                    break;
                }
            }
            if (j == 1) {
                for (; j >= 0; j--) {
                    if (binarizeImg.at<uchar>(i, j) < 127) {
                        lLine[i] = j + 1;
                        break;
                    }
                    lLine[i] = 0;
                }
            }
        }

        // ========== 右边界 ==========
        if (binarizeImg.at<uchar>(i, right_prev) > 127) {
            // 上一行边界点为白，向右寻找最近的黑色区域边缘
            rLine[i] = cols - 1;
            int j;
            for (j = right_prev + 1; j < cols - 2; j++) {
                if (binarizeImg.at<uchar>(i, j + 2) < 127 &&
                    binarizeImg.at<uchar>(i, j + 1) < 127 &&
                    binarizeImg.at<uchar>(i, j) < 127) {
                    rLine[i] = j;
                    break;
                }
            }
            if (j == cols - 2) {
                for (; j < cols; j++) {
                    if (binarizeImg.at<uchar>(i, j) < 127) {
                        rLine[i] = j - 1;
                        break;
                    }
                    rLine[i] = cols - 1;
                }
            }
        } else {
            // 上一行边界点为黑，向左寻找最近的白块
            int j;
            for (j = right_prev - 1; j > 1; j--) {
                if (binarizeImg.at<uchar>(i, j - 2) > 127 &&
                    binarizeImg.at<uchar>(i, j - 1) > 127 &&
                    binarizeImg.at<uchar>(i, j) > 127) {
                    rLine[i] = j;
                    break;
                }
            }
            if (j <= 1) {
                rLine[i] = cols / 2;
            }
        }

        // 如果左边界 ≥ 右边界，说明当前行无效，停止向上追溯
        if (lLine[i] >= rLine[i]) {
            validRow = i + 1;
            break;
        }
    }

    if (i <= 0) {
        validRow = 0;
    }

    // 计算中线：简单的左右边界平均值，无效行置 -1
    for (int k = 0; k < rows; ++k) {
        if (lLine[k] >= 0 && rLine[k] >= 0 && lLine[k] < rLine[k])
            mLine[k] = (lLine[k] + rLine[k]) / 2;
        else
            mLine[k] = -1;
    }

}

void ImgProcess::drawLine(cv::Mat &img, std::vector<int> &line, const cv::Scalar &color){
    // 确保图像是 3 通道彩色图，且行数匹配
    if (img.empty() || img.type() != CV_8UC3 || img.rows != (int)line.size())
        return;
    int h = img.rows;
    for (int i = h-1; i > 0; i--){
        cv::circle(img, cv::Point(line[i], i), 2, color, -1);
    }
}

void ImgProcess::showImg(cv::Mat &binarizedFrame, std::vector<int> &lLine, std::vector<int> &rLine, std::vector<int> &mLine)
{
    cv::Mat fbImage(getScreenHeight(), getScreenWidth(), CV_8UC3, cv::Scalar(0, 0, 0));

    // 将单通道的二值化图像转换为三通道的彩色图像
    cv::Mat coloredFrame;

    cv::cvtColor(binarizedFrame, coloredFrame, cv::COLOR_GRAY2BGR); // 转换为彩色图像

    drawLine(coloredFrame, lLine, cv::Scalar(0, 0, 255)); // 红色
    drawLine(coloredFrame, rLine, cv::Scalar(0, 255, 0)); // 绿色
    drawLine(coloredFrame, mLine, cv::Scalar(255, 0, 0)); // 蓝色

    cv::Mat resizedFrame;
    // 缩放视频到新尺寸
    cv::resize(coloredFrame, resizedFrame, cv::Size(getNewWidth(), getNewHeight()));

    // cv::resize(raw_frame, resizedFrame, cv::Size(getNewWidth(), getNewHeight()));//原始图像
    
    // 将缩放后的图像居中放置在帧缓冲区图像中，填充黑色边框
    fbImage.setTo(cv::Scalar(0, 0, 0)); // 清空缓冲区（填充黑色）
    cv::Rect roi((getScreenWidth() - getNewWidth()) / 2, (getScreenHeight() - getNewHeight()) / 2, getNewWidth(), getNewHeight());
    resizedFrame.copyTo(fbImage(roi));

    // 将帧缓冲区图像转换为RGB565格式
    convertMatToRGB565(fbImage, getFrameBuffer(), getScreenWidth(), getScreenHeight());
}

// 16x16 Chinese character bitmaps (8 unique chars from "人行道前停车礼让")
// Each character: 16 rows x 2 bytes = 32 bytes
static const unsigned char chinese_font[8][32] = {
    // 人
    {0x00, 0x00, 0x01, 0x00, 0x01, 0x00, 0x01, 0x00, 0x01, 0x00, 0x01, 0x00, 0x01, 0x00, 0x01, 0x00, 0x02, 0x80, 0x02, 0x40, 0x04, 0x20, 0x08, 0x18, 0x10, 0x0c, 0x60, 0x04, 0x00, 0x00, 0x00, 0x00},
    // 行
    {0x00, 0x00, 0x0c, 0x10, 0x09, 0xf8, 0x10, 0x00, 0x24, 0x00, 0x04, 0x08, 0x0b, 0xfc, 0x18, 0x10, 0x28, 0x10, 0x48, 0x10, 0x08, 0x10, 0x08, 0x90, 0x08, 0x70, 0x08, 0x20, 0x00, 0x00, 0x00, 0x00},
    // 道
    {0x00, 0x00, 0x41, 0x08, 0x30, 0x90, 0x17, 0xfc, 0x00, 0x40, 0x01, 0xf8, 0x79, 0x08, 0x09, 0xf8, 0x09, 0x08, 0x09, 0xf8, 0x09, 0x08, 0x19, 0xf8, 0x64, 0x00, 0x43, 0xfc, 0x00, 0x00, 0x00, 0x00},
    // 前
    {0x00, 0x00, 0x04, 0x20, 0x02, 0x40, 0x3f, 0xfc, 0x00, 0x00, 0x1f, 0x08, 0x11, 0x48, 0x11, 0x48, 0x1f, 0x48, 0x11, 0x48, 0x1f, 0x48, 0x11, 0x48, 0x17, 0x38, 0x12, 0x10, 0x00, 0x00, 0x00, 0x00},
    // 停
    {0x00, 0x00, 0x08, 0x40, 0x0f, 0xfc, 0x08, 0x00, 0x11, 0xf0, 0x11, 0x10, 0x31, 0xf0, 0x50, 0x00, 0x17, 0xfc, 0x14, 0x04, 0x13, 0xf8, 0x10, 0x40, 0x11, 0xc0, 0x10, 0x80, 0x00, 0x00, 0x00, 0x00},
    // 车
    {0x00, 0x00, 0x02, 0x00, 0x02, 0x08, 0x7f, 0xfc, 0x04, 0x00, 0x04, 0x80, 0x08, 0x80, 0x1f, 0xf0, 0x00, 0x80, 0x00, 0x88, 0x7f, 0xfc, 0x00, 0x80, 0x00, 0x80, 0x00, 0x80, 0x00, 0x00, 0x00, 0x00},
    // 礼
    {0x00, 0x00, 0x20, 0x80, 0x10, 0x80, 0x10, 0x80, 0x7c, 0x80, 0x04, 0x80, 0x08, 0x80, 0x18, 0x80, 0x36, 0x80, 0x52, 0x80, 0x10, 0x88, 0x10, 0x88, 0x10, 0x8c, 0x10, 0x78, 0x00, 0x00, 0x00, 0x00},
    // 让
    {0x00, 0x00, 0x20, 0x40, 0x18, 0x40, 0x08, 0x40, 0x00, 0x40, 0x78, 0x48, 0x08, 0x7c, 0x08, 0x40, 0x08, 0x40, 0x08, 0x40, 0x0a, 0x40, 0x0c, 0x40, 0x18, 0x40, 0x07, 0xfc, 0x00, 0x00, 0x00, 0x00},
};

// Character index mapping: 人=0 行=1 道=2 前=3 停=4 车=5 礼=6 让=7
// "人行道前" = [0,1,2,3], "停车礼让行人" = [4,5,6,7,1,0]
static void drawChineseChar(uint16_t* fb, int x, int y, int charIndex, uint16_t color, int screenWidth, int screenHeight)
{
    if (charIndex < 0 || charIndex >= 8) return;
    const unsigned char* bitmap = chinese_font[charIndex];
    for (int row = 0; row < 16; row++) {
        unsigned char left  = bitmap[row * 2];
        unsigned char right = bitmap[row * 2 + 1];
        for (int col = 0; col < 16; col++) {
            int bit;
            if (col < 8)
                bit = (left >> (7 - col)) & 1;
            else
                bit = (right >> (15 - col)) & 1;
            if (bit) {
                int px = x + col;
                int py = y + row;
                if (px >= 0 && px < screenWidth && py >= 0 && py < screenHeight)
                    fb[py * screenWidth + px] = color;
            }
        }
    }
}

void ImgProcess::showCrosswalkText()
{
    int sw = getScreenWidth();
    int sh = getScreenHeight();
    uint16_t* fb = getFrameBuffer();

    // Fill black background
    memset(fb, 0, sw * sh * sizeof(uint16_t));

    const uint16_t white = 0xFFFF;

    // Line 1: "人行道前" (4 chars, 64px wide), centered at x=48, y=40
    const int line1_chars[] = {0, 1, 2, 3};
    int x1 = (sw - 4 * 16) / 2;  // (160 - 64) / 2 = 48
    int y1 = 40;
    for (int i = 0; i < 4; i++) {
        drawChineseChar(fb, x1 + i * 16, y1, line1_chars[i], white, sw, sh);
    }

    // Line 2: "停车礼让行人" (6 chars, 96px wide), centered at x=32, y=64
    const int line2_chars[] = {4, 5, 6, 7, 1, 0};
    int x2 = (sw - 6 * 16) / 2;  // (160 - 96) / 2 = 32
    int y2 = 64;
    for (int i = 0; i < 6; i++) {
        drawChineseChar(fb, x2 + i * 16, y2, line2_chars[i], white, sw, sh);
    }
}
