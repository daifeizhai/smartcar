#pragma once

#include <opencv2/core.hpp>

class Element
{
private:

public:
    // 内轮廓信息
    struct InnerResult {
        cv::Rect bbox;   // (x, y, w, h)
        double area;
    };

    // 一个圆形轮廓的结果
    struct CircleResult {
        double area;                 // 外轮廓面积
        double circularity;          // 圆度
        std::vector<InnerResult> inner_contours; // 内部的黑色轮廓
    };

    bool find_circle_and_inner_contours(
        cv::Mat& img,
        double min_area = 100.0,
        double circularity_thresh = 0.6,
        int inner_min_area = 20);

    bool findRed(
        cv::Mat &img, 
        double min_area = 100, 
        double max_area = 2000, 
        double circularity_thresh= 0.3);

    bool findSidewalk(
                    cv::Mat &frame,
                    double min_area = 20.0);    

    std::vector<cv::Rect> crossRect;

    bool findCross1(cv::Mat &frame, 
                            std::vector<int> &lLine, 
                            std::vector<int> &rLine);
    
    void crossDeal1(std::vector<int> &mLine, int foresee);

    void computeSlope(const std::vector<int>& line,
                  std::vector<double>& slope);

    int InflexionNear;
    int InflexionFar;

    bool findCross(cv::Mat &frame, 
                    std::vector<int> &lLine, 
                    std::vector<int> &rLine);

    void crossDeal(std::vector<int> &mLine);
};


