#include "element.hpp"
#include <opencv2/opencv.hpp>

/**
 * 两级轮廓分析：
 * 1. 找“圆形轮廓”（圆度筛选）
 * 2. 在圆形ROI内部再次找黑色连通轮廓
 *
 * @param img                输入图像 
 * @param min_area           外轮廓最小面积
 * @param circularity_thresh 圆度阈值 (0~1)
 * @param inner_min_area     内部黑色轮廓最小面积
 */
bool Element::find_circle_and_inner_contours(
    cv::Mat& img,
    double min_area,
    double circularity_thresh,
    int inner_min_area)
{
    std::vector<CircleResult> results;

    cv::Mat hsvImg, mask;
    cv::cvtColor(img, hsvImg, cv::COLOR_BGR2HSV);
    //  自己调整阈值
    inRange(hsvImg, cv::Scalar(0, 0, 90), cv::Scalar(179, 160, 255), mask);
    // 根据选取的阈值决定要不要取反
    // cv::bitwise_not(mask, mask);

    // =========================
    // Step 1: 找外轮廓（RETR_EXTERNAL 只取最外层）
    // =========================
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    for (const auto& cnt : contours)
    {
        double area = cv::contourArea(cnt);
        if (area < min_area)
            continue;

        double perimeter = cv::arcLength(cnt, true);
        if (perimeter < 1e-6)
            continue;

        double circularity = 4.0 * CV_PI * area / (perimeter * perimeter);
        if (circularity < circularity_thresh)
            continue;

        // =========================
        // Step 2: 生成仅包含当前轮廓的 ROI mask
        // =========================
        cv::Mat mask1 = cv::Mat::zeros(mask.size(), CV_8UC1);
        cv::drawContours(mask1, std::vector<std::vector<cv::Point>>{cnt}, -1, cv::Scalar(255), cv::FILLED);

        // 提取 ROI 区域的原图（圆形内部）
        cv::Mat roi;
        cv::bitwise_and(mask, mask, roi, mask1);

        // =========================
        // Step 3: 在 ROI 内找“黑色轮廓”
        // =========================
        // 取反：圆形内部的黑色孔洞变成白色
        cv::Mat roi_inv;
        cv::bitwise_not(roi, roi_inv, mask1);

        // 现在 roi_inv 中的白色区域就是原图中圆形内部的黑色孔洞
        std::vector<std::vector<cv::Point>> inner_contours;
        cv::findContours(roi_inv, inner_contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        CircleResult circle_result;
        circle_result.area = area;
        circle_result.circularity = circularity;

        for (const auto& icnt : inner_contours)
        {
            double iarea = cv::contourArea(icnt);
            if (iarea < inner_min_area)
                continue;

            cv::Rect bbox = cv::boundingRect(icnt);
            circle_result.inner_contours.push_back({ bbox, iarea });
        }

        results.push_back(circle_result);
    }
    if (results.size() == 1) {
        std::cout << "直行标志" << std::endl;
        return true;
    } else {
        return false;
    }
}

bool Element::findRed(cv::Mat &img, 
                     double min_area, 
                     double max_area, 
                     double circularity_thresh)
{
    cv::Mat hsvImg, mask;
    cv::cvtColor(img, hsvImg, cv::COLOR_BGR2HSV);

    // 红色在HSV中首尾分离，需要两个区间合并
    cv::Mat mask1, mask2;
    inRange(hsvImg, cv::Scalar(0, 80, 30), cv::Scalar(15, 255, 255), mask1);     // 低红
    inRange(hsvImg, cv::Scalar(160, 80, 30), cv::Scalar(180, 255, 255), mask2);  // 高红
    cv::bitwise_or(mask1, mask2, mask);

    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    int contourCount = 0;
    std::vector<std::vector<cv::Point>> redCnt;
    for (auto &cnt : contours) {
        double area = cv::contourArea(cnt);
        if (area < min_area || area > max_area) continue; // 去噪声
        //std::cout << "Contour area: " << area << std::endl;

        double perimeter = cv::arcLength(cnt, true);
        if (perimeter < 1e-6)
            continue;

        double circularity = 4.0 * CV_PI * area / (perimeter * perimeter);
        if (circularity < circularity_thresh)
            continue;

        redCnt.push_back(cnt);
        contourCount++;
        std::cout<<contourCount<<std::endl;
    }
    if (contourCount >= 3){
        std::cout << "红灯" << std::endl;
        return true;
    }
    return false;
}

bool Element::findSidewalk(cv::Mat &frame,
                            double min_area)
{
    if (frame.empty()) return false;

    cv::Mat hsvImage;
    cvtColor(frame, hsvImage, cv::COLOR_BGR2HSV);



    // 定义白色的HSV范围（可能需要根据实际情况调整）
    cv::Scalar lowerWhite(0, 0, 210);
    cv::Scalar upperWhite(179, 25, 255);

    // 创建白色区域的掩膜
    cv::Mat whiteMask;
    inRange(hsvImage, lowerWhite, upperWhite, whiteMask);

    cv::Mat kernel = getStructuringElement(cv::MORPH_RECT, cv::Size(5, 5));
    morphologyEx(whiteMask, whiteMask, cv::MORPH_OPEN, kernel);
    morphologyEx(whiteMask, whiteMask, cv::MORPH_CLOSE, kernel);

    std::vector<std::vector<cv::Point>> contours;
    std::vector<cv::Vec4i> hierarchy;
    findContours(whiteMask, contours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    int whiteBlockCount = 0;

    for (size_t i = 0; i < contours.size(); i++) {
        double area = contourArea(contours[i]);
        if (area > min_area) {
            whiteBlockCount++;
        }
    }
    if (whiteBlockCount >= 5) {
        return true;
    }
    return false;
}

bool Element::findCross1(cv::Mat &frame, 
                         std::vector<int> &lLine, 
                         std::vector<int> &rLine)
{
    if (frame.empty()) return false;

    cv::Mat hsvImage;
    cvtColor(frame, hsvImage, cv::COLOR_BGR2HSV);

    // 定义黄色的HSV范围（可能需要根据实际情况调整）
    cv::Scalar lowerYellow(20, 26, 110);
    cv::Scalar upperYellow(80, 196, 255);
    // 创建黄色区域的掩膜
    cv::Mat yellowMask;
    inRange(hsvImage, lowerYellow, upperYellow, yellowMask);

    cv::Mat kernel = getStructuringElement(cv::MORPH_RECT, cv::Size(2, 2));
    morphologyEx(yellowMask, yellowMask, cv::MORPH_OPEN, kernel);
    morphologyEx(yellowMask, yellowMask, cv::MORPH_CLOSE, kernel);

    std::vector<std::vector<cv::Point>> contours;
    std::vector<cv::Vec4i> hierarchy;
    findContours(yellowMask, contours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    crossRect.clear();

    for (size_t i = 0; i < contours.size(); i++) {
        double area = contourArea(contours[i]);
        if (area < 10 || area > 200) { // 过滤掉过大或过小的轮廓
            continue;
        }
        
        cv::Rect rect = boundingRect(contours[i]);
        
        if (rect.area() > 250 || rect.area() < 15)
        {
            continue;
        }
    
        // std::cout << "Bounding rect: x=" << rect.x << ", y=" << rect.y
        // << ", width=" << rect.width << ", height=" << rect.height << std::endl;

        float ratio = (float)rect.width / rect.height;
        // std::cout << "Aspect ratio: " << ratio << std::endl;
        if (rect.x < lLine[rect.y] - 10 || rect.x + rect.width > rLine[rect.y] + 10) {
            continue;
        }

        if (ratio > 0.5 && ratio < 2.5) 
        { // 近似正方形
            // std::cout << "Contour area: " << area << std::endl;
            // std::cout << "rect.area(): " << rect.area() << std::endl;
            crossRect.push_back(rect);
        }
    }
    // std::cout << "*******************************************************" << std::endl;
    if (crossRect.size() >= 3) {
        return true;
    }
    return false;
}

void Element::crossDeal1(std::vector<int> &mLine, int foresee)
{
    std::vector<cv::Point2i> centers;

    for (const auto& rect : crossRect) {
        cv::Point2i c(rect.x + rect.width / 2,
                      rect.y + rect.height / 2);
        centers.push_back(c);
    }

    if (centers.size() < 3) return;

    double y_mean = 0.0;
    for (const auto& c : centers) {
        y_mean += c.y;
    }
    y_mean /= centers.size();

    double weighted_sum = 0.0;
    double weight_total = 0.0;

    for (const auto& c : centers)
    {
        double dy = std::abs(c.y - y_mean);

        double w = dy + 1e-3;

        weighted_sum += w * c.x;
        weight_total += w;
    }

    int center_x = 0;
    if (weight_total > 1e-6)
        center_x = static_cast<int>(weighted_sum / weight_total);
    else
        return;

    mLine[foresee] = center_x;
}

bool Element::findCross(cv::Mat &frame, 
                         std::vector<int> &lLine, 
                         std::vector<int> &rLine)
{
    static int crossFlag = 0;

    int IMAGECOL = frame.cols;
    int IMAGEROW = frame.rows;

    constexpr int WIDTH_THRESHOLD = 60;
    int LOST_LEFT = 20;
    int LOST_RIGHT = IMAGECOL - 20;

    std::vector<int> width;
    width.resize(IMAGEROW);
    for (int i = 0; i < IMAGEROW; i++)
    {
        width[i] = rLine[i] - lLine[i];
    }

    std::vector<double> lSlope;
    std::vector<double> rSlope;
    computeSlope(lLine, lSlope);
    computeSlope(rLine, rSlope);

    std::array<std::array<int, 2>, 1> leftRemoteFound;
    std::array<std::array<int, 2>, 1> rightRemoteFound;

    // ---------- Step1: 初筛 ----------
    if (crossFlag == 0)
    {
        auto it = std::find_if(width.begin() + 5,
                               width.begin() + IMAGEROW - 30,
                               [](int w) { return w > WIDTH_THRESHOLD;});

        if (it == width.begin() + IMAGEROW - 30)
        {
            return 0;
        }
    }

    // ---------- Step2: 找左上角 ----------
    int left_i = -1;

    for (int i =  10; i < IMAGEROW - 30; ++i)
    {
        bool slopeJump =
            (lSlope.at(i - 3) > 1.0 &&
             lSlope.at(i - 3) - lSlope.at(i + 2) > 0.8 &&
             lSlope.at(i - 2) - lSlope.at(i + 1) > 0.3);

        bool slopeZero =
            (lSlope.at(i + 2) == 0 && lSlope.at(i + 3) == 0) ||
            (lSlope.at(i + 3) <= 0 && lSlope.at(i + 4) <= 0);

        bool edgeJump =
            (lLine.at(i - 2) - lLine.at(i + 2) > 10 &&
             lLine.at(i - 1) - lLine.at(i + 2) > 8);

        if (!(slopeJump && slopeZero && edgeJump))
            continue;

        // 找边界丢失点
        int j = i - 2;
        for (; j < i + 10; ++j)
        {
            if (lLine.at(j) < LOST_LEFT && lLine.at(j + 1) < LOST_LEFT)
                break;
        }

        if (j == i + 10)
        {
            return 0;
        }

        if (width.at(j) <= WIDTH_THRESHOLD)
        {
            return 0;
        }

        // 找远端点
        for (int m = j; m > 10; --m)
        {
            if (lLine.at(m) > 20 &&
                lLine.at(m + 2) > 20 &&
                lLine.at(m + 4) > 20)
            {
                int leftpoint = std::min(m, i - 4);
                leftRemoteFound.at(0).at(0) = lLine.at(leftpoint);
                leftRemoteFound.at(0).at(1) = leftpoint;
                left_i = i;
                break;
            }
        }

        if (left_i != -1)
            break;

        return 0;
    }

    if (left_i == -1)
    {
        return 0;
    }

    // ---------- Step3: 找右上角 ----------
    int right_i = -1;

    for (int i =  10; i < IMAGEROW - 30; ++i)
    {
        bool slopeJump =
            (rSlope.at(i - 2) < -0.8 &&
             rSlope.at(i - 2) - rSlope.at(i + 2) < -0.8 &&
             rSlope.at(i - 2) - rSlope.at(i + 1) < -0.3);

        bool slopeZero =
            (rSlope.at(i + 1) >= 0 && rSlope.at(i + 2) >= 0) ||
            (rSlope.at(i + 3) >= 0 && rSlope.at(i + 4) >= 0);

        bool edgeJump =
            (rLine.at(i - 2) - rLine.at(i + 2) < -10 &&
             rLine.at(i - 1) - rLine.at(i + 2) < -8);

        if (!(slopeJump && slopeZero && edgeJump))
            continue;

        int j = i - 2;
        for (; j < i + 10; ++j)
        {
            if (rLine.at(j) > LOST_RIGHT &&
                rLine.at(j + 1) > LOST_RIGHT)
                break;
        }

        if (j == i + 10)
        {
            return 0;
        }

        if (width.at(j) <= WIDTH_THRESHOLD)
        {
            return 0;
        }

        rightRemoteFound.at(0).at(0) = rLine.at(i - 7);
        rightRemoteFound.at(0).at(1) = i - 4;
        right_i = i;
        break;
    }

    if (right_i == -1)
    {
        return 0;
    }

    // ---------- Step4: 输出 ----------
    InflexionNear = IMAGEROW - 10;
    InflexionFar = std::min(leftRemoteFound.at(0).at(1),
                           rightRemoteFound.at(0).at(1));

    crossFlag = 1;
    return 1;
}

void Element::crossDeal(std::vector<int> &mLine)
{
    if (InflexionNear <= InflexionFar)
        return;

    const int nearIdx = InflexionNear + 2;
    const int farIdx  = InflexionFar - 2;

    // 边界保护
    if (nearIdx >= mLine.size() || farIdx < 0)
        return;

    const double nearVal = mLine.at(nearIdx);
    const double farVal  = mLine.at(farIdx);

    const double denom = static_cast<double>(InflexionNear - InflexionFar + 4);

    for (int i = InflexionNear; i >= InflexionFar; --i)
    {
        double wNear = (i - InflexionFar + 2);
        double wFar  = (InflexionNear + 2 - i);

        mLine.at(i) = (nearVal * wNear + farVal * wFar) / denom;
    }
}

void Element::computeSlope(const std::vector<int>& line,
                  std::vector<double>& slope)
{
    int n = static_cast<int>(line.size());
    slope.resize(n);

    for (int i = n - 3; i > 3; --i)
    {
        slope.at(i) =
            (line.at(i - 2) + line.at(i - 1)
           - line.at(i + 1) - line.at(i + 2)) / 6.0;
    }

    slope.at(n - 2) =
        (line.at(n - 3) - line.at(n - 1)) / 2.0;

    slope.at(n - 1) = slope.at(n - 2);
}