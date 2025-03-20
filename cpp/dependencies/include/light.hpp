#pragma once
#include <opencv2/opencv.hpp>
#include <algorithm>

enum class TrafficLightColor {
    RED,
    YELLOW,
    GREEN,
    UNIDENTIFIED
};

namespace Config {
    // const cv::Size STD_IMAGE_SIZE(600, 800);
    const cv::Size STD_IMAGE_SIZE(30, 40);
    const double SATURATION_LOWER_RATIO = 0.5;
    const cv::Scalar RED_LOWER(0, 100, 100);
    const cv::Scalar RED_UPPER(10, 255, 255);
    const cv::Scalar YELLOW_LOWER(20, 100, 100);
    const cv::Scalar YELLOW_UPPER(30, 255, 255);
    const cv::Scalar GREEN_LOWER(40, 50, 50);
    const cv::Scalar GREEN_UPPER(80, 255, 255);
    const int VALUE_LOWER = 50;
}

cv::Mat applyMask(const cv::Mat& image, int satLow, int valLow, const cv::Scalar& lower, const cv::Scalar& upper) {
    cv::Mat hsv;
    cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
    
    cv::Mat colorMask;
    cv::inRange(hsv, lower, upper, colorMask);
    
    cv::Scalar saturationLower(0, satLow, valLow);
    cv::Scalar saturationUpper(180, 255, 255);
    cv::Mat saturationMask;
    cv::inRange(hsv, saturationLower, saturationUpper, saturationMask);
    
    cv::Mat result;
    cv::bitwise_and(colorMask, saturationMask, result);
    
    return result;
}

int findNoneZero(const cv::Mat& mask) {
    return cv::countNonZero(mask);
}

double getAvgSaturation(const cv::Mat& image) {
    cv::Mat hsv;
    cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
    
    std::vector<cv::Mat> channels;
    cv::split(hsv, channels);
    cv::Mat saturation = channels[1];
    
    return cv::mean(saturation)[0];
}

TrafficLightColor trafficLightClassification(const cv::Mat& rgbImage) {
    double avgSaturation = getAvgSaturation(rgbImage);
    int satLow = static_cast<int>(avgSaturation * Config::SATURATION_LOWER_RATIO);
    int valLow = Config::VALUE_LOWER;
    
    cv::Mat redResult = applyMask(rgbImage, satLow, valLow, Config::RED_LOWER, Config::RED_UPPER);
    cv::Mat yellowResult = applyMask(rgbImage, satLow, valLow, Config::YELLOW_LOWER, Config::YELLOW_UPPER);
    cv::Mat greenResult = applyMask(rgbImage, satLow, valLow, Config::GREEN_LOWER, Config::GREEN_UPPER);
    
    int sumRed = findNoneZero(redResult);
    int sumYellow = findNoneZero(yellowResult);
    int sumGreen = findNoneZero(greenResult);
    
    int sumMax = std::max({sumRed, sumYellow, sumGreen});
    // std::cout<<sumRed<<std::endl;
    // std::cout<<sumYellow<<std::endl;
    // std::cout<<sumGreen<<std::endl;
    // std::cout<<sumMax<<std::endl;
    
    if (sumMax == 0) {
        return TrafficLightColor::UNIDENTIFIED;
    } else if (sumMax == sumRed) {
        return TrafficLightColor::RED;
    } else if (sumMax == sumYellow) {
        return TrafficLightColor::YELLOW;
    } else if (sumMax == sumGreen) {
        return TrafficLightColor::GREEN;
    }
    
    return TrafficLightColor::UNIDENTIFIED;
}

bool classifyImage(cv::Mat& image) {
    // 标准化图像尺寸
    cv::resize(image, image, Config::STD_IMAGE_SIZE, 0, 0, cv::INTER_AREA);
    
    TrafficLightColor result = trafficLightClassification(image);
    
    bool red_now;
    if(result == TrafficLightColor::GREEN || result ==TrafficLightColor::UNIDENTIFIED )
    {
        return false;
    }
    else
    {
        return true;
    }

    // switch (result) {
    //     case TrafficLightColor::RED:
    //     case TrafficLightColor::YELLOW:
    //         red_now = true;
    //         break;
    //     case TrafficLightColor::GREEN:
    //     case TrafficLightColor::UNIDENTIFIED:
    //     default:
    //         red_now = false;
    //         break;
    // }
    
    // return red_now;
}