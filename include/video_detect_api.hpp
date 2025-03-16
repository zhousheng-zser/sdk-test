#pragma once
#include "compat.hpp"
#include "info_results.hpp"
#include <opencv2/opencv.hpp>


class API(API) video_detect_api {
public:
    video_detect_api();
    ~video_detect_api();
    video_detect_api(video_detect_api&&) noexcept;
    video_detect_api& operator=(video_detect_api&&) noexcept;


    info_results inference(const std::string& video_path, const std::vector<cv::Point>& list_pts_blue,
        bool display_tracks, const std::string& position_ns, bool draw_box, const std::vector<cv::Point>& park_box,
        const std::vector<cv::Point>& traffic_light_box, const std::vector<std::string>& algorithm_list);

private:
    class impl;
    std::unique_ptr<impl> impl_;
};