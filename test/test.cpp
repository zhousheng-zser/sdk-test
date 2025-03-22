#include "common.hpp"

 //void video_test()
 //{
 //    // 视频文件路径
 //    std::string videoPath = "/home/linaro/zser/door_hat.mp4";

 //    // 打开视频文件
 //    cv::VideoCapture cap(videoPath);
 //    if (!cap.isOpened()) {
 //        std::cerr << "Error: Could not open video file." << std::endl;
 //        return ;
 //    }

 //    // 获取视频的FPS
 //    double fps = cap.get(cv::CAP_PROP_FPS);
 //    std::cout << "FPS: " << fps << std::endl;

 //    // 获取视频的总帧数
 //    int totalFrames = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_COUNT));
 //    std::cout << "Total Frames: " << totalFrames << std::endl;

 //    // 计算视频的总长度（秒）
 //    double totalDuration = totalFrames / fps;
 //    std::cout << "Total Duration: " << totalDuration << " seconds" << std::endl;

 //    // 创建保存图片的目录
 //    std::string outputDir = "output_frames/";
 //    system(("mkdir -p " + outputDir).c_str());

 //    // 读取视频帧
 //    cv::Mat frame;
 //    int frameCount = 0;
 //    cap.set(cv::CAP_PROP_OUTPUT_SRC, 0.2);
 //    double out_sar = cap.get(cv::CAP_PROP_OUTPUT_SRC);
 //    std::cout << "CAP_PROP_OUTPUT_SAR: " << out_sar << "\n";
 //    while (cap.read(frame)) {
 //        //// 每隔5帧保存一张图片
 //        //if (frameCount % 5 == 0) {
 //        //    std::string outputPath = outputDir + "frame_" + std::to_string(frameCount) + ".jpg";
 //        //    cv::imwrite(outputPath, frame);
 //        //    //std::cout << "Saved frame " << frameCount << " to " << outputPath << std::endl;
 //        //}
 //        frameCount++;
 //    }

 //    std::cout << "frameCount: " << frameCount << "\n";
 //    // 释放视频捕获对象
 //    cap.release();

 //}


int main(int argc, char** argv) {
    /* C++ 接口测试*/
    try {
        printf("hello world\n");
        auto begin = std::chrono::steady_clock::now();

        //video_test();
         std::string video_path = "/home/linaro/cw/crossing.mp4";
        std::vector<cv::Point> list_pts_blue = {cv::Point(960 * 0.023958, 540 * 0.3074074),
            cv::Point(960 * 0.5895833, 540 * 0.3074074), cv::Point(960* 0.589583, 540 * 0.5759259),
            cv::Point(960 * 0.0239583, 540 * 0.5759259)};
        bool display_tracks =false;
         std::string position_ns = "north";
        bool draw_box=false;
         std::vector<cv::Point> park_box;
        std::vector<cv::Point> traffic_light_box = {cv::Point(464, 128), cv::Point(480, 160)};
         std::vector<std::string> algorithm_list = {std::string("garbage")};
        
         std::unique_ptr<video_detect_api> ptr = std::make_unique<video_detect_api>();
        auto temp =  ptr->inference(video_path, list_pts_blue, display_tracks, position_ns, draw_box, park_box, traffic_light_box,
             algorithm_list);
        for (auto& val : temp.problem_car)
        {
            std::cout << val.x << " " << val.y << " " << val.width << " " << val.height << " " << val.index
                      << "--problem_car\n"; 
        }
        //cv::Mat image = cv::imread("./crossing_null.jpg");
        for (auto& val : temp.problem_cross) {
        //    cv::rectangle(image, cv::Point(val.x, val.y), cv::Point(val.x + val.width, val.y + val.height),
        //        cv::Scalar(0, 255, 0), 2);
            std::cout << val.x << " " << val.y << " " << val.width << " " << val.height << " " << val.index << "--problem_cross\n"; 
        }
        //cv::imwrite("123.jpg", image);
        auto end      = std::chrono::steady_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::seconds>(end - begin).count();
        printf("[ ] : the test all cost time : %ld seconds\n", duration);
    } catch (const std::exception& ex) {
        printf("%s\n", ex.what());
    }
    std::getchar();
    return 0;
}