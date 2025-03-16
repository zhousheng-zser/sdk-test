#include "common.hpp"

 void video_test()
 {
     // 视频文件路径
     std::string videoPath = "/home/linaro/zser/door_hat.mp4";

     // 打开视频文件
     cv::VideoCapture cap(videoPath);
     if (!cap.isOpened()) {
         std::cerr << "Error: Could not open video file." << std::endl;
         return ;
     }

     // 获取视频的FPS
     double fps = cap.get(cv::CAP_PROP_FPS);
     std::cout << "FPS: " << fps << std::endl;

     // 获取视频的总帧数
     int totalFrames = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_COUNT));
     std::cout << "Total Frames: " << totalFrames << std::endl;

     // 计算视频的总长度（秒）
     double totalDuration = totalFrames / fps;
     std::cout << "Total Duration: " << totalDuration << " seconds" << std::endl;

     // 创建保存图片的目录
     std::string outputDir = "output_frames/";
     system(("mkdir -p " + outputDir).c_str());

     // 读取视频帧
     cv::Mat frame;
     int frameCount = 0;
     cap.set(cv::CAP_PROP_OUTPUT_SRC, 0.2);
     double out_sar = cap.get(cv::CAP_PROP_OUTPUT_SRC);
     std::cout << "CAP_PROP_OUTPUT_SAR: " << out_sar << "\n";
     while (cap.read(frame)) {
         //// 每隔5帧保存一张图片
         //if (frameCount % 5 == 0) {
         //    std::string outputPath = outputDir + "frame_" + std::to_string(frameCount) + ".jpg";
         //    cv::imwrite(outputPath, frame);
         //    //std::cout << "Saved frame " << frameCount << " to " << outputPath << std::endl;
         //}
         frameCount++;
     }

     std::cout << "frameCount: " << frameCount << "\n";
     // 释放视频捕获对象
     cap.release();

 }


int main(int argc, char** argv) {
    /* C++ 接口测试*/
    try {
        printf("hello world\n");
        auto begin = std::chrono::steady_clock::now();

        video_test();
        //std::string image_path = "/home/linaro/zser/tcg.jpg";
        //cv::Mat image = cv::imread(image_path, cv::IMREAD_COLOR);
        //// 检查图片是否成功加载
        //if (image.empty()) {
        //    std::cerr << "Error: Could not load image at " << image_path << std::endl;
        //        return -1;
        //    }

        //// 获取图片的长宽
        //int width = image.cols;
        //int height = image.rows;

        //// 打印长宽
        //std::cout << "Image Width: " << width << std::endl;
        //std::cout << "Image Height: " << height << std::endl;


        auto end      = std::chrono::steady_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::seconds>(end - begin).count();
        printf("[ ] : the test all cost time : %ld seconds\n", duration);
    } catch (const std::exception& ex) {
        printf("%s\n", ex.what());
    }
    std::getchar();
    return 0;
}