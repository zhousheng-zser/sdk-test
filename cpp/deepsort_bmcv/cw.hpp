#pragma once
//
// Copyright (C) 2022 Sophgo Technologies Inc.    All rights reserved.
//
// SOPHON-DEMO is licensed under the 2-Clause BSD License except for the
// third-party components.
//
//===----------------------------------------------------------------------===//
#include "deepsort.h"
#include "draw_utils.hpp"
#include "ff_decode.hpp"
#include "json.hpp"
#include "yolov5.hpp"

#include <fstream>
#include <regex>
#include <sstream>
#include <unordered_map>
#include "light.hpp"
#include <dirent.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <queue>
#include <thread>
#define USE_OPENCV_DRAW_BOX 1
using json = nlohmann::json;
using namespace std;
int cnt = 0; // for debug

struct FrameData {
    int id;
    std::vector<bm_image> batch_img;
};


// 循环队列
template <typename T>
class CircularQueue {
public:
    CircularQueue(size_t capacity) : capacity_(capacity) {}

    void push(const T& item) {
        std::unique_lock<std::mutex> lock(mutex_);
        // 队列满时阻塞
        cv_full_.wait(lock, [this] { return queue_.size() < capacity_; });
        queue_.push(item);
        cv_empty_.notify_one();
    }

    void push(T& item) {
        std::unique_lock<std::mutex> lock(mutex_);
        // std::cout<<"push\n";
        // 队列满时阻塞
        cv_full_.wait(lock, [this] { return queue_.size() < capacity_; });
        queue_.push(item);
        cv_empty_.notify_one();
    }

    void push(T&& item) {
        std::unique_lock<std::mutex> lock(mutex_);
        // std::cout<<"push2\n";
        cv_full_.wait(lock, [this] { return queue_.size() < capacity_; });
        queue_.push(std::move(item));
        cv_empty_.notify_one();
    }

    T pop() {
        std::unique_lock<std::mutex> lock(mutex_);
        // 队列空时阻塞

        cv_empty_.wait(lock, [this] { return !queue_.empty(); });
        // std::cout<<"阻塞\n";
        T item = queue_.front();
        queue_.pop();
        cv_full_.notify_one();
        return item;
    }

    size_t size() {
        std::unique_lock<std::mutex> lock(mutex_);
        return queue_.size();
    }


private:
    std::queue<T> queue_;
    std::mutex mutex_;
    std::condition_variable cv_empty_;
    std::condition_variable cv_full_;
    size_t capacity_;
};


void decodingThread(VideoDecFFM& decoder, bm_handle_t& h, CircularQueue<FrameData>& queue,

    int frame_interval = 1) {

    std::atomic<int> id(0);
    using namespace std::chrono;
    // 总计时变量
    auto total_start                = high_resolution_clock::now();
    long long total_decode_duration = 0;
    int origin_index                = -1;
    while (true) {
        bm_image* img = decoder.grab();
        origin_index++;

        if (!img) {
            std::cout << "img error" << std::endl;
            break;
        }

        // std::cout<<"or: "<<origin_index<<"n";
        if ((origin_index % frame_interval)) {
            delete img;
            img = nullptr;
            continue;
        }
        //

        FrameData frame_data;
        frame_data.id = id.fetch_add(1, std::memory_order_relaxed);
        // frame_data.id = origin_index;

        frame_data.batch_img.push_back(*img);
        queue.push(frame_data);

        // std::vector<bm_image> batch_imgs;
        // batch_imgs.push_back(*img);
        // queue.push(batch_imgs);
        // // std::this_thread::sleep_for(std::chrono::milliseconds(20));
        delete img;
        img = nullptr;
    }

    auto total_end = high_resolution_clock::now();
    // 计算单帧耗时（微秒）
    total_decode_duration = duration_cast<microseconds>(total_end - total_start).count();
    std::cout << "Frame "
              << " decode time: --------  " << total_decode_duration / 1000.0 << "ms" << std::endl;
}

void printBox(YoloV5Box box) {
    std::cout << "x: " << box.x << "; y: " << box.y << "; width: " << box.width << "; height: " << box.height
              << "; score: " << box.score << "; class_id: " << box.class_id << std::endl;
}

void deep_sort_yaml_parse(const std::string& config_path, deepsort_params& params) {
    std::ifstream file(config_path);
    if (!file.is_open()) {
        std::cerr << "Failed to open config file: " << config_path << std::endl;
    }

    std::string line;
    while (std::getline(file, line)) {
        if (line.empty() || line[0] == '#') {
            continue;
        }
        std::stringstream ss(line);
        std::string key, value;
        std::getline(ss, key, ':');
        std::getline(ss, value);
        key = key.substr(key.find_first_not_of(" \t\r\n"));
        value.erase(value.find_last_not_of(" \t\r\n") + 1);
        if (key == "CONF_THRE") {
            std::istringstream iss(value);
            iss >> params.conf_thresh;
        } else if (key == "NMS_THRE") {
            std::istringstream iss(value);
            iss >> params.nms_thresh;
        } else if (key == "MAX_DIST") {
            std::istringstream iss(value);
            iss >> params.max_dist;
        } else if (key == "MIN_CONFIDENCE") {
            std::istringstream iss(value);
            iss >> params.min_confidence;
        } else if (key == "MAX_IOU_DISTANCE") {
            std::istringstream iss(value);
            iss >> params.max_iou_distance;
        } else if (key == "MAX_AGE") {
            std::istringstream iss(value);
            iss >> params.max_age;
        } else if (key == "N_INIT") {
            std::istringstream iss(value);
            iss >> params.n_init;
        } else if (key == "NN_BUDGET") {
            std::istringstream iss(value);
            iss >> params.nn_budget;
        }
    }
}

vector<string> stringSplit(const string& str, char delim) {
    string s;
    s.append(1, delim);
    regex reg(s);
    vector<string> elems(sregex_token_iterator(str.begin(), str.end(), reg, -1), sregex_token_iterator());
    return elems;
}
bool check_path(string file_path, vector<string> correct_postfixes) {
    auto index     = file_path.rfind('.');
    string postfix = file_path.substr(index + 1);
    if (find(correct_postfixes.begin(), correct_postfixes.end(), postfix) != correct_postfixes.end()) {
        return true;
    } else {
        cout << "skipping path: " << file_path << ", please check your dataset!" << endl;
        return false;
    }
};
void getAllFiles(string path, vector<string>& files, vector<string> correct_postfixes) {
    DIR* dir;
    struct dirent* ptr;
    if ((dir = opendir(path.c_str())) == NULL) {
        perror("Open dri error...");
        exit(1);
    }
    while ((ptr = readdir(dir)) != NULL) {
        if (strcmp(ptr->d_name, ".") == 0 || strcmp(ptr->d_name, "..") == 0)
            continue;
        else if (ptr->d_type == 8 && check_path(path + "/" + ptr->d_name, correct_postfixes)) // file
            files.push_back(path + "/" + ptr->d_name);
        else if (ptr->d_type == 10) // link file
            continue;
        else if (ptr->d_type == 4) {
            // files.push_back(ptr->d_name);//dir
            getAllFiles(path + "/" + ptr->d_name, files, correct_postfixes);
        }
    }
    closedir(dir);
}



void cwdeepsort(const std::string& bmodel_detector_dir, const std::string& bmodel_extractor_dir,
    const std::string& classnames_dir, const std::string& config_dir, const std::string& input_dir,
    const std::vector<cv::Point>& traffic_light_box,std::vector<std::vector<merge_TrackBox>> &internal_track_data, int frame_interval=5) {
    int ret;
    string bmodel_detector  = bmodel_detector_dir;
    string bmodel_extractor = bmodel_extractor_dir;
    string input            = input_dir;
    string classnames       = classnames_dir;
    string config           = config_dir;
    int dev_id              = 0;
    bool is_red_light       = false;
    int zser                = -1; //临时的
    bool  inner_red_light = false;
    deepsort_params params;
    deep_sort_yaml_parse(config, params);

    // check params
    struct stat info;
    if (stat(bmodel_detector.c_str(), &info) != 0) {
        cout << "Cannot find valid detector model file." << endl;
        exit(1);
    }
    if (stat(bmodel_extractor.c_str(), &info) != 0) {
        cout << "Cannot find valid extractor model file." << endl;
        exit(1);
    }
    if (stat(classnames.c_str(), &info) != 0) {
        cout << "Cannot find classnames path." << endl;
        exit(1);
    }
    if (stat(config.c_str(), &info) != 0) {
        cout << "Cannot find config path." << endl;
        exit(1);
    }

    // creat handle
    BMNNHandlePtr handle = make_shared<BMNNHandle>(dev_id);
    cout << "set device id: " << dev_id << endl;
    bm_handle_t h = handle->handle();

    // load bmodel
    shared_ptr<BMNNContext> bm_ctx_detector  = make_shared<BMNNContext>(handle, bmodel_detector.c_str());
    shared_ptr<BMNNContext> bm_ctx_extractor = make_shared<BMNNContext>(handle, bmodel_extractor.c_str());

    // initialize net
    YoloV5 yolov5(bm_ctx_detector);
    yolov5.Init(params.conf_thresh, params.nms_thresh, classnames);
    DeepSort deepsort(bm_ctx_extractor, params);
    // profiling
    TimeStamp deepsort_ts;
    TimeStamp* ts = &deepsort_ts;
    yolov5.enableProfile(&deepsort_ts);
    deepsort.enableProfile(&deepsort_ts);
    int crop_total = 0;
    // get batch_size
    int batch_size = yolov5.batch_size();

    // creat save path
    if (access("results", 0) != F_OK)
        mkdir("results", S_IRWXU);
    if (access("results/images", 0) != F_OK)
        mkdir("results/images", S_IRWXU);
    if (access("results/video", 0) != F_OK)
        mkdir("results/video", S_IRWXU);
    if (access("results/mot_eval", 0) != F_OK)
        mkdir("results/mot_eval", S_IRWXU);

    // initialize data buffer.
    vector<bm_image> batch_imgs;
    vector<YoloV5BoxVec> yolov5_boxes;
    vector<YoloV5BoxVec> yolov5_boxessort;
    int id = -1;

    // TODO: merge image folder and video code
    //  test images
    vector<string> image_paths;
    VideoDecFFM decoder;
    string save_image_path;
    string save_result_path = "results/mot_eval/";
    ofstream mot_saver;
    auto stringBuffer                 = stringSplit(input, '/');
    auto bmodel_extractor_name_buffer = stringSplit(bmodel_extractor, '/');
    auto bmodel_extractor_name        = bmodel_extractor_name_buffer[bmodel_extractor_name_buffer.size() - 1];
    if (stat(input.c_str(), &info) != 0) {
        cout << "Cannot find input path." << endl;
        exit(1);
    }
    if (info.st_mode & S_IFDIR) {
        vector<string> correct_postfixes = {"jpg", "png"};
        getAllFiles(input, image_paths, correct_postfixes);
        sort(image_paths.begin(), image_paths.end());
        save_image_path = "results/images/";
        if (stringBuffer[stringBuffer.size() - 1] == "img1")
            save_result_path += stringBuffer[stringBuffer.size() - 2] + "_" + bmodel_extractor_name + ".txt";
        else
            save_result_path += stringBuffer[stringBuffer.size() - 1] + "_" + bmodel_extractor_name + ".txt";
    } else {
        decoder.openDec(&h, input.c_str());
        save_image_path = "results/video/";
        save_result_path += stringBuffer[stringBuffer.size() - 1] + "_" + bmodel_extractor_name + ".txt";
    }

    mot_saver.open(save_result_path, ios::out);
    bool end_flag = false;
    int ind       = 0;
    while (!end_flag) {
        ts->save("decode time");
        if (info.st_mode & S_IFDIR) {
            if (ind >= image_paths.size()) {
                end_flag = true;
                break;
            }
            bm_image img;
            picDec(h, image_paths[ind].c_str(), img);
            end_flag = (ind == (image_paths.size() - 1));
            batch_imgs.push_back(img);
        } else {
            bm_image* img;
            img = decoder.grab();
            zser++;

            if( (zser%frame_interval))
            {
                delete img;
                img =nullptr;
                continue;
            }


            if (!img) {
                end_flag = true;
            } else {
                batch_imgs.push_back(*img);
                delete img;
                img = nullptr;
            }
        }
        ind++;
        ts->save("decode time");
        if ((batch_imgs.size() == batch_size || end_flag) && !batch_imgs.empty()) {
            ts->save("yolov5 time");
            CV_Assert(0 == yolov5.Detect(batch_imgs, yolov5_boxes));
            ts->save("yolov5 time");
            for (int i = 0; i < batch_imgs.size(); i++) {
                id++;
                crop_total += yolov5_boxes[i].size();
                YoloV5BoxVec temp;
                for (auto& box : yolov5_boxes[i]) {

                    if (box.class_id < 3) {
                        temp.push_back(box);
                    }
                }
                yolov5_boxessort.push_back(temp);
                vector<TrackBox> track_boxes;
                deepsort.sort(batch_imgs[i], yolov5_boxessort[i], track_boxes, id);
               
                if(!(id%5) )
                {  
                    cv::Mat frame_to_detect_red_light;
                    cv::bmcv::toMAT(&batch_imgs[0], frame_to_detect_red_light);
                    cv::Point topLeft     = traffic_light_box[0];
                    cv::Point bottomRight = traffic_light_box[1];
                    cv::Rect roi(topLeft, bottomRight);
                    cv::Mat light_rect = frame_to_detect_red_light(roi);
                    inner_red_light = classifyImage(light_rect);
                    
                }
                is_red_light = inner_red_light;
                // cout << id << ", detect_nums: " << yolov5_boxessort[i].size() << "; track_nums: " <<
                // track_boxes.size()
                //      << endl;
                ts->save("encode time");
                std::vector<merge_TrackBox> merge_TrackBoxtemps;
                for (auto bbox : track_boxes) {
                    merge_TrackBox merge_TrackBoxtemp(bbox.x, bbox.y, bbox.width, bbox.height, bbox.score,
                        bbox.class_id, bbox.track_id, id, is_red_light);

                    merge_TrackBoxtemps.push_back(merge_TrackBoxtemp);
                }

                {
                    // 加锁
                    std::mutex cw_zs_mutex_;
                    std::unique_lock<std::mutex> lock(cw_zs_mutex_);
                    internal_track_data.push_back(merge_TrackBoxtemps);
                }


// for (auto bbox : track_boxes) {
//     string save_str = cv::format("%d,%d,%f,%f,%f,%f,1,-1,-1,-1\n", id, bbox.track_id, bbox.x, bbox.y,
//                                  bbox.width, bbox.height);
//     mot_saver << save_str;
// }
#if USE_OPENCV_DRAW_BOX
                // cv::Mat frame_to_draw;
                // cv::bmcv::toMAT(&batch_imgs[i], frame_to_draw);
                // for (auto bbox : track_boxes) {
                //     draw_opencv(bbox.track_id, bbox.class_id, bbox.score, bbox.x, bbox.y, bbox.x + bbox.width,
                //         bbox.y + bbox.height, frame_to_draw);
                // }
                // string cv_img_file = save_image_path + to_string(id) + "cv.jpg";
                // cv::imwrite(cv_img_file, frame_to_draw);
                // bm_image frame_drawed;
                // cv::bmcv::toBMI(frame_to_draw, &frame_drawed);
                // if (frame_drawed.image_format != FORMAT_YUV420P) {
                //     bm_image frame;
                //     bm_image_create(
                //         h, frame_drawed.height, frame_drawed.width, FORMAT_YUV420P, frame_drawed.data_type, &frame);
                //     bmcv_image_storage_convert(h, 1, &frame_drawed, &frame);
                //     bm_image_destroy(frame_drawed);
                //     frame_drawed = frame;
                // }
                // string img_file = save_image_path + to_string(id) + ".jpg";
                // void* jpeg_data = NULL;
                // size_t out_size = 0;
                // int ret         = bmcv_image_jpeg_enc(h, 1, &frame_drawed, &jpeg_data, &out_size);
                // bm_image_destroy(frame_drawed);
#else
                for (auto bbox : track_boxes[i]) {
                    draw_bmcv(h, bbox.track_id, bbox.class_id, bbox.score, bbox.x, bbox.y, bbox.width, bbox.height,
                        batch_imgs[i], true);
                }
                if (batch_imgs[i].image_format != 0) {
                    bm_image frame;
                    bm_image_create(
                        h, batch_imgs[i].height, batch_imgs[i].width, FORMAT_YUV420P, batch_imgs[i].data_type, &frame);
                    bmcv_image_storage_convert(h, 1, &batch_imgs[i], &frame);
                    bm_image_destroy(batch_imgs[i]);
                    batch_imgs[i] = frame;
                }
                string img_file = save_image_path + to_string(id) + ".jpg";
                void* jpeg_data = NULL;
                size_t out_size = 0;
                int ret         = bmcv_image_jpeg_enc(h, 1, &batch_imgs[i], &jpeg_data, &out_size);
#endif
                // string img_file = "results/images/" + to_string(id) + ".jpg";
                // if (ret == BM_SUCCESS) {
                    // FILE* fp = fopen(img_file.c_str(), "wb");
                    // fwrite(jpeg_data, out_size, 1, fp);
                    // fclose(fp);
                // }
                // free(jpeg_data);
                ts->save("encode time");
                bm_image_destroy(batch_imgs[i]);
            }
            batch_imgs.clear();
            yolov5_boxes.clear();
            yolov5_boxessort.clear();
        }
    }
    // print speed
    time_stamp_t base_time = time_point_cast<microseconds>(steady_clock::now());
    deepsort_ts.calbr_basetime(base_time);
    deepsort_ts.build_timeline("DeepSORT test");
    deepsort_ts.show_summary("DeepSORT test");
    deepsort_ts.clear();
    mot_saver.close();
    float avg_crops_per_batch = (float) crop_total / id / batch_size;
    cout << "avg_crops_per_batch: " << avg_crops_per_batch << endl;
    // return 0;
}


// int main()
//{
//     cwdeepsort(
//         std::string("/home/linaro/cw/yolov5n_1684x_f16.bmodel"),
//         std::string("/home/linaro/cw/osnet256128_1688_f16.bmodel"),
//         std::string("/home/linaro/cw/sophon-demo_v0.2.5_c7c94bb_20241019/sample/YOLOv5/cpp/yolov5_bmcv/coco.names"),
//         std::string("/home/linaro/cw/sophon-demo_v0.2.5_c7c94bb_20241019/sample/DeepSORT/cpp/deepsort_bmcv/deep_sort.yaml"),
//         std::string("/home/linaro/cw/test.mp4")
//     );
//     return 0;
// }