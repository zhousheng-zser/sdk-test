
#include "video_detect_api.hpp"

#include "thread_pool.hpp"
#include "cw.hpp"

#include <chrono>
#include <filesystem>
#include <iostream>
#include <map>
#include <unordered_map>
#include <algorithm>


//thread_pool* pool = nullptr;
video_detect_api::video_detect_api() : impl_{std::make_unique<impl>()} {}
video_detect_api::~video_detect_api() {}
video_detect_api::video_detect_api(video_detect_api&&) noexcept            = default;
video_detect_api& video_detect_api::operator=(video_detect_api&&) noexcept = default;
class video_detect_api::impl {
public:
    impl() {
        ///
    }
    ~impl() {}

    //// 删除文件夹中的所有文件
    //void delete_files_in_folder(const std::string& folder_path) {
    //    if (!fs::exists(folder_path)) {
    //        std::cerr << "文件夹 " << folder_path << " 不存在。" << std::endl;
    //        return;
    //    }
    //    for (const auto& entry : fs::directory_iterator(folder_path)) {
    //        fs::remove_all(entry.path());
    //    }
    //}
    // 创建多边形掩码
    cv::Mat create_polygon_mask(const cv::Size& shape, const std::vector<cv::Point>& polygon) 
    {
        cv::Mat mask = cv::Mat::zeros(shape, CV_8UC1);
        cv::fillPoly(mask, std::vector<std::vector<cv::Point>>{polygon}, cv::Scalar(1));
        return mask;
    }

    //// 定义斑马线的 ROI
    // std::vector<cv::Point> list_pts_blue = {{100, 200}, {200, 200}, {200, 400}, {100, 400}};
    // std::string position_ns              = "north";
    //  创建禁停区域掩码
    // std::vector<cv::Point> park_box = {{50, 50}, {150, 50}, {150, 150}, {50, 150}};

    /*
        video_path : 视频路径
        list_pts_blue : 斑马线的ROI
        display_tracks (bool): 是否展示轨迹
        position_ns : 马路是南/北向
        draw_box (bool): 是否绘制框
        park_box : 禁停部分的 ROI
        traffic_light_box : 红绿灯的坐标
        algorithm_list (_type_): 需要执行的算法列表 [("占道经营检测",),("垃圾检测",),...]
    */
    info_results inference(const std::string& video_path, const std::vector<cv::Point>& list_pts_blue,
        bool display_tracks, const std::string& position_ns, bool draw_box, const std::vector<cv::Point>& park_box,
        const std::vector<cv::Point>& traffic_light_box, const std::vector<std::string>& algorithm_list) {

        /*先注释掉  ---------------------
        // 删除临时文件夹
        delete_files_in_folder("./tmp");
        // 打开视频文件
        cv::VideoCapture capture(video_path);
        if (!capture.isOpened()) {
            std::cerr << "Error: Could not open video file." << std::endl;
            return {};
        }

        // 定义视频尺寸
        cv::Size shape(1920, 1080);
        cv::Size resized_shape(960, 540);

        // 计算垂直中心线的 y 坐标
        std::vector<cv::Point> upper_half, lower_half;
        crop_box(list_pts_blue, position_ns, upper_half, lower_half); ////////后面俩值要引用
        // 打印
        std::cout << "部分A蓝色:" << std::endl;
        for (const auto& pt : upper_half) {
            std::cout << "(" << pt.x << ", " << pt.y << ")" << std::endl;
        }
        std::cout << "部分B黄色:" << std::endl;
        for (const auto& pt : lower_half) {
            std::cout << "(" << pt.x << ", " << pt.y << ")" << std::endl;
        }

        // 创建多边形掩码
        cv::Mat polygon_blue_value   = create_polygon_mask(shape, upper_half);
        cv::Mat polygon_yellow_value = create_polygon_mask(shape, lower_half);
        cv::Mat polygon_park_box     = create_polygon_mask(shape, park_box);
        cv::Mat polygon_mask_park_box;
        cv::resize(polygon_park_box, polygon_mask_park_box, resized_shape);

        // 创建撞线检测掩码
        cv::Mat polygon_mask_blue_and_yellow = polygon_blue_value + polygon_yellow_value;

        // 缩小尺寸，1920x1080->960x540
        cv::Mat polygon_mask_blue, polygon_mask_yellow;
        cv::resize(polygon_blue_value, polygon_mask_blue, resized_shape);
        cv::resize(polygon_yellow_value, polygon_mask_yellow, resized_shape);
        cv::resize(polygon_mask_blue_and_yellow, polygon_mask_blue_and_yellow, resized_shape);

        // 创建彩色多边形图像
        cv::Vec3b blue_color_plate(255, 0, 0); // 蓝 色盘 b,g,r,彩色图片（值范围 0-255）
        cv::Vec3b yellow_color_plate(0, 255, 255); // 黄 色盘
        cv::Mat blue_image, yellow_image; // 蓝 黄 polygon图片
        cv::multiply(polygon_blue_value, blue_color_plate, blue_image);
        cv::multiply(polygon_yellow_value, yellow_color_plate, yellow_image);
        cv::Mat color_polygons_image = blue_image + yellow_image; // 彩色图片（值范围 0-255）
        cv::resize(color_polygons_image, color_polygons_image, resized_shape); // 缩小尺寸，1920x1080->960x540

        // 初始化变量
        std::vector<cv::Point> list_overlapping_blue_polygon; // list 与蓝色polygon重叠
        std::vector<cv::Point> list_overlapping_yellow_polygon; // list 与黄色polygon重叠
        // 用于记录已经计数过的track_id
        std::map<int, int> counted_track_top_ids;
        std::map<int, int> counted_track_bot_ids;
        int down_count = 0; // 进入数量
        int up_count   = 0; // 离开数量
        //  举例检查通过路口的各类型数量
        int person_cross_count  = 0;
        int bicycle_cross_count = 0;
        int car_cross_count     = 0;
        std::set<int> cross_count_once;

        // 获取视频流信息
        std::string output_folder = "tmp";
        if (!fs::exists(output_folder)) {
            fs::create_directory(output_folder);
        }
        */
        cv::VideoCapture capture(video_path);
        if (!capture.isOpened()) {
            std::cerr << "无法打开视频文件。" << std::endl;
            return {};
        }
        // 统一打成10,10以前效果最好，为了速度先打成5
        int frame_rate = 5;
        double frameCount     = capture.get(cv::CAP_PROP_FRAME_COUNT);
        double frame_rate_ori = capture.get(cv::CAP_PROP_FPS);

        // 释放资源
         capture.release();
        /*
        int total_frames               = static_cast<int>(capture.get(cv::CAP_PROP_FRAME_COUNT));
        std::string file_name_out      = fs::path(video_path).filename().string();
        std::string out_transFPS_video = output_folder + "/" + file_name_out;

        if (fs::exists(out_transFPS_video)) {
            fs::remove(out_transFPS_video);
        }

        // 提取视频帧
        // 这里需要实现 ffm_extract_frames 的功能
        // ffm_extract_frames(video_path, output_folder, out_transFPS_video, file_name_out, frame_rate);

        // 获取目录下的所有图像文件名
        std::vector<std::string> image_files;
        for (const auto& entry : fs::directory_iterator(output_folder)) {
            if (entry.path().extension() == ".png") {
                image_files.push_back(entry.path().string());
            }
        }

        // 按文件名的数字顺序排序
        std::sort(image_files.begin(), image_files.end(), [](const std::string& a, const std::string& b) {
            return std::stoi(a.substr(a.find_last_of('_') + 1, a.find_last_of('.')))
                 < std::stoi(b.substr(b.find_last_of('_') + 1, b.find_last_of('.')));
        });

        // 计算视频时长
        double video_time = image_files.size() / frame_rate;

        // 初始化变量
        std::set<int> counted_track_ids;
        std::map<int, cv::Point> person_last_positions; // 记录每个行人的上一次位置
        std::map<int, int> person_stationary_frames; // 记录每个行人连续静止的帧数
        int stationary_frame_threshold = 3 * frame_rate;

        std::vector<ProblemFrame> problem_frames_car;
        std::vector<ProblemFrame> problem_frames;
        std::map<int, std::vector<ProblemFrame>> problem_frames_Occupy_road_dict;
        std::map<int, std::vector<ProblemFrame>> problem_frames_no_park_dict;
        std::map<int, std::vector<ProblemFrame>> problem_frames_car_dict;
        std::map<int, std::vector<ProblemFrame>> target_man_positions;
        std::map<int, std::vector<ProblemFrame>> last_update_timestamp;
        std::map<int, std::vector<cv::Point>> tracks;
        std::map<int, std::vector<ProblemFrame>> problem_frames_dict;
        std::map<int, bool> crossed_top;
        std::map<int, bool> crossed_bottom;
        std::map<int, int> green_cross;
        std::vector<int> dog_count_dict;

        std::vector<std::string> allow_labels = {"person", "bicycle", "car", "motorcycle", "airplane", "bus", "train",
            "truck", "8", "9", "10", "11", "12", "13", "14", "15", "dog", "movendor", "gdvendor", "offvendor",
            "sunshade", "outdining"};
        std::vector<std::string> Occupy_road_labels = {"movendor", "gdvendor", "offvendor", "sunshade", "outdining"};

        int minute_counts = 0;
        std::map<int, std::tuple<int, int, int>> per_minute_counts;
        std::string first_frame_occur_time = "";



        */

        // 初始化变量
        int frame_number = 0;
        info_results ans;
        //cv::Mat frame;
        std::vector<object_and_feature> index_results;
        //std::thread worker(object_detect_and_feature, video_file, index_results);//object_detect_and_feature是陈巍的接口

        for (int frame_number = 0; frame_number < frameCount; frame_number += 5) {
            std::unique_lock<std::mutex> lock(this->mtx);
            this->condition.wait(
                lock, [&frame_number, &index_results] { return frame_number / 5 < index_results.size(); });

            // 如果需要识别垃圾、吐痰迹象、积水、小广告等，每十分钟取一次图片。
            if (frame_number % (600 * frame_rate) == 0
                && std::find(algorithm_list.begin(), algorithm_list.end(), "垃圾检测")
                       != algorithm_list.end()) 
            {
                //// 将图片去调用陈巍API，得到结果-------------------------------------------------------------
                //if (get_image_info(frame, 0)) { // 垃圾检测
                //    ans.garbage_0.push_back(boxes{ });
                //}
                //if (get_image_info(frame, 1)) { // 吐痰检测
                //    ans.garbage_1.push_back(boxes{});
                //}
                //if (get_image_info(frame, 2)) { // 积水检测
                //    ans.garbage_2.push_back(boxes{});
                //}
                //if (get_image_info(frame, 3)) { // 小广告检测
                //    ans.garbage_3.push_back(boxes{});
                //}
            }


            /*  处理图片的   估计不需要我来处理图片
            cv::Mat rgb_frame;
            cv::cvtColor(frame, rgb_frame, cv::COLOR_BGR2RGB); /// 不确定转不转

            // 目标检测（使用YOLOv5或其他模型）
            cv::Mat blob =
                cv::dnn::blobFromImage(rgb_frame, 1.0 / 255.0, cv::Size(640, 640), cv::Scalar(0, 0, 0), true, false);
            detector.setInput(blob);
            std::vector<cv::Mat> outputs;
            detector.forward(outputs, getOutputsNames(detector)); // 需实现getOutputsNames函数-----------------------
            // 处理检测结果
            std::vector<DetectedObject> objects = processDetections(outputs); // 自定义处理函数----------------
            // StrongSORT跟踪器更新
            std::vector<Track> tracks = tracker.update(objects, frame); //--------------------------------
            // 绘制跟踪轨迹   画图的
            for (const auto& track : tracks) {
                if (track.confidence > 0.5) { // 置信度阈值
                    cv::rectangle(frame, track.bbox, cv::Scalar(0, 255, 0), 2);
                    cv::putText(frame, std::to_string(track.id), cv::Point(track.bbox.x, track.bbox.y - 10),
                        cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0));
                }
            }


            */

            /*判断红绿灯的
            // 交通灯区域裁剪与红绿灯检测
            double width_ratio  = 960.0 / 1920.0;
            double height_ratio = 540.0 / 1080.0;

            // 调整交通灯区域坐标以适应960x540分辨率
            std::vector<cv::Point> traffic_light_box2;
            for (const auto& pt : traffic_light_box) {
                int x = static_cast<int>(pt.x * width_ratio);
                int y = static_cast<int>(pt.y * height_ratio);
                traffic_light_box2.emplace_back(x, y);
            }
            // 裁剪交通灯区域图像
            cv::Mat cropped_image  = frame(cv::Rect(traffic_light_box2[0], traffic_light_box2[1]));
            double time_difference = 1.0 / frame_rate;

            // 调用本地红绿灯检测
            bool red_now   = classify_image(cropped_image); // ----------------------------------
            bool green_now = !red_now;

            */

            // ------------------------------
            // 目标检测与过滤
            // ------------------------------
            //std::vector<DetectedObject> bboxes         = detector.predict(frame);
            //std::vector<DetectedObject> bboxes_traffic = detector_traffic.predict(frame);
            //bboxes.insert(bboxes.end(), bboxes_traffic.begin(), bboxes_traffic.end());

            //if (red_now) {
            //    std::vector<std::string> allowed_labels = {"person", "bicycle", "motorcycle"};
            //    // 注意这里的标签组合（allow_labels），是原本的 COCO 和新训练的模型的标签组合
            //    bboxes.erase(std::remove_if(bboxes.begin(), bboxes.end(),
            //                     [&](const DetectedObject& obj) {
            //                         return std::find(allowed_labels.begin(), allowed_labels.end(), obj.label)
            //                             == allowed_labels.end();
            //                     }),
            //        bboxes.end());
            //}

            //// ------------------------------
            //// 将检测结果转换为Tensor
            //// ------------------------------
            // torch::Tensor bboxes_tensor =
            //     torch::from_blob(bboxes.data(), {static_cast<int64_t>(bboxes.size()), 6}).to(torch::kFloat32);
            // torch::Device device = torch::cuda::is_available() ? torch::kCUDA : torch::kCPU;
            // bboxes_tensor        = bboxes_tensor.to(device);

            // if (bboxes_tensor.size(0) > 0) {
            //     torch::Tensor xywhs =
            //         xyxy2xywh(bboxes_tensor.index({torch::indexing::Slice(), torch::indexing::Slice(0, 4)}));
            //     torch::Tensor clss  = bboxes_tensor.index({torch::indexing::Slice(), 4});
            //     torch::Tensor confs = bboxes_tensor.index({torch::indexing::Slice(), 5});

            //    std::vector<Track> list_bboxs = StrongSORT.update(xywhs.cpu(), confs.cpu(), clss.cpu(), frame);
            //}

            // ------------------------------
            // 判断撞线与其他违规行为
            // ------------------------------
            /*
            for (const auto& track : tracks) {
                int x1            = static_cast<int>(track.bbox.x);
                int y1            = static_cast<int>(track.bbox.y);
                int x2            = static_cast<int>(track.bbox.x + track.bbox.width);
                int y2            = static_cast<int>(track.bbox.y + track.bbox.height);
                int track_id      = track.id;
                std::string label = track.label;

                // 撞线检测点
                int y1_offset = static_cast<int>(y1 + ((y2 - y1) * 0.9));
                int center_x  = (x1 + x2) / 2;
                int center_y  = (y1 + y2) / 2;
                // 撞线的点
                int y = y1_offset;
                int x = x1;

                // 校正坐标
                pointline(center_y, center_x);
                pointline(y, x);

                // 判断当前目标是否在问题名单中
                if (problem_frames_dict.find(track_id) != problem_frames_dict.end()) {
                    problem_frames_dict[track_id].push_back({frame_number, x1, y1, x2, y2});
                }
                // 判断当前目标是否在问题名单中
                if (problem_frames_car_dict.find(track_id) != problem_frames_car_dict.end()) {
                    problem_frames_car_dict[track_id].push_back({frame_number, x1, y1, x2, y2});
                }

                // 判断是否有不文明养宠现象ok
                if (label == "dog"
                    && std::find(dog_count_dict.begin(), dog_count_dict.end(), track_id) == dog_count_dict.end()) {
                    cv::Point current_position(center_x, center_y);
                    std::pair<int, int> angle_range(0, 180);
                    bool intersection = false;

                    for (const auto& person_track : tracks) {
                        if (person_track.label == "person") {
                            intersection = check_intersection(cv::Rect(person_track.bbox.x, person_track.bbox.y,
                                                                  person_track.bbox.width, person_track.bbox.height),
                                current_position, (x2 - x1) * 3, angle_range);
                            if (intersection) {
                                std::cout << "发现狗周围有行人" << person_track.id << std::endl;
                                break;
                            }
                        }
                    }
                    // 那这里是否应该是 True 呢
                    if (!intersection) {
                        std::string yun_file_path  = upload_aliyun(frame, frame);
                        std::string file_name_temp = video_path.substr(video_path.find_last_of("\\") + 1,
                            video_path.find_last_of(".") - video_path.find_last_of("\\") - 1);
                        std::string yangchong_path = file_name_temp + "/不文明养宠";
                        copy_single_image(frame, yangchong_path);
                        problem_frames_jingtai_dict[frame_number] = {{"图片地址", yun_file_path},
                            {"本地图片地址", frame}, {"时间戳", std::to_string(frame_number)}, {"事件描述", "9"}};
                        dog_count_dict.push_back(track_id);
                    }
                }

                // 判断是否乱停乱放（车辆及非机动车）ok
                if (label == "car" || label == "motorcycle") {
                    if (problem_frames_no_park_dict.find(track_id) == problem_frames_no_park_dict.end()) {
                        problem_frames_no_park_dict[track_id] = {{frame_number, x1, y1, x2, y2, label}};
                    } else {
                        // 计算当前帧与第一次检测到该目标的帧之间的时间间隔(单位:分钟)
                        double time_interval = (frame_number - problem_frames_no_park_dict[track_id][0].frame_number)
                                             / (frame_rate * 60.0);
                        // 第一次检测到该目标时的中心点坐标(center_x_old, center_y_old)
                        int center_x_old =
                            (problem_frames_no_park_dict[track_id][0].x1 + problem_frames_no_park_dict[track_id][0].x2)
                            / 2;
                        int center_y_old =
                            (problem_frames_no_park_dict[track_id][0].y1 + problem_frames_no_park_dict[track_id][0].y2)
                            / 2;
                        // 判断当前目标中心点(center_x, center_y)
                        // 与第一次检测到的中心点之间的距离是否在允许的误差范围15内，如果距离在误差范围内，说明目标没有移动；否则，说明目标已经移动。
                        bool distance_interval = within_error_range(
                            cv::Point(center_x, center_y), cv::Point(center_x_old, center_y_old), 15);

                        if (distance_interval && time_interval >= 15) {
                            //'检测到超过十五分钟违停'
                            problem_frames_no_park_dict[track_id].push_back({frame_number, x1, y1, x2, y2, label});
                        } else if (time_interval < 15) {
                            // 判断出已动，移出停车列表
                            problem_frames_no_park_dict.erase(track_id);
                        }
                    }
                }

                // 判断是否乱停乱放（占道经营）ok
                if (std::find(Occupy_road_labels.begin(), Occupy_road_labels.end(), label)
                    != Occupy_road_labels.end()) {
                    if (problem_frames_Occupy_road_dict.find(track_id) == problem_frames_Occupy_road_dict.end()) {
                        problem_frames_Occupy_road_dict[track_id] = {{frame_number, x1, y1, x2, y2, label}};
                    } else {
                        // 计算当前帧与第一次检测到该目标的帧之间的时间间隔(单位:分钟)
                        double time_interval =
                            (frame_number - problem_frames_Occupy_road_dict[track_id][0].frame_number)
                            / (frame_rate * 60.0);
                        // 第一次检测到该目标时的中心点坐标(center_x_old, center_y_old)
                        int center_x_old = (problem_frames_Occupy_road_dict[track_id][0].x1
                                               + problem_frames_Occupy_road_dict[track_id][0].x2)
                                         / 2;
                        int center_y_old = (problem_frames_Occupy_road_dict[track_id][0].y1
                                               + problem_frames_Occupy_road_dict[track_id][0].y2)
                                         / 2;
                        // 判断当前目标中心点(center_x, center_y)
                        // 与第一次检测到的中心点之间的距离是否在允许的误差范围15内，如果距离在误差范围内，说明目标没有移动；否则，说明目标已经移动。
                        bool distance_interval = within_error_range(
                            cv::Point(center_x, center_y), cv::Point(center_x_old, center_y_old), 15);

                        if (distance_interval && time_interval >= 15) {
                            //'检测到超过十五分钟违停'
                            problem_frames_Occupy_road_dict[track_id].push_back({frame_number, x1, y1, x2, y2, label});
                        } else if (time_interval < 15) {
                            // 判断出已动，移出停车列表
                            problem_frames_Occupy_road_dict.erase(track_id);
                        }
                    }
                }

                // 判断是否礼让行人
                if (label == "person") {
                    if (target_man_positions.find(track_id) == target_man_positions.end()) {
                        target_man_positions[track_id] = {};
                        // 这里的 last_update_timestamp 是否可以删除，因为后面好像没用到
                        last_update_timestamp[track_id] = std::chrono::system_clock::now();
                    }
                    // 处理目标
                    cv::Point current_position(center_x, center_y);
                    // 这里的 angle 是画面中人物出现的第一个位置的中心点和当前位置中心点产生的角度
                    double angle = process_target(track_id, current_position, time_difference, target_man_positions,
                        last_update_timestamp, velocity_threshold);

                    // 添加记录行人位置的逻辑------等待测试
                    // 简单说这部分就是判断重叠的人以及重复的人
                    // 如果当前行人的 track_id 不在 person_last_positions 中，初始化该行人的位置记录和静止帧数。
                    // 否则，计算当前行人与上一次记录的位置之间的距离。 如果距离在误差范围内（error =10），
                    // 则增加静止帧数；否则，重置静止帧数。 更新行人的位置记录。
                    if (person_last_positions.find(track_id) == person_last_positions.end()) {
                        person_last_positions[track_id]    = current_position;
                        person_stationary_frames[track_id] = 0;
                    } else {
                        cv::Point last_position = person_last_positions[track_id];
                        if (within_error_range(current_position, last_position, 10)) {
                            person_stationary_frames[track_id]++;
                        } else {
                            person_stationary_frames[track_id] = 0;
                        }
                        person_last_positions[track_id] = current_position;
                    }

                    if (angle != 0.0) {
                        // 行人的移动范围 angle_range
                        std::pair<int, int> angle_range(angle - 40, angle + 40);
                        for (const auto& car_data : list_bboxs) {
                            if (allow_labels[car_data[5]] == "car") {
                                // 车辆的中心点坐标
                                int car_center_x = (car_data[0] + car_data[2]) / 2;
                                int car_center_y = (car_data[1] + car_data[3]) / 2;
                                pointline(car_center_y, car_center_x);
                                // 车辆的中心点在蓝色或黄色斑马线区域内，并且是绿灯状态
                                if ((polygon_mask_blue[car_center_y][car_center_x] == 1
                                        || polygon_mask_yellow[car_center_y][car_center_x] == 1)
                                    && green_now) {
                                    int track_id_car = car_data[4]; // 车辆id
                                    // 检测矩形与圆形是否相交 人车相交
                                    bool intersection =
                                        check_intersection(cv::Rect(car_data[0], car_data[1], car_data[2], car_data[3]),
                                            current_position, (x2 - x1) * 1.0, angle_range);

                                    if (intersection) {
                                        std::cout << "发现行人周围有车辆" << track_id_car << std::endl;
                                        // if (target_car_positions.find(track_id_car) == target_car_positions.end()) {
                                        //     target_car_positions[track_id_car] = std::vector<std::pair<int, int>>();
                                        // }
                                        // car_center_x = (car_data[0] + car_data[2]) / 2;
                                        // car_center_y = (car_data[1] + car_data[3]) / 2;
                                        // target_car_positions[track_id_car].emplace_back(car_center_x, car_center_y);

                                        // int new_labels = label_mapping["car"];
                                        // problem_frames_car.emplace_back(frame_number, car_data[0], car_data[1],
                                        //     car_data[2], car_data[3], "car", track_id_car);

                                        // if (problem_frames_car_dict.find(track_id_car)
                                        //     == problem_frames_car_dict.end()) {
                                        //     problem_frames_car_dict[track_id_car] =
                                        //         std::vector<std::tuple<int, int, int, int, int>>();
                                        // }
                                        // problem_frames_car_dict[track_id_car].emplace_back(
                                        //     frame_number, car_data[0], car_data[1], car_data[2], car_data[3]);
                                    }
                                }
                            }
                        }
                    }
                }

                // 判断目标是否进入斑马线区域
                // 如果目标未在 `cross_count_once` 列表中，并且目标位于蓝色或黄色斑马线区域内
                if (cross_count_once.find(track_id) == cross_count_once.end()
                    && (polygon_mask_blue[center_y][center_x] == 1 || polygon_mask_yellow[center_y][center_x] == 1)) {
                    if (label == "person") {
                        cross_count_once.insert(track_id); // 将该行人的 track_id 添加到 `cross_count_once` 列表中
                        current_position = cv::Point(center_x, center_y); // 获取当前行人的中心点坐标
                        std::pair<int, int> angle_range(0, 180);
                        bool intersection = false;
                        for (const auto& person_data : list_bboxs) {
                            if (allow_labels[person_data[5]] == "bicycle") {
                                int track_id_person = person_data[4];
                                // 如果相交，说明该行人其实是骑车人
                                intersection = check_intersection(
                                    cv::Rect(person_data[0], person_data[1], person_data[2], person_data[3]),
                                    current_position, (x2 - x1), angle_range);
                                if (intersection) {
                                    std::cout << "发现该行人其实是骑着车的" << track_id_person << std::endl;
                                    break;
                                }
                            }
                        }
                        if (!intersection) {
                            person_cross_count++;
                        }
                    }
                    if (label == "bicycle" || label == "motorcycle") {
                        bicycle_cross_count++;
                        cross_count_once.insert(track_id);
                    }
                    if (label == "car" || label == "bus" || label == "truck") {
                        car_cross_count++;
                        cross_count_once.insert(track_id);
                    }
                }

                // 记录绿灯时通过的目标
                if ((polygon_mask_blue[center_y][center_x] == 1 && green_now)
                    || (polygon_mask_yellow[center_y][center_x] == 1 && green_now)) {
                    green_cross[track_id] = frame_number;
                }

                // 记录红灯时通过的目标
                if (polygon_mask_blue[center_y][center_x] == 1 && red_now) {
                    if (label == "person" || label == "car" || label == "bicycle" || label == "motorcycle"
                        || label == "bus" || label == "truck") {
                        crossed_top[track_id] = true;
                        down_count++;
                        counted_track_top_ids[track_id] = frame_number;
                        if (problem_frames_dict.find(track_id) == problem_frames_dict.end()) {
                            problem_frames_dict[track_id] = std::vector<std::tuple<int, int, int, int, int>>();
                        }
                        problem_frames_dict[track_id].emplace_back(frame_number, x1, y1, x2, y2);
                    }
                } else if (polygon_mask_yellow[center_y][center_x] == 1 && red_now) {
                    if (label == "person" || label == "car" || label == "bus" || label == "truck") {
                        crossed_bottom[track_id] = true;
                        up_count++;
                        counted_track_bot_ids[track_id] = frame_number; // 记录已经计数过的上行track_id
                        if (problem_frames_dict.find(track_id) == problem_frames_dict.end()) {
                            problem_frames_dict[track_id] = std::vector<std::tuple<int, int, int, int, int>>();
                        }
                        problem_frames_dict[track_id].emplace_back(frame_number, x1, y1, x2, y2);
                    }
                }

                // 判断是否闯红灯
                for (const auto& [id, crossed] : crossed_top) {
                    if (counted_track_ids.find(id) == counted_track_ids.end() // 确保没有重复计数
                        && crossed_bottom.find(id) != crossed_bottom.end() // 检查是否在底部也被记录
                        && crossed_top[id] && crossed_bottom[id]) // 顶部通过检查 和 底部通过检查
                    {
                        if (green_cross.find(id) != green_cross.end()) {
                            if (problem_frames_dict.find(id) != problem_frames_dict.end()) {
                                problem_frames_dict.erase(id);
                            }
                            if (std::abs(green_cross[id] - frame_number) <= 500)
                                ; // 几秒前刚刚通过了绿灯
                        } else {
                            ; // 只要走过绿灯就不行
                        }
                    } else {
                        if (std::abs(counted_track_bot_ids[id] - counted_track_top_ids[id]) <= 160) {
                            int new_labels = label_mapping[label];
                            problem_frames.emplace_back(frame_number, x1, y1, x2, y2, label, id);
                            if (problem_frames_dict.find(id) == problem_frames_dict.end()) {
                                problem_frames_dict[id] = std::vector<std::tuple<int, int, int, int, int>>();
                            }
                            problem_frames_dict[id].emplace_back(frame_number, x1, y1, x2, y2);
                            counted_track_ids.insert(id);
                        }
                    }
                }
            }
            */
        }
        //worker.join();
        return {};
    // cv::destroyAllWindows();
    //// 输出统计结果
    // std::cout << "Person Cross Count: " << person_cross_count << std::endl;
    // std::cout << "Bicycle Cross Count: " << bicycle_cross_count << std::endl;
    // std::cout << "Car Cross Count: " << car_cross_count << std::endl;
    }
private :
    // 定义结构体，用于存储目标检测结果
    struct BBox {
        int x1, y1, x2, y2;
        int label;
        float score;
        int track_id;
    };

//// 定义结构体，用于存储违规帧信息
//struct ProblemFrame {
//    int frame_number;
//    int x1, y1, x2, y2;
//    std::string label;
//    int track_id;
//};
//
//// 越界处理
//void pointline(int& y, int& x) {
//    x = std::max(0, x);
//    y = std::max(0, y);
//    x = std::min(x, 959);
//    y = std::min(y, 539);
//}
std::mutex mtx;
std::condition_variable condition;
//
//// 检测矩形与圆形是否相交
//bool check_intersection(cv::Rect rect, cv::Point center, int radius, std::pair<int, int> angle_range) {
//    // 计算矩形中心点
//    double rect_center_x = rect.x + rect.width / 2.0;
//    double rect_center_y = rect.y + rect.height / 2.0;
//
//    // 计算矩形中心点与圆心的距离
//    double dx       = rect_center_x - center.x;
//    double dy       = rect_center_y - center.y;
//    double distance = std::sqrt(dx * dx + dy * dy);
//
//    // 判断距离是否在半径范围内
//    if (distance <= radius) {
//        // 计算角度（弧度制）
//        double angle = std::atan2(dy, dx) * 180 / PI; // 转换为角度制
//        // 将角度范围归一化到 [0, 360)
//        if (angle < 0)
//            angle += 360;
//        // 判断角度是否在指定范围内
//        if (angle >= angle_range.first && angle <= angle_range.second) {
//            return true;
//        }
//    }
//    return false;
//}
//
//// 计算欧几里得距离
//double euclidean_distance(cv::Point point1, cv::Point point2) {
//    double dx = point2.x - point1.x;
//    double dy = point2.y - point1.y;
//    return std::sqrt(dx * dx + dy * dy);
//}
//
//// 判断两点之间的距离是否在误差范围内
//bool within_error_range(cv::Point new_point, cv::Point old_point, int error) {
//    double distance = euclidean_distance(new_point, old_point);
//    return distance <= error;
//}
//
//// 计算速度
//double calculate_velocity(const cv::Point& current_position, const cv::Point& last_position, double time_difference) {
//    if (time_difference == 0)
//        return 0.0; // 避免除以 0
//    double distance = euclidean_distance(current_position, last_position);
//    return distance / time_difference;
//}
//
//// 计算两点之间的角度
//double calculate_angle(const cv::Point& point1, const cv::Point& point2) {
//    double delta_x   = point2.x - point1.x;
//    double delta_y   = point2.y - point1.y;
//    double angle_rad = std::atan2(delta_y, delta_x); // 弧度
//    double angle_deg = angle_rad * 180 / M_PI; // 角度
//    return angle_deg;
//}
//
//// 判断目标是否停止移动
//bool detect_stop(int track_id, const cv::Point& current_position, double time_difference,
//    std::map<int, std::vector<ProblemFrame>>& target_man_positions,
//    std::map<int, std::vector<ProblemFrame>>& last_update_timestamp, double velocity_threshold) {
//    if (target_man_positions[track_id].size() < 2)
//        return false;
//
//    // 获取上一次位置
//    auto last_frame = target_man_positions[track_id].back();
//    cv::Point last_position((last_frame.x1 + last_frame.x2) / 2, (last_frame.y1 + last_frame.y2) / 2);
//
//    // 计算速度
//    double velocity = calculate_velocity(current_position, last_position, time_difference);
//
//    // 判断是否停止
//    if (velocity <= velocity_threshold) {
//        return true;
//    } else {
//        // 更新最后更新时间
//        last_update_timestamp[track_id].push_back({0, 0, 0, 0, "", track_id});
//        return false;
//    }
//}
//
//// 更新目标的位置信息
//void update_target_position(
//    int track_id, const cv::Point& current_position, std::map<int, std::vector<ProblemFrame>>& target_man_positions) {
//    // 假设目标框的宽度和高度为固定值
//    int width = 10, height = 10;
//    target_man_positions[track_id].push_back({0, current_position.x - width / 2, current_position.y - height / 2,
//        current_position.x + width / 2, current_position.y + height / 2, "person", track_id});
//}
//
//// 处理目标的位置信息
//double process_target(int track_id, const cv::Point& current_position, double time_difference,
//    std::map<int, std::vector<ProblemFrame>>& target_man_positions,
//    std::map<int, std::vector<ProblemFrame>>& last_update_timestamp, double velocity_threshold) {
//    double angle = 0.0;
//
//    // 判断目标是否停止移动
//    if (detect_stop(track_id, current_position, time_difference, target_man_positions, last_update_timestamp,
//            velocity_threshold)) {
//        // 计算移动角度
//        auto first_frame = target_man_positions[track_id].front();
//        cv::Point first_position((first_frame.x1 + first_frame.x2) / 2, (first_frame.y1 + first_frame.y2) / 2);
//        angle = calculate_angle(first_position, current_position);
//    }
//
//    // 更新目标的位置信息
//    update_target_position(track_id, current_position, target_man_positions);
//
//    return angle;
//}
//
//
//// 定义全局变量
//std::map<int, std::vector<BBox>> problem_frames_dict; // 存储违规帧信息
//std::map<int, std::vector<BBox>> problem_frames_car_dict; // 存储车辆违规帧信息
//int person_cross_count  = 0; // 行人通过路口计数
//int bicycle_cross_count = 0; // 自行车通过路口计数
//int car_cross_count     = 0; // 车辆通过路口计数
//// 定义阈值和时间间隔
//int velocity_threshold = 5; // 0.2 #停止移动的距离阈值
//int time_interval      = 1; // 停止判定的时间间隔
//
//// 目标检测函数（模拟 Python 中的 detector.predict）
//std::vector<BBox> detectObjects(const cv::Mat& frame) {
//    // 这里可以使用 OpenCV DNN 模块加载 YOLO 模型进行目标检测
//    // 返回检测到的目标边界框
//    std::vector<BBox> bboxes;
//    // 模拟检测结果
//    BBox bbox = {100, 100, 200, 200, 0, 0.9, 1}; // 示例边界框
//    bboxes.push_back(bbox);
//    return bboxes;
//}
//
//// 轨迹跟踪函数（模拟 Python 中的 StrongSORT.update）
//void updateTracks(const std::vector<BBox>& bboxes, cv::Mat& frame) {
//    // 这里可以实现轨迹跟踪逻辑
//    // 更新目标的轨迹信息
//}
//
//// 判断目标是否在指定区域内
//bool isInPolygon(const cv::Point& point, const std::vector<cv::Point>& polygon) {
//    return cv::pointPolygonTest(polygon, point, false) >= 0;
//}

//// 提取违规帧并保存为图片
// void extract_images(const std::string& video_path, const std::string& file_name_out, int file_number, int track_id,
//     const std::map<int, std::vector<BBox>>& problem_frames_dict, const std::string& output_folder,
//     std::map<std::string, std::vector<std::string>>& data_excel) {
//     // 打开视频文件
//     cv::VideoCapture capture(video_path);
//     if (!capture.isOpened()) {
//         std::cerr << "Error: Could not open video file." << std::endl;
//         return;
//     }
//
//     // 检查输出文件夹是否存在，如果不存在则创建
//     if (!cv::utils::fs::exists(output_folder)) {
//         cv::utils::fs::createDirectory(output_folder);
//     }
//
//     // 生成文件名
//     std::string file_number_str  = file_name_out + "_" + std::to_string(file_number);
//     std::string output_img_path1 = output_folder + "/" + file_number_str + "_1.jpg";
//     std::string output_img_path2 = output_folder + "/" + file_number_str + "_2.jpg";
//
//     // 提取违规帧
//     if (problem_frames_dict.at(track_id).size() >= 2) {
//         // 提取第一帧
//         capture.set(cv::CAP_PROP_POS_FRAMES, problem_frames_dict.at(track_id)[0].frame_number);
//         cv::Mat frame;
//         capture.read(frame);
//         cv::rectangle(frame, cv::Point(problem_frames_dict.at(track_id)[0].x1,
//         problem_frames_dict.at(track_id)[0].y1),
//             cv::Point(problem_frames_dict.at(track_id)[0].x2, problem_frames_dict.at(track_id)[0].y2),
//             cv::Scalar(0, 0, 255), 3);
//         cv::imwrite(output_img_path1, frame);
//
//         // 提取最后一帧
//         capture.set(cv::CAP_PROP_POS_FRAMES, problem_frames_dict.at(track_id).back().frame_number);
//         capture.read(frame);
//         cv::rectangle(frame,
//             cv::Point(problem_frames_dict.at(track_id).back().x1, problem_frames_dict.at(track_id).back().y1),
//             cv::Point(problem_frames_dict.at(track_id).back().x2, problem_frames_dict.at(track_id).back().y2),
//             cv::Scalar(0, 0, 255), 3);
//         cv::imwrite(output_img_path2, frame);
//
//         // 将图片路径保存到 data_excel
//         data_excel["相关图片1"].push_back(output_img_path1);
//         data_excel["相关图片2"].push_back(output_img_path2);
//     }
//
//     // 释放资源
//     capture.release();
// }

// void extract_frames(const std::string& video_path, const BBox& target_frame, const std::string& file_name_out,
//     int file_number, const std::string& output_folder, const std::map<int, std::vector<BBox>>& problem_frames_dict2,
//     int& man_count, int& bike_count, std::map<std::string, std::vector<std::string>>& data_excel,
//     std::map<std::string, std::string>& crop_merge_video) {
//     // 打开视频文件
//     cv::VideoCapture capture(video_path);
//     if (!capture.isOpened()) {
//         std::cerr << "Error: Could not open video file." << std::endl;
//         return;
//     }
//
//     // 获取视频信息
//     int frame_rate   = static_cast<int>(capture.get(cv::CAP_PROP_FPS));
//     int total_frames = static_cast<int>(capture.get(cv::CAP_PROP_FRAME_COUNT));
//     int frame_width  = static_cast<int>(capture.get(cv::CAP_PROP_FRAME_WIDTH));
//     int frame_height = static_cast<int>(capture.get(cv::CAP_PROP_FRAME_HEIGHT));
//
//     // 检查输出文件夹是否存在，如果不存在则创建
//     if (!cv::utils::fs::exists(output_folder)) {
//         cv::utils::fs::createDirectory(output_folder);
//     }
//
//     // 生成文件名
//     std::string file_number_str   = file_name_out + "_" + std::to_string(file_number);
//     std::string output_video_path = output_folder + "/" + file_number_str + ".mp4";
//
//     // 创建视频写入器
//     cv::VideoWriter output_video(output_video_path, cv::VideoWriter::fourcc('H', '2', '6', '4'), frame_rate,
//         cv::Size(frame_width, frame_height));
//
//     // 提取帧并保存为视频
//     if (problem_frames_dict2.find(target_frame.track_id) != problem_frames_dict2.end()) {
//         // 计算时间窗口
//         int window_start = std::max(0, target_frame.frame_number - frame_rate * 5);
//         int window_end   = std::min(total_frames - 1, target_frame.frame_number + frame_rate * 5);
//
//         // 定位到时间窗口的起始位置
//         capture.set(cv::CAP_PROP_POS_FRAMES, window_start);
//
//         // 逐帧处理
//         cv::Mat frame;
//         while (capture.read(frame)) {
//             int current_frame_number = static_cast<int>(capture.get(cv::CAP_PROP_POS_FRAMES));
//
//             // 写入视频
//             output_video.write(frame);
//
//             // 如果到达时间窗口的结束位置，则退出循环
//             if (current_frame_number >= window_end) {
//                 break;
//             }
//         }
//     }
//
//     // 释放资源
//     capture.release();
//     output_video.release();
// }

// std::map<int, std::vector<int>> create_mapping(const std::vector<std::vector<int>>& tuple_list) {
//     std::map<int, std::vector<int>> mapping;
//     for (const auto& tup : tuple_list) {
//         int key = tup[0]; // 获取元组的第一个值作为键
//         std::vector<int> values(tup.begin() + 1, tup.end()); // 获取元组的后面四个值作为值
//         mapping[key] = values;
//     }
//     return mapping;
// }

// std::optional<std::vector<int>> find_values(int target_value, const std::map<int, std::vector<int>>& mapping) {
//     if (mapping.find(target_value) != mapping.end()) {
//         return mapping.at(target_value);
//     } else {
//         return std::nullopt; // 如果目标值不存在于字典中，则返回空
//     }
// }

};


info_results video_detect_api::inference(const std::string& video_path, const std::vector<cv::Point>& list_pts_blue,
    bool display_tracks, const std::string& position_ns, bool draw_box, const std::vector<cv::Point>& park_box,
    const std::vector<cv::Point>& traffic_light_box, const std::vector<std::string>& algorithm_list) {
    if (impl_ == nullptr)
        throw std::runtime_error{"You need to create a new object !\n"};
    return impl_->inference(
        video_path, list_pts_blue, display_tracks, position_ns, draw_box, park_box, traffic_light_box, algorithm_list);
}
