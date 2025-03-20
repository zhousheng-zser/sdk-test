
#include "video_detect_api.hpp"

#include "cw.hpp"
#include "thread_pool.hpp"

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <iostream>
#include <map>
#include <unordered_map>
#include <filesystem>
#include <Magick++.h>


// thread_pool* pool = nullptr;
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
        std::vector<cv::Point> traffic_light_box, const std::vector<std::string>& algorithm_list) {
        //四舍五入
        for (auto& point : traffic_light_box) {
            point.x = (point.x +4)/8 * 8;
            point.y = (point.y +4)/8 * 8;
        }

        info_results ans;
        cv::VideoCapture capture(video_path);
        if (!capture.isOpened()) {
            std::cerr << "无法打开视频文件。" << std::endl;
            return {};
        }

        std::string folder_name = modifyVideoName(video_path); 
        system(std::string("mkdir -p " + folder_name ).c_str());
        //system(std::string("mkdir -p " + folder_name + "/" + "garbage_0").c_str());
        //system(std::string("mkdir -p " + folder_name + "/" + "garbage_1").c_str());
        //system(std::string("mkdir -p " + folder_name + "/" + "garbage_2").c_str());
        //system(std::string("mkdir -p " + folder_name + "/" + "garbage_3").c_str());
        //system(std::string("mkdir -p " + folder_name + "/" + "problem_pet").c_str());
        //system(std::string("mkdir -p " + folder_name + "/" + "problem_parking").c_str());
        //system(std::string("mkdir -p " + folder_name + "/" + "problem_occupy_road").c_str());
        //system(std::string("mkdir -p " + folder_name + "/" + "problem_car").c_str());
        //system(std::string("mkdir -p " + folder_name + "/" + "problem_cross").c_str());
        
        // 统一打成10,10以前效果最好，为了速度先打成5
        
        double frameCount         = capture.get(cv::CAP_PROP_FRAME_COUNT);
        double frame_rate_ori     = capture.get(cv::CAP_PROP_FPS);
        int frame_rate            = frame_rate_ori;
        double time_difference    = 1 / frame_rate_ori;
        double velocity_threshold = 5; // 停止移动的距离阈值
        shape_width               = static_cast<int>(capture.get(cv::CAP_PROP_FRAME_WIDTH));
        shape_height              = static_cast<int>(capture.get(cv::CAP_PROP_FRAME_HEIGHT));

        // 定义视频尺寸
        cv::Size shape(shape_width, shape_height);
        //cv::Size resized_shape(960, 540);

        // 计算垂直中心线的 y 坐标
        std::vector<cv::Point> upper_half, lower_half;// blue ,yellow
        crop_box(list_pts_blue, position_ns, upper_half, lower_half); 

        
        // 创建多边形掩码
        cv::Mat polygon_blue_value   = create_polygon_mask(shape, upper_half);
        cv::Mat polygon_yellow_value = create_polygon_mask(shape, lower_half);
        //cv::Mat polygon_park_box     = create_polygon_mask(shape, park_box);
        //cv::Mat polygon_mask_park_box;
        //cv::resize(polygon_park_box, polygon_mask_park_box, resized_shape);

        // 创建撞线检测掩码
        //cv::Mat polygon_mask_blue_and_yellow = polygon_blue_value + polygon_yellow_value;

        // 缩小尺寸，1920x1080->960x540   拿到的是相对原图的坐标暂时不用resize
        cv::Mat polygon_mask_blue, polygon_mask_yellow;
        polygon_mask_blue = polygon_blue_value;
        polygon_mask_yellow = polygon_yellow_value;

        // 用于记录已经计数过的track_id
        std::map<int, int> counted_track_top_ids;
        std::map<int, int> counted_track_bot_ids;
        int down_count = 0; // 进入数量
        int up_count   = 0; // 离开数量

        //  举例检查通过路口的各类型数量
        int person_cross_count  = 0;// 行人通过路口计数
        int bicycle_cross_count = 0;// 自行车通过路口计数
        int car_cross_count     = 0;// 车辆通过路口计数
        std::set<int> cross_count_once;


        //// 初始化变量
        std::set<int> counted_track_ids;
         std::map<int, cv::Point> person_last_positions; // 记录每个行人的上一次位置
         std::map<int, int> person_stationary_frames; // 记录每个行人连续静止的帧数
        // int stationary_frame_threshold = 3 * frame_rate;

        // std::vector<ProblemFrame> problem_frames;
        std::map<int, std::vector<ProblemFrame>> problem_frames_Occupy_road_dict; // 存储占道经营
        std::map<int, std::vector<ProblemFrame>> problem_frames_no_park_dict; // 存储违规停放
        std::map<int, std::vector<ProblemFrame>> target_man_positions; // 存储人信息
        // std::map<int, std::vector<cv::Point>> tracks;
        std::map<int, std::vector<ProblemFrame>> problem_frames_dict; // 存储违规帧信息
        std::map<int, bool> crossed_top;//在上斑马线
        std::map<int, bool> crossed_bottom;//在下斑马线
        std::map<int, int> green_cross;//绿灯通过
        std::vector<int> dog_count_dict;

        // std::vector<std::string> allow_labels = {"person", "bicycle", "car", "motorcycle", "airplane", "bus",
        // "train",
        //     "truck", "8", "9", "10", "11", "12", "13", "14", "15", "dog", "movendor", "gdvendor", "offvendor",
        //     "sunshade", "outdining"};
        std::vector<int> Occupy_road_labels              = {14, 15, 16, 17, 18}; // 占道经营 列表
        std::vector<std::string> Occupy_road_labels_name = {
            "movendor", "gdvendor", "offvendor", "sunshade", "outdining"}; // 占道经营名字列表

        // int minute_counts = 0;
        // std::map<int, std::tuple<int, int, int>> per_minute_counts;
        // std::string first_frame_occur_time = "";


        std::vector<std::vector<merge_TrackBox>> index_results;
        std::thread worker(cwdeepsort, std::string("/home/linaro/cw/yolov5n_1684x_f16.bmodel"),
            std::string("/home/linaro/cw/osnet256128_1688_f16.bmodel"),
            std::string("/home/linaro/cw/sophon-demo_v0.2.5_c7c94bb_20241019/sample/YOLOv5/cpp/yolov5_bmcv/coco.names"),
            std::string(
                "/home/linaro/cw/sophon-demo_v0.2.5_c7c94bb_20241019/sample/DeepSORT/cpp/deepsort_bmcv/deep_sort.yaml"),
            video_path, std::ref(traffic_light_box), std::ref(index_results), frame_interval);
        bool write1_flag = false;
        int now_frame_number = 0; //capture变量当前在第几帧
        bool write2_flag = false;
        for (int frame_number = 0; frame_number < frameCount; frame_number += frame_interval) {
            while (frame_number / frame_interval >= index_results.size()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
            //auto start                         = std::chrono::high_resolution_clock::now();
            std::vector<merge_TrackBox> tracks = index_results[frame_number / frame_interval];
            if (!tracks.size())
                continue;
            // 调用本地红绿灯检测
            bool red_now   = tracks[0].is_red_light;
            bool green_now = !red_now;

            // 如果需要识别垃圾、吐痰迹象、积水、小广告等，每十分钟取一次图片。
            if (frame_number % (600 * frame_rate) == 0
                && std::find(algorithm_list.begin(), algorithm_list.end(), "garbage") != algorithm_list.end()) {
                for (auto& track : tracks) {

                    if (track.class_id == 10) { // 垃圾检测
                        ans.garbage_0.push_back(boxes{(int) track.x, (int) track.y, (int) track.width,
                            (int) track.height, frame_number, track.score, "garbage"});
                        write1_flag = true;
                    }
                    if (track.class_id == 11) { // 吐痰检测
                        ans.garbage_1.push_back(boxes{(int) track.x, (int) track.y, (int) track.width,
                            (int) track.height, frame_number, track.score, "expectorate"});
                        write1_flag = true;
                    }
                    if (track.class_id == 12) { // 积水检测
                        ans.garbage_2.push_back(boxes{(int) track.x, (int) track.y, (int) track.width,
                            (int) track.height, frame_number, track.score, "hydrops"});
                        write1_flag = true;
                    }
                    if (track.class_id == 13) { // 小广告检测
                        ans.garbage_3.push_back(boxes{(int) track.x, (int) track.y, (int) track.width,
                            (int) track.height, frame_number, track.score, "adlet"});
                        write1_flag = true;
                    }
                }
            }
            //// 绘制跟踪轨迹 画图的  暂时不用
            // for (const auto& track : tracks) {
            //     if (track.confidence > 0.5) { // 置信度阈值
            //         cv::rectangle(frame, track.bbox, cv::Scalar(0, 255, 0), 2);
            //         cv::putText(frame, std::to_string(track.id), cv::Point(track.bbox.x, track.bbox.y - 10),
            //             cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0));
            //     }
            // }
            //  ------------------------------
            //  目标检测与过滤
            //  ------------------------------
            // std::vector<DetectedObject> bboxes         = detector.predict(frame);
            // std::vector<DetectedObject> bboxes_traffic = detector_traffic.predict(frame);
            // bboxes.insert(bboxes.end(), bboxes_traffic.begin(), bboxes_traffic.end());
            // if (red_now) {
            //     std::vector<std::string> allowed_labels = {"person", "bicycle", "motorcycle"};
            //     // 注意这里的标签组合（allow_labels），是原本的 COCO 和新训练的模型的标签组合
            //     bboxes.erase(std::remove_if(bboxes.begin(), bboxes.end(),
            //                      [&](const DetectedObject& obj) {
            //                          return std::find(allowed_labels.begin(), allowed_labels.end(), obj.label)
            //                              == allowed_labels.end();
            //                      }),
            //         bboxes.end());
            // }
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
            for (const auto& track : tracks) {
                int x1       = static_cast<int>(track.x);
                int y1       = static_cast<int>(track.y);
                int x2       = static_cast<int>(track.x + track.width);
                int y2       = static_cast<int>(track.y + track.height);
                int track_id = track.track_id;
                int label    = track.class_id;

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
                    problem_frames_dict[track_id].push_back({frame_number, x1, y1, x2, y2, label, track_id});
                }

                // 判断是否有不文明养宠现象ok
                if (label == 20
                    && std::find(dog_count_dict.begin(), dog_count_dict.end(), track_id) == dog_count_dict.end()) {
                    cv::Point current_position(center_x, center_y);
                    std::pair<int, int> angle_range(0, 180);
                    bool intersection = false;

                    for (const auto& person_track : tracks) {
                        if (person_track.class_id == 0) { // 行人
                            intersection = check_intersection(
                                cv::Rect(person_track.x, person_track.y, person_track.width, person_track.height),
                                current_position, (x2 - x1) * 3, angle_range);
                            if (intersection) {
                                std::cout << "发现狗周围有行人" << person_track.track_id << std::endl;
                                break;
                            }
                        }
                    }
                    // 那这里是否应该是 True 呢
                    if (!intersection) {
                        ans.problem_pet.push_back(boxes{(int) track.x, (int) track.y, (int) track.width,
                            (int) track.height, frame_number, track.score, "uncivilized_pet_keeping"});
                        write1_flag = true;
                        dog_count_dict.push_back(track_id);
                    }
                }

                // 判断是否乱停乱放（汽车和摩托）
                if (label == 2 || label == 3) {
                    if (problem_frames_no_park_dict.find(track_id) == problem_frames_no_park_dict.end()) {
                        problem_frames_no_park_dict[track_id] = {{frame_number, x1, y1, x2, y2, label, track_id}};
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
                            // 检测到超过十五分钟违停
                            problem_frames_no_park_dict[track_id].push_back(
                                {frame_number, x1, y1, x2, y2, label, track_id});
                            // 记录报警
                            ans.problem_parking.push_back(boxes{(int) track.x, (int) track.y, (int) track.width,
                                (int) track.height, frame_number, track.score, "problem_parking"});
                            write1_flag = true;
                            // 移出停车列表
                            problem_frames_no_park_dict.erase(track_id);
                        } else if (!distance_interval) {
                            // 判断出已动，移出停车列表
                            problem_frames_no_park_dict.erase(track_id);
                        } else if (time_interval < 15) {
                            // 还不够15分钟
                            problem_frames_no_park_dict[track_id].push_back(
                                {frame_number, x1, y1, x2, y2, label, track_id});
                        }
                    }
                }

                // 判断是否乱停乱放（占道经营）
                if (std::find(Occupy_road_labels.begin(), Occupy_road_labels.end(), label)
                    != Occupy_road_labels.end()) {
                    if (problem_frames_Occupy_road_dict.find(track_id) == problem_frames_Occupy_road_dict.end()) {
                        problem_frames_Occupy_road_dict[track_id] = {{frame_number, x1, y1, x2, y2, label, track_id}};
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
                            problem_frames_Occupy_road_dict[track_id].push_back(
                                {frame_number, x1, y1, x2, y2, label, track_id});
                            // 记录报警
                            ans.problem_occupy_road.push_back(boxes{(int) track.x, (int) track.y, (int) track.width,
                                (int) track.height, frame_number, track.score, Occupy_road_labels_name[label - 14]});
                            write1_flag = true;
                            // 移出占道经营 列表
                            problem_frames_Occupy_road_dict.erase(track_id);
                        } else if (time_interval < 15) {
                            // 判断出已动，移出停车列表
                            problem_frames_Occupy_road_dict.erase(track_id);
                        }
                    }
                }

                // 判断是否礼让行人
                if (label == 0) {
                    if (target_man_positions.find(track_id) == target_man_positions.end()) {
                        target_man_positions[track_id] = {};
                    }
                    // 处理目标
                    cv::Point current_position(center_x, center_y);
                    // 这里的 angle 是画面中人物出现的第一个位置的中心点和当前位置中心点产生的角度
                    double angle = process_target(
                        track_id, current_position, time_difference, target_man_positions, velocity_threshold);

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
                        //for (const auto& car_data : list_bboxs) {
                            for (const auto& car_data : tracks) {
                            if (car_data.class_id == 2) {
                                // 车辆的中心点坐标
                                int car_center_x = car_data.x + (car_data.width / 2);
                                int car_center_y = car_data.y + (car_data.height / 2);
                                pointline(car_center_y, car_center_x);
                                // 车辆的中心点在蓝色或黄色斑马线区域内，并且是绿灯状态
                                if ((polygon_mask_blue.at<uchar>(car_center_y, car_center_x)
                                        || polygon_mask_yellow.at<uchar>(car_center_y, car_center_x))
                                    && green_now) {
                                    // 检测矩形与圆形是否相交 人车相交
                                    bool intersection = check_intersection(
                                        cv::Rect(car_data.x, car_data.y, car_data.width, car_data.height),
                                            current_position, (x2 - x1) * 1.0, angle_range);

                                    if (intersection) {
                                        //int track_id_car = car_data.track_id; // 车辆id
                                        //std::cout << "发现行人周围有车辆" << track_id_car << std::endl;
                                        // 记录报警
                                        ans.problem_car.push_back(
                                            boxes{(int) car_data.x, (int) car_data.y, (int) car_data.width,
                                                (int) car_data.height, frame_number, car_data.score, "incivility_car"});
                                        write1_flag = true;
                                    }
                                }
                            }
                        }
                    }
                }

                // 判断目标是否进入斑马线区域
                // 如果目标未在 `cross_count_once` 列表中，并且目标位于蓝色或黄色斑马线区域内
                if (cross_count_once.find(track_id) == cross_count_once.end()
                    && (polygon_mask_blue.at<uchar>(center_y, center_x)
                        || polygon_mask_yellow.at<uchar>(center_y, center_x) )) {
                    if (label == 0) {
                        cross_count_once.insert(track_id); // 将该行人的 track_id 添加到 `cross_count_once` 列表中
                        cv::Point current_position = cv::Point(center_x, center_y); // 获取当前行人的中心点坐标
                        std::pair<int, int> angle_range(0, 180);
                        bool intersection = false;
                        for (const auto& person_data : tracks) {
                            if (person_data.class_id == 1) { // 自行车
                                int track_id_person = person_data.track_id;
                                // 如果相交，说明该行人其实是骑车人
                                intersection = check_intersection(
                                    cv::Rect(person_data.x, person_data.y, person_data.width, person_data.height),
                                    current_position, (x2 - x1), angle_range);
                            }
                            if (intersection) {
                                // 人骑着自行车不放在这个分类里
                                break;
                            }
                        }
                        if (!intersection) {
                            person_cross_count++;
                        }
                    }
                    else if (label == 1 || label == 3) { //自行车 摩托
                        bicycle_cross_count++;
                        cross_count_once.insert(track_id);
                    }
                    else if (label == 2 || label == 4 || label == 6) { //汽车 巴士 卡车
                        car_cross_count++;
                        cross_count_once.insert(track_id);
                    }
                }

                // 记录绿灯时通过的目标
                if ((polygon_mask_blue.at<uchar>(center_y, center_x)  && green_now)
                    || (polygon_mask_blue.at<uchar>(center_y, center_x) && green_now)) {
                     green_cross[track_id] = frame_number;
                 }

                // 记录红灯时通过的目标
                 if (polygon_mask_blue.at<uchar>(center_y, center_x) && red_now) {
                     // 人 自行车 汽车 摩托 巴士 卡车
                     if (label == 0 || label == 2 || label == 1 || label == 3 || label == 4 || label == 6) {
                        crossed_top[track_id] = true;
                        down_count++;
                        counted_track_top_ids[track_id] = frame_number;
                        if (problem_frames_dict.find(track_id) == problem_frames_dict.end()) {
                            problem_frames_dict[track_id] = std::vector<ProblemFrame>{};
                        }
                        problem_frames_dict[track_id].emplace_back(
                            ProblemFrame{frame_number, x1, y1, x2, y2, label, track_id});
                     }
                 } 
                 else if (polygon_mask_yellow.at<uchar>(center_y, center_x) && red_now) {
                     if (label == 0 || label == 1 || label == 4 || label == 6) {
                        crossed_bottom[track_id] = true;
                        up_count++;
                        counted_track_bot_ids[track_id] = frame_number; // 记录已经计数过的上行track_id
                        if (problem_frames_dict.find(track_id) == problem_frames_dict.end()) {
                            problem_frames_dict[track_id] = std::vector<ProblemFrame>{};
                        }
                        problem_frames_dict[track_id].emplace_back(
                            ProblemFrame{frame_number, x1, y1, x2, y2, label, track_id});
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
                            else {
                                ; // 只要走过绿灯就不行
                            }

                        } else {
                            if (std::abs(counted_track_bot_ids[id] - counted_track_top_ids[id]) <= 160) {
                                //如果同时通过了最高端和最低端，则判定为闯红灯
                                //problem_frames.emplace_back(frame_number, x1, y1, x2, y2, label, id);
                                ans.problem_cross.push_back(boxes{(int) track.x, (int) track.y, (int) track.width,
                                    (int) track.height, frame_number, track.score, "problem_cross"});
                                write2_flag = true;
                                //std::cout << "track_id " << track_id << "\n";
                                if (problem_frames_dict.find(id) == problem_frames_dict.end()) {
                                    problem_frames_dict[id] = std::vector<ProblemFrame>{};
                                }
                                problem_frames_dict[id].emplace_back(
                                    ProblemFrame{frame_number, x1, y1, x2, y2, label, track_id});
                                counted_track_ids.insert(id);
                            }
                        }
                     }
                 }
            }
            //auto end = std::chrono::high_resolution_clock::now(); // 记录结束时间
            //auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();// 计算耗时（毫秒）
            //std::cout << "函数耗时: " << duration << " 毫秒" << std::endl;

            //std::cout << ans.garbage_0.size() << "  garbage_0.size\n";
            //std::cout << ans.garbage_1.size() << "  garbage_1.size\n";
            //std::cout << ans.garbage_2.size() << "  garbage_2.size\n";
            //std::cout << ans.garbage_3.size() << "  garbage_3.size\n";
            //std::cout << ans.problem_pet.size() << "  problem_pet.size\n";
            //std::cout << ans.problem_parking.size() << "  problem_parking.size\n";
            //std::cout << ans.problem_occupy_road.size() << "  problem_occupy_road.size\n";
            //std::cout << ans.problem_car.size() << "  problem_car.size\n";
            //std::cout << ans.problem_cross.size() << "  problem_cross.size\n"
            //          << "-------------------\n\n";
        }
        std::cout << "over ----\n";

        // 释放资源
        capture.release();
        worker.join();
        return ans;
    }

private:
    int shape_width = 1920;
    int shape_height = 1080;

    // 定义结构体，用于存储目标检测结果
    struct BBox {
        int x1, y1, x2, y2;
        int label;
        float score;
        int track_id;
    };

    // 定义结构体，用于存储违规帧信息
    struct ProblemFrame {
        int frame_number;
        int x1, y1, x2, y2;
        int label;
        int track_id;
    };

    // 越界处理
    void pointline(int& y, int& x) {
        x = std::max(0, x);
        y = std::max(0, y);
        x = std::min(x, shape_width-1);
        y = std::min(y, shape_height-1);
    }

    // 检测矩形与圆形是否相交
    bool check_intersection(cv::Rect rect, cv::Point center, int radius, std::pair<int, int> angle_range) {
        // 计算矩形中心点
        double rect_center_x = rect.x + rect.width / 2.0;
        double rect_center_y = rect.y + rect.height / 2.0;

        // 计算矩形中心点与圆心的距离
        double dx       = rect_center_x - center.x;
        double dy       = rect_center_y - center.y;
        double distance = std::sqrt(dx * dx + dy * dy);

        // 判断距离是否在半径范围内
        if (distance <= radius) {
            // 计算角度（弧度制）
            double angle = std::atan2(dy, dx) * 180 / M_PI; // 转换为角度制
            // 将角度范围归一化到 [0, 360)
            if (angle < 0)
                angle += 360;
            // 判断角度是否在指定范围内
            if (angle >= angle_range.first && angle <= angle_range.second) {
                return true;
            }
        }
        return false;
    }

    // 计算欧几里得距离
    double euclidean_distance(cv::Point point1, cv::Point point2) {
        double dx = point2.x - point1.x;
        double dy = point2.y - point1.y;
        return std::sqrt(dx * dx + dy * dy);
    }

    // 判断两点之间的距离是否在误差范围内
    bool within_error_range(cv::Point new_point, cv::Point old_point, int error) {
        double distance = euclidean_distance(new_point, old_point);
        return distance <= error;
    }

    // 计算速度
    double calculate_velocity(
        const cv::Point& current_position, const cv::Point& last_position, double time_difference) {
        if (time_difference == 0)
            return 0.0; // 避免除以 0
        double distance = euclidean_distance(current_position, last_position);
        return distance / time_difference;
    }

    // 计算两点之间的角度
    double calculate_angle(const cv::Point& point1, const cv::Point& point2) {
        double delta_x   = point2.x - point1.x;
        double delta_y   = point2.y - point1.y;
        double angle_rad = std::atan2(delta_y, delta_x); // 弧度
        double angle_deg = angle_rad * 180 / M_PI; // 角度
        return angle_deg;
    }

    // 判断目标是否停止移动
    bool detect_stop(int track_id, const cv::Point& current_position, double time_difference,
        std::map<int, std::vector<ProblemFrame>>& target_man_positions, double velocity_threshold) {
        if (target_man_positions[track_id].size() < 2)
            return false;

        // 获取上一次位置
        auto last_frame = target_man_positions[track_id].back();
        cv::Point last_position((last_frame.x1 + last_frame.x2) / 2, (last_frame.y1 + last_frame.y2) / 2);

        // 计算速度
        double velocity = calculate_velocity(current_position, last_position, time_difference);

        // 判断是否停止
        if (velocity <= velocity_threshold) {
            return true;
        }
        return false;
    }

    // 更新目标的位置信息
    void update_target_position(int track_id, const cv::Point& current_position,
        std::map<int, std::vector<ProblemFrame>>& target_man_positions) {
        // 假设目标框的宽度和高度为固定值
        int width = 10, height = 10;
        target_man_positions[track_id].push_back({0, current_position.x - width / 2, current_position.y - height / 2,
            current_position.x + width / 2, current_position.y + height / 2, 0, track_id});
    }

    // 处理目标的位置信息
    double process_target(int track_id, const cv::Point& current_position, double time_difference,
        std::map<int, std::vector<ProblemFrame>>& target_man_positions, double velocity_threshold) {
        double angle = 0.0;

        // 判断目标是否停止移动
        if (detect_stop(track_id, current_position, time_difference, target_man_positions, velocity_threshold)) {
            // 计算移动角度
            auto first_frame = target_man_positions[track_id].front();
            cv::Point first_position((first_frame.x1 + first_frame.x2) / 2, (first_frame.y1 + first_frame.y2) / 2);
            angle = calculate_angle(first_position, current_position);
        }

        // 更新目标的位置信息
        update_target_position(track_id, current_position, target_man_positions);

        return angle;
    }

    // 创建多边形掩码
    cv::Mat create_polygon_mask(cv::Size shape, const vector<cv::Point>& list_pts_blue) {
        // 创建一个全零矩阵
        cv::Mat mask_image_temp = cv::Mat::zeros(shape, CV_8UC1);

        // 将点列表转换为 OpenCV 的 Point 数组
        vector<vector<cv::Point>> polygons = {list_pts_blue};

        // 填充多边形区域为 1
        fillPoly(mask_image_temp, polygons, cv::Scalar(255));

        //// 增加一个通道维度
        //cv::Mat polygon_blue_value;
        //mask_image_temp.convertTo(polygon_blue_value, CV_8UC1);

        return mask_image_temp;
    }
    
    // 计算最小外接矩形
    cv::Rect min_bounding_box(const vector<cv::Point>& points) {
        int min_x = INT_MAX, min_y = INT_MAX;
        int max_x = INT_MIN, max_y = INT_MIN;

        for (const auto& pt : points) {
            min_x = min(min_x, pt.x);
            min_y = min(min_y, pt.y);
            max_x = max(max_x, pt.x);
            max_y = max(max_y, pt.y);
        }

        return cv::Rect(min_x, min_y, max_x - min_x, max_y - min_y);
    }

    // 计算扩展矩形的四个角
    vector<cv::Point> calculate_corners(const cv::Rect& bbox) {
        return {
            cv::Point(bbox.x, bbox.y), // 左上
            cv::Point(bbox.x + bbox.width, bbox.y), // 右上
            cv::Point(bbox.x + bbox.width, bbox.y + bbox.height), // 右下
            cv::Point(bbox.x, bbox.y + bbox.height) // 左下
        };
    }

    void crop_box(const vector<cv::Point>& list_pts_blue, const string& direction, vector<cv::Point>& upper_half,
        vector<cv::Point>& lower_half) {
        if (direction == "east" || direction == "west") {
            // 计算中心点
            double center_x = 0, center_y = 0;
            for (const auto& pt : list_pts_blue) {
                center_x += pt.x;
                center_y += pt.y;
            }
            center_x /= list_pts_blue.size();
            center_y /= list_pts_blue.size();

            // 找到与中心线交叉的点
            vector<cv::Point> cut_points;
            for (size_t i = 0; i < list_pts_blue.size() - 1; ++i) {
                if ((list_pts_blue[i].x - center_x) * (list_pts_blue[i + 1].x - center_x) < 0) {
                    double ratio = (center_x - list_pts_blue[i].x) / (list_pts_blue[i + 1].x - list_pts_blue[i].x);
                    double cut_y = list_pts_blue[i].y + ratio * (list_pts_blue[i + 1].y - list_pts_blue[i].y);
                    cut_points.push_back(cv::Point(center_x, cut_y));
                }
            }

            // 分割图形
            vector<cv::Point> left_part, right_part;
            for (const auto& pt : list_pts_blue) {
                if (pt.x <= center_x)
                    left_part.push_back(pt);
                if (pt.x >= center_x)
                    right_part.push_back(pt);
            }

            // 添加交点，确保封闭
            left_part.insert(left_part.end(), cut_points.begin(), cut_points.end());
            right_part.insert(right_part.end(), cut_points.begin(), cut_points.end());

            // 排序，使每个部分形成封闭多边形
            sort(left_part.begin(), left_part.end(),
                [](const cv::Point& a, const cv::Point& b) { return a.y == b.y ? a.x < b.x : a.y < b.y; });
            sort(right_part.begin(), right_part.end(),
                [](const cv::Point& a, const cv::Point& b) { return a.y == b.y ? a.x < b.x : a.y < b.y; });

            // 确保封闭
            if (left_part.front() != left_part.back())
                left_part.push_back(left_part.front());
            if (right_part.front() != right_part.back())
                right_part.push_back(right_part.front());

            // 获取矩形参数
            cv::Rect left_bbox  = min_bounding_box(left_part);
            cv::Rect right_bbox = min_bounding_box(right_part);

            // 计算合并后的矩形
            int overall_min_y = min(left_bbox.y, right_bbox.y);
            int overall_max_y = max(left_bbox.y + left_bbox.height, right_bbox.y + right_bbox.height);
            int overall_min_x = min(left_bbox.x, right_bbox.x);
            int overall_max_x = max(left_bbox.x + left_bbox.width, right_bbox.x + right_bbox.width);

            // 扩展矩形到统一高度
            int expanded_bbox_height = overall_max_y - overall_min_y;
            cv::Rect expanded_left_bbox(left_bbox.x, overall_min_y, left_bbox.width, expanded_bbox_height);
            cv::Rect expanded_right_bbox(right_bbox.x, overall_min_y, right_bbox.width, expanded_bbox_height);

            // 计算扩展矩形的角
            upper_half = calculate_corners(expanded_left_bbox);
            lower_half = calculate_corners(expanded_right_bbox);
        }
        else if (direction == "north" || direction == "south") {
            // 计算中心点
            double center_x = 0, center_y = 0;
            for (const auto& pt : list_pts_blue) {
                center_x += pt.x;
                center_y += pt.y;
            }
            center_x /= list_pts_blue.size();
            center_y /= list_pts_blue.size();

            // 找到与中心线交叉的点
            vector<cv::Point> cut_points;
            for (size_t i = 0; i < list_pts_blue.size() - 1; ++i) {
                if ((list_pts_blue[i].y - center_y) * (list_pts_blue[i + 1].y - center_y) < 0) {
                    double ratio = (center_y - list_pts_blue[i].y) / (list_pts_blue[i + 1].y - list_pts_blue[i].y);
                    double cut_x = list_pts_blue[i].x + ratio * (list_pts_blue[i + 1].x - list_pts_blue[i].x);
                    cut_points.push_back(cv::Point(cut_x, center_y));
                }
            }

            // 分割图形
            vector<cv::Point> upper_part, lower_part;
            for (const auto& pt : list_pts_blue) {
                if (pt.y <= center_y)
                    upper_part.push_back(pt);
                if (pt.y >= center_y)
                    lower_part.push_back(pt);
            }

            // 添加交点，确保封闭
            upper_part.insert(upper_part.end(), cut_points.begin(), cut_points.end());
            lower_part.insert(lower_part.end(), cut_points.begin(), cut_points.end());

            // 排序，使每个部分形成封闭多边形
            sort(upper_part.begin(), upper_part.end(),
                [](const cv::Point& a, const cv::Point& b) { return a.x == b.x ? a.y < b.y : a.x < b.x; });
            sort(lower_part.begin(), lower_part.end(),
                [](const cv::Point& a, const cv::Point& b) { return a.x == b.x ? a.y < b.y : a.x < b.x; });

            // 确保封闭
            if (upper_part.front() != upper_part.back())
                upper_part.push_back(upper_part.front());
            if (lower_part.front() != lower_part.back())
                lower_part.push_back(lower_part.front());

            // 获取矩形参数
            cv::Rect upper_bbox = min_bounding_box(upper_part);
            cv::Rect lower_bbox = min_bounding_box(lower_part);

            // 计算合并后的矩形
            int overall_min_x = min(upper_bbox.x, lower_bbox.x);
            int overall_max_x = max(upper_bbox.x + upper_bbox.width, lower_bbox.x + lower_bbox.width);
            int overall_min_y = min(upper_bbox.y, lower_bbox.y);
            int overall_max_y = max(upper_bbox.y + upper_bbox.height, lower_bbox.y + lower_bbox.height);

            // 扩展矩形到统一宽度
            int expanded_bbox_width = overall_max_x - overall_min_x;
            cv::Rect expanded_upper_bbox(overall_min_x, upper_bbox.y, expanded_bbox_width, upper_bbox.height);
            cv::Rect expanded_lower_bbox(overall_min_x, lower_bbox.y, expanded_bbox_width, lower_bbox.height);

            // 计算扩展矩形的角
            upper_half = calculate_corners(expanded_upper_bbox);
            lower_half = calculate_corners(expanded_lower_bbox);
        }
    }
    
    std::string modifyVideoName(const std::string& path) {
        // 从路径中提取文件名
        std::filesystem::path filePath(path);
        std::string fileName = filePath.filename().string();

        // 将文件名中的“.”替换为“_”
        size_t lastDotPos = fileName.find_last_of('.');
        if (lastDotPos != std::string::npos) {
            fileName.replace(lastDotPos, 1, "_");
        }

        return fileName;
    }

    void inline draw_info_results(cv::Mat& frame_temp, std::vector<boxes> list, int frame_number) {
        for (int i = list.size() - 1; i >= 0 && list[i].index == frame_number; i--) {
            auto& val = list[i];
            cv::rectangle(frame_temp, cv::Point(val.x, val.y), cv::Point(val.x + val.width, val.y + val.height),
                cv::Scalar(0, 0, 255), 1);
            cv::putText(frame_temp, val.label, cv::Point(val.x, val.y - 10), cv::FONT_HERSHEY_SIMPLEX, 0.5,
                cv::Scalar(0, 0, 255), 0.5);
        }
    }
};


info_results video_detect_api::inference(const std::string& video_path, const std::vector<cv::Point>& list_pts_blue,
    bool display_tracks, const std::string& position_ns, bool draw_box, const std::vector<cv::Point>& park_box,
    const std::vector<cv::Point>& traffic_light_box, const std::vector<std::string>& algorithm_list) {
    if (impl_ == nullptr)
        throw std::runtime_error{"You need to create a new object !\n"};
    return impl_->inference(
        video_path, list_pts_blue, display_tracks, position_ns, draw_box, park_box, traffic_light_box, algorithm_list);
}
