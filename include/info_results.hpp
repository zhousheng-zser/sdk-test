#pragma once

#include <vector>
#include <string>
struct boxes {
    int x;
    int y;
    int width;
    int height;
    int index; //第几帧
    float score;
    std::string label;
};

// 检测信息
struct info_results {

    // 垃圾检测大类
    std::vector<boxes> garbage_0;//垃圾
    std::vector<boxes> garbage_1;//吐痰
    std::vector<boxes> garbage_2;//积水
    std::vector<boxes> garbage_3;//小广告
    // 违规行为
    std::vector<boxes> problem_pet; // 不文明养宠
    std::vector<boxes> problem_parking; // 乱停乱放_车辆及非机动车
    std::vector<boxes> problem_occupy_road; // 乱停乱放_占道经营
    std::vector<boxes> problem_car; // 礼让行人
    std::vector<boxes> problem_cross; // 闯红灯
};
