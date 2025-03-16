#pragma once
#include <vector>
#include <string>

struct frame_info {
    int x1;
    int x2;
    int y1;
    int y2;
    std::string category;
    float score;
    std::string track_id;
};
struct object_and_feature {
    int index; // µÚ¼¸Ö¡
    std::vector<frame_info> info;
};