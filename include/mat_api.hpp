#pragma once
#include <string_view>
#include <string>
#include <vector>
#include <memory>
#include <span>
#include "compat.hpp"

typedef unsigned char uchar;
const int IMG_2K               = 2048 * 1080;
const int IMG_4K               = 3840 * 2160;
const int IMG_Full_Aperture_4K = 4096 * 3112;

    // 图片旋转角度枚举
    enum image_rotation_type { DEG90 = 0, DEG180 = 1, DEG270 = 2 };

    class img_api {
    public:
        API(API) img_api();
        API(API) img_api(std::string path, int limit = IMG_Full_Aperture_4K);
        API(API) img_api(std::span<const uchar> bgr_data, int cols, int rows, int limit = IMG_Full_Aperture_4K, bool ref = false);
        API(API) img_api(std::vector<uchar>& buffer, int limit = IMG_Full_Aperture_4K);
        API(API) img_api(unsigned char* yuv_data, int cols, int rows, int limit = IMG_Full_Aperture_4K);
        API(API) ~img_api();
        API(API) img_api(const img_api&);
        API(API) img_api(img_api&&) noexcept;
        API(API) img_api& operator=(const img_api&);
        API(API) img_api& operator=(img_api&&) noexcept;
        API(API) int get_rows() const; // 获取图片高
        API(API) int get_cols() const; // 获取图片宽
        API(API) const uchar* get_data() const; // 获取图片data
        API(API) size_t get_data_len() const; // 获取data长度
        API(API) std::string get_type() const; // 获取图片类型
        API(API) bool get_infrared_status() const; // 是否是红外图片
        API(API) bool rotate(int deg); // 旋转图片
        API(API) std::vector<uchar> cropped(int x1, int x2, int y1, int y2) const; // 裁剪
        API(API) bool write(const std::string& path) const; // 保存图片到本地
        API(API) const uchar* get_row_ptr(int val) const; // 获取图片第val行指针

    private:
        class impl;
        std::shared_ptr<impl> impl_;
    };