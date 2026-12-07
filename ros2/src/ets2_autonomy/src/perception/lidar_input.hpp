#pragma once
// LiDAR returns in the sensor frame from the relay's topics: the range image (/range, 16UC1, or
// /range/compressed) with the latched beam directions (/beams), or the full cloud (/points).
#include "lidar_range.hpp"
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <array>
#include <cmath>
#include <cstring>
#include <optional>
#include <vector>

namespace perception {
using SensorPoint=std::array<float,3>;
struct BeamTable {bridge::LidarRangeShape shape;std::vector<SensorPoint> directions;};
struct RangeImage {bridge::LidarRangeShape shape;std::vector<uint16_t> cm;};

namespace detail {
inline std::optional<std::array<uint32_t,3>> xyz_offsets(const sensor_msgs::msg::PointCloud2& m) {
    std::array<int64_t,3> offsets{-1,-1,-1};
    for(const auto& f:m.fields) {
        if(f.datatype!=sensor_msgs::msg::PointField::FLOAT32 || f.count!=1) continue;
        if(f.name=="x") offsets[0]=f.offset;else if(f.name=="y") offsets[1]=f.offset;else if(f.name=="z") offsets[2]=f.offset;
    }
    std::array<uint32_t,3> out{};
    for(size_t k=0;k<3;++k) {
        if(offsets[k]<0 || uint64_t(offsets[k])+4>m.point_step) return std::nullopt;
        out[k]=uint32_t(offsets[k]);
    }
    return out;
}
// The cloud's points row by row, or false when its layout does not fit its data. Little-endian
// clouds only (the relay writes no other).
template<class Visit>
bool each_point(const sensor_msgs::msg::PointCloud2& m,Visit visit) {
    const auto offsets=xyz_offsets(m);
    if(!offsets || m.is_bigendian || uint64_t(m.width)*m.point_step>m.row_step || uint64_t(m.row_step)*m.height>m.data.size()) return false;
    for(uint32_t row=0;row<m.height;++row) for(uint32_t column=0;column<m.width;++column) {
        const auto* point=m.data.data()+size_t(row)*m.row_step+size_t(column)*m.point_step;
        SensorPoint p;
        for(size_t k=0;k<3;++k) std::memcpy(&p[k],point+(*offsets)[k],4);
        visit(p);
    }
    return true;
}
}

inline std::optional<BeamTable> beam_table(const sensor_msgs::msg::PointCloud2& m) {
    BeamTable table{{m.height,m.width},{}};
    table.directions.reserve(table.shape.count());
    if(!detail::each_point(m,[&](const SensorPoint& p){table.directions.push_back(p);}) || table.directions.empty()) return std::nullopt;
    return table;
}

inline std::optional<RangeImage> range_image(const sensor_msgs::msg::Image& m) {
    if(m.encoding!="16UC1" || uint64_t(m.width)*2>m.step || uint64_t(m.step)*m.height>m.data.size()) return std::nullopt;
    RangeImage image{{m.height,m.width},{}};
    image.cm.resize(image.shape.count());
    for(uint32_t row=0;row<m.height;++row) for(uint32_t column=0;column<m.width;++column) {
        const auto* b=m.data.data()+size_t(row)*m.step+size_t(column)*2;
        image.cm[size_t(row)*m.width+column]=m.is_bigendian?uint16_t(b[0]<<8|b[1]):uint16_t(b[1]<<8|b[0]);
    }
    return image;
}

inline std::optional<RangeImage> range_image(const sensor_msgs::msg::CompressedImage& m) {
    const auto shape=bridge::parse_lidar_range_compressed_format(m.format);
    if(!shape) return std::nullopt;
    RangeImage image{*shape,{}};
    if(!bridge::decode_lidar_range_delta_shuffle(m.data,*shape,image.cm)) return std::nullopt;
    return image;
}

// Each returned beam's direction times its range, in metres; false when the image and the table
// differ in shape.
[[nodiscard]] inline bool range_points(const RangeImage& image,const BeamTable& beams,std::vector<SensorPoint>& out) {
    out.clear();
    if(image.shape.rows!=beams.shape.rows || image.shape.columns!=beams.shape.columns || image.cm.size()!=beams.directions.size()) return false;
    out.reserve(image.cm.size());
    for(size_t i=0;i<image.cm.size();++i) {
        if(image.cm[i]==bridge::kLidarNoRange) continue;
        const float metres=float(image.cm[i])/100.f;
        const auto& d=beams.directions[i];
        out.push_back({d[0]*metres,d[1]*metres,d[2]*metres});
    }
    return true;
}

// The cloud's points with a finite x (NaN for a beam without a return).
[[nodiscard]] inline bool cloud_points(const sensor_msgs::msg::PointCloud2& m,std::vector<SensorPoint>& out) {
    out.clear();out.reserve(size_t(m.width)*m.height);
    return detail::each_point(m,[&](const SensorPoint& p){if(std::isfinite(p[0])) out.push_back(p);});
}
}
