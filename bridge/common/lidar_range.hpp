#pragma once
// The LiDAR range image of /ets2/lidar/<name>/range (sensor_msgs/Image 16UC1) and
// /ets2/lidar/<name>/range/compressed (sensor_msgs/CompressedImage), written by the relay and read by
// the occupancy node and apps/learn/bev/lidar_range.py: the range of each beam in whole centimetres,
// rows and columns as in /points, kLidarNoRange without a return.
// The compressed data is lossless and the same size: per row, the modular 16-bit difference to the
// previous column (the first to 0), ZigZag-mapped, then all low bytes followed by all high bytes.
// Its format string is "16UC1; delta_zigzag_shuffle;<rows>x<columns>".
#include <charconv>
#include <cmath>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace bridge {
inline constexpr uint16_t kLidarNoRange=65535;
inline constexpr std::string_view kLidarRangeCompressedPrefix="16UC1; delta_zigzag_shuffle;";

inline uint16_t lidar_range_cm(float range_m) {
    const double cm=std::round(double(range_m)*100);
    return std::isfinite(cm) && cm>=0 && cm<kLidarNoRange?static_cast<uint16_t>(cm):kLidarNoRange;
}

struct LidarRangeShape {uint32_t rows=0,columns=0;size_t count() const {return size_t(rows)*columns;}};

inline std::string lidar_range_compressed_format(LidarRangeShape shape) {
    return std::string(kLidarRangeCompressedPrefix)+std::to_string(shape.rows)+"x"+std::to_string(shape.columns);
}
inline std::optional<LidarRangeShape> parse_lidar_range_compressed_format(std::string_view format) {
    if(!format.starts_with(kLidarRangeCompressedPrefix)) return std::nullopt;
    format.remove_prefix(kLidarRangeCompressedPrefix.size());
    LidarRangeShape shape;
    const auto* end=format.data()+format.size();
    const auto rows=std::from_chars(format.data(),end,shape.rows);
    if(rows.ec!=std::errc{} || rows.ptr==end || *rows.ptr!='x') return std::nullopt;
    const auto columns=std::from_chars(rows.ptr+1,end,shape.columns);
    if(columns.ec!=std::errc{} || columns.ptr!=end || shape.rows==0 || shape.columns==0) return std::nullopt;
    return shape;
}

// out holds 2 * cm.size() bytes; cm is rows x columns.
inline void encode_lidar_range_delta_shuffle(std::span<const uint16_t> cm,uint32_t rows,uint32_t columns,uint8_t* out) {
    const size_t count=size_t(rows)*columns;
    uint8_t* lo=out;uint8_t* hi=out+count;
    for(uint32_t r=0;r<rows;++r) {
        uint16_t prev=0;
        for(uint32_t c=0;c<columns;++c) {
            const size_t idx=size_t(r)*columns+c;
            const uint16_t cur=cm[idx];
            const int16_t d=static_cast<int16_t>(static_cast<uint16_t>(cur-prev));
            const uint16_t z=static_cast<uint16_t>((static_cast<uint16_t>(d)<<1)^static_cast<uint16_t>(d>>15));
            lo[idx]=static_cast<uint8_t>(z&0xFFu);
            hi[idx]=static_cast<uint8_t>(z>>8);
            prev=cur;
        }
    }
}

// False when data is not 2 * rows * columns bytes.
[[nodiscard]] inline bool decode_lidar_range_delta_shuffle(std::span<const uint8_t> data,LidarRangeShape shape,std::vector<uint16_t>& cm) {
    const size_t count=shape.count();
    if(data.size()!=2*count) return false;
    cm.resize(count);
    const uint8_t* lo=data.data();const uint8_t* hi=lo+count;
    for(uint32_t r=0;r<shape.rows;++r) {
        uint16_t value=0;
        for(uint32_t c=0;c<shape.columns;++c) {
            const size_t idx=size_t(r)*shape.columns+c;
            const uint16_t z=static_cast<uint16_t>(lo[idx]|(uint16_t(hi[idx])<<8));
            value=static_cast<uint16_t>(value+static_cast<uint16_t>((z>>1)^static_cast<uint16_t>(0u-(z&1u))));
            cm[idx]=value;
        }
    }
    return true;
}
}
