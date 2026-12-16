/// 검증 수준: 구성요소 시험
// LiDAR inputs of the occupancy node (perception/lidar_input.hpp) on the relay's recorded bytes
// (test/data/make_lidar_fixtures.py): the range image decoded as the Python reader decodes it, and
// range image plus beam table giving the recorded cloud's points.
#include "perception/lidar_input.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iterator>
#include <limits>
#include <numeric>
#include <string>
#include <vector>

namespace {
std::vector<uint8_t> bytes_of(const std::string& name) {
    std::ifstream file(std::string(ETS2_TEST_DATA)+"/"+name,std::ios::binary);
    return {std::istreambuf_iterator<char>(file),std::istreambuf_iterator<char>()};
}
nlohmann::json json_of(const std::string& name) {std::ifstream file(std::string(ETS2_TEST_DATA)+"/"+name);return nlohmann::json::parse(file);}
template<class Message>
Message recorded(const std::string& name) {
    const auto data=bytes_of(name);
    rclcpp::SerializedMessage serialized(data.size());
    auto& raw=serialized.get_rcl_serialized_message();
    std::copy(data.begin(),data.end(),raw.buffer);raw.buffer_length=data.size();
    Message message;
    rclcpp::Serialization<Message>().deserialize_message(&serialized,&message);
    return message;
}
// The occupancy node's two inputs for the cloud of make_lidar_fixtures.py.
struct PointsCase {perception::BeamTable beams;perception::RangeImage image;nlohmann::json expected;};
PointsCase points_case() {
    const auto beams=perception::beam_table(recorded<sensor_msgs::msg::PointCloud2>("lidar-L_F-beams.cdr"));
    sensor_msgs::msg::CompressedImage compressed;
    const auto expected=json_of("lidar-L_F-points.json");
    compressed.format=expected.at("format").get<std::string>();compressed.data=bytes_of("lidar-L_F-points.range");
    const auto image=perception::range_image(compressed);
    EXPECT_TRUE(beams && image);
    return {beams.value_or(perception::BeamTable{}),image.value_or(perception::RangeImage{}),expected};
}
}

/// @brief 기록된 광선 방향 배열을 단위벡터와 대조
TEST(LidarInput,RecordedBeamTable) {
    const auto table=perception::beam_table(recorded<sensor_msgs::msg::PointCloud2>("lidar-L_F-beams.cdr"));
    ASSERT_TRUE(table);
    EXPECT_EQ(table->shape.rows,71u);EXPECT_EQ(table->shape.columns,601u);
    ASSERT_EQ(table->directions.size(),71u*601u);
    for(const auto& d:table->directions) ASSERT_NEAR(std::hypot(d[0],d[1],d[2]),1,1e-6);
}

/// @brief 압축 거리 영상을 Python 해석 결과와 대조
TEST(LidarInput,RecordedCompressedRangeAsThePythonReaderDecodesIt) {
    const auto message=recorded<sensor_msgs::msg::CompressedImage>("lidar-L_F-range-compressed.cdr");
    const auto expected=json_of("lidar-L_F-range-compressed.json");
    EXPECT_EQ(message.format,expected.at("format").get<std::string>());
    const auto image=perception::range_image(message);
    ASSERT_TRUE(image);
    ASSERT_EQ(image->shape.rows,expected.at("row_sums").size());
    EXPECT_EQ(std::count(image->cm.begin(),image->cm.end(),bridge::kLidarNoRange),expected.at("no_range").get<long long>());
    for(uint32_t row=0;row<image->shape.rows;++row) {
        const auto begin=image->cm.begin()+ptrdiff_t(row)*image->shape.columns;
        EXPECT_EQ(std::accumulate(begin,begin+image->shape.columns,uint64_t{0}),expected.at("row_sums")[row].get<uint64_t>())<<"row "<<row;
    }
    // The same image as the relay's /range (16UC1, little-endian) reads the same.
    sensor_msgs::msg::Image raw;
    raw.height=image->shape.rows;raw.width=image->shape.columns;raw.encoding="16UC1";raw.step=raw.width*2;
    for(const auto cm:image->cm) {raw.data.push_back(uint8_t(cm&0xFF));raw.data.push_back(uint8_t(cm>>8));}
    const auto again=perception::range_image(raw);
    ASSERT_TRUE(again);EXPECT_EQ(again->cm,image->cm);
}

/// @brief 거리와 광선 방향에서 기록 점군 복원
TEST(LidarInput,RangeAndBeamsGiveTheRecordedPoints) {
    const auto [beams,image,expected]=points_case();
    std::vector<perception::SensorPoint> points;
    ASSERT_TRUE(perception::range_points(image,beams,points));
    // Every return of the cloud and nothing else: its other beams are NaN.
    ASSERT_EQ(points.size(),expected.at("returned").get<size_t>());
    // The returned beams in order: the k-th returned beam is points[k]; the samples give beam indices.
    std::vector<size_t> returned_index;
    for(size_t i=0;i<image.cm.size();++i) if(image.cm[i]!=bridge::kLidarNoRange) returned_index.push_back(i);
    size_t k=0;
    for(const auto& sample:expected.at("samples")) {
        const auto beam=sample.at(0).get<size_t>();
        while(k<returned_index.size() && returned_index[k]<beam) ++k;
        ASSERT_LT(k,returned_index.size());ASSERT_EQ(returned_index[k],beam);
        // Whole centimetres: half a centimetre along the beam, plus float rounding at up to 240 m.
        for(size_t axis=0;axis<3;++axis)
            EXPECT_NEAR(points[k][axis],sample.at(1+axis).get<double>(),.005+1e-4)<<"beam "<<beam<<" axis "<<axis;
    }
}

/// @brief 서로 맞지 않는 광선과 거리 배열 거부
TEST(LidarInput,ShapesMustAgree) {
    auto [beams,image,expected]=points_case();
    std::vector<perception::SensorPoint> points;
    beams.shape.rows=64;
    EXPECT_FALSE(perception::range_points(image,beams,points));
    sensor_msgs::msg::CompressedImage wrong;
    wrong.format="16UC1; delta_zigzag_shuffle;71x600";wrong.data=bytes_of("lidar-L_F-points.range");
    EXPECT_FALSE(perception::range_image(wrong));          // 2 x 71 x 600 bytes expected
    wrong.format="16UC1; png;71x601";
    EXPECT_FALSE(perception::range_image(wrong));
    wrong.format="16UC1; delta_zigzag_shuffle;71x";
    EXPECT_FALSE(perception::range_image(wrong));
}

/// @brief 반사점이 없는 값과 행 패딩을 점군에서 제외
TEST(LidarInput,CloudPointsSkipNoReturnAndRowPadding) {
    // 2 x 2 cloud, x y z float32 at 0 4 8 of a 16-byte point, rows padded to 40 bytes; one NaN.
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.height=2;cloud.width=2;cloud.point_step=16;cloud.row_step=40;
    for(const auto& [name,offset]:{std::pair{"x",0u},std::pair{"y",4u},std::pair{"z",8u}}) {
        sensor_msgs::msg::PointField f;f.name=name;f.offset=offset;f.datatype=sensor_msgs::msg::PointField::FLOAT32;f.count=1;cloud.fields.push_back(f);
    }
    cloud.data.assign(80,0xEE);
    const float nan=std::numeric_limits<float>::quiet_NaN();
    const float values[4][3]{{1,2,3},{nan,nan,nan},{4,5,6},{7,8,9}};
    for(size_t i=0;i<4;++i) std::memcpy(cloud.data.data()+(i/2)*40+(i%2)*16,values[i],12);
    std::vector<perception::SensorPoint> points;
    ASSERT_TRUE(perception::cloud_points(cloud,points));
    ASSERT_EQ(points.size(),3u);
    EXPECT_EQ(points[0],(perception::SensorPoint{1,2,3}));EXPECT_EQ(points[1],(perception::SensorPoint{4,5,6}));EXPECT_EQ(points[2],(perception::SensorPoint{7,8,9}));
    cloud.data.resize(79);
    EXPECT_FALSE(perception::cloud_points(cloud,points));
}
