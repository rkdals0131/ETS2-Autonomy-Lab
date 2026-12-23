#pragma once
// 게임 지도의 고정 물체: research/map_objects/extract --mesh가 쓴 삼각형 (형식은 StaticMesh.cs).
// 가상 라이다의 광선과 차체 접촉이 같은 삼각형을 쓴다. 좌표는 ROS world, 단위는 m.
#include "city/box.hpp"
#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace city {

class StaticWorld {
public:
    enum class Layer:std::uint8_t {Opaque,Porous,Proxy};
    struct Object {std::string source,uid,name;Layer layer=Layer::Opaque;bool solid=false,dynamic=false;std::uint32_t first=0,count=0;};
    using Vec=std::array<float,3>;

    static std::shared_ptr<const StaticWorld> load(const std::string& file);
    // 같은 파일을 쓰는 주행끼리 하나를 나눠 쓴다. 마지막 주행이 끝나면 해제한다.
    static std::shared_ptr<const StaticWorld> shared(const std::string& file);
    StaticWorld(std::array<double,3> origin,std::vector<Object> objects,std::vector<float> triangles);

    // origin과 끝점은 이 지도 원점 기준이다.
    Vec local(double x,double y,double z) const {return {float(x-origin_[0]),float(y-origin_[1]),float(z-origin_[2])};}
    struct Hit {float distance;std::uint32_t object;};
    // 단위 벡터 direction으로 far 안에서 처음 만나는 보이는 면. through면 구멍 뚫린 면은 지나간다.
    std::optional<Hit> cast(const Vec& origin,const Vec& direction,float far,bool through=false) const;
    // 노면 위 low~high 높이에서 차체와 겹치는 충돌 물체 (없으면 -1). z와 slope는 차체 가운데의 노면 높이와
    // 차체 방향 기울기(tan)다. moving이면 부딪히면 밀리는 물체, 아니면 고정된 물체만 본다.
    int touches(const Box& body,double z,double slope,double low,double high,bool moving=false) const;

    const std::vector<Object>& objects() const {return objects_;}
    std::size_t triangles() const {return triangles_;}

private:
    static constexpr std::uint32_t none=0xffffffffu;
    struct Tri {Vec a,e1,e2;std::uint32_t object;};
    // 광선 하나를 상자나 삼각형 네 개와 한꺼번에 견준다. 배열의 앞 첨자는 x, y, z다.
    // child: 0 이상은 노드, 음수는 묶음 -child - 1. 빈 칸은 광선이 만날 수 없는 상자다.
    struct alignas(16) Node {float lo[3][4],hi[3][4];std::int32_t child[4];};
    struct alignas(16) Pack {float a[3][4],e1[3][4],e2[3][4];std::uint32_t object[4];};
    void build(const std::vector<Tri>& tris);
    std::array<double,3> origin_;
    std::vector<Object> objects_;
    std::vector<Node> nodes_;
    std::vector<Pack> packs_;
    std::size_t triangles_=0;
};

} // namespace city
