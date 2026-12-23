#pragma once
// The rest of a yard trajectory against the obstacles seen since it was planned. No ROS.
// YardSweep: which trajectory points' rig (tractor, trailers, chassis) covers each world cell.
// point: the index of a trajectory point (control::Trajectory::points).
#include "control/rig_model.hpp"
#include "control/trajectory.hpp"
#include "planning/yard_map.hpp"
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace planning {

struct YardContact {std::size_t point=0;double x=0,y=0;};

class YardSweep {
public:
    // margin_m: around every body. cell_m: the obstacle cells' size, world-aligned (perception/local_map.hpp).
    YardSweep(const control::Trajectory& t,const control::RigModel& m,double cell_m,double margin_m);

    // The first point after `from` at which the rig reaches one of the cells (their centres). Cells the rig
    // covers at `from` do not count until it has left them, nor does a cell without another within 0.6 m.
    std::optional<YardContact> cells(std::span<const YardXy> centres,std::size_t from) const;
    // The first point in (from, to] at which the rig overlaps the box; none when it does at `from`.
    std::optional<YardContact> box(const YardBox& b,std::size_t from,std::size_t to) const;

private:
    struct Span {std::uint32_t first,last;std::int32_t next;};   // samples
    struct Body {YardBox box;double cx,cy,radius;};
    std::size_t sample(std::size_t point) const {return point/kStride;}
    std::size_t point(std::size_t sample) const {return sample*kStride<points_?sample*kStride:points_-1;}

    static constexpr std::size_t kStride=2;                       // trajectory points per sample
    std::size_t points_=0;
    std::vector<std::vector<Body>> samples_;
    double cell_;std::int64_t i0_=0,j0_=0,nx_=0,ny_=0;
    std::vector<std::int32_t> head_;std::vector<Span> spans_;
};

} // namespace planning
