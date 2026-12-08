#pragma once
// Two lanes before a roundabout-like junction on the game's map, as map_lane_provider (build 12bd984)
// wrote them for the closed-loop simulator's drive4-town strip (prefab 2f99e818e2c7253a, ROS world
// metres, lane width 4.5 m, about every 5 m from provider s 0). The right lane (path 5) turns right
// through the prefab from s 75.16 to 121.63 (turn_deg -90) and its lane_end event (merge left) is at
// s 100.90, inside that span: its connector joins the circulating lane there. The left lane (path 4)
// is 4.49 m from the right one at s 0 and turns right through the same prefab from s 73 to 198.7.
#include <array>
#include <vector>

namespace turn_lane_end {
inline constexpr double width=4.5,lane_end_s=100.90,junction_s=75.16,junction_s_end=121.63,turn_deg=-90;
inline const std::vector<std::array<double,2>> right{
    {-6724.64,-45237.29},{-6719.25,-45239.75},{-6713.86,-45242.21},{-6708.47,-45244.66},{-6703.09,-45247.12},
    {-6697.70,-45249.58},{-6692.31,-45252.05},{-6686.93,-45254.50},{-6681.54,-45256.97},{-6676.79,-45258.82},
    {-6671.96,-45260.14},{-6667.11,-45260.98},{-6660.69,-45261.47},{-6654.39,-45261.39},{-6648.87,-45261.43},
    {-6643.12,-45262.03},{-6637.47,-45263.24},{-6632.59,-45266.14},{-6629.39,-45271.08},{-6627.55,-45276.50},
    {-6626.40,-45281.53},{-6625.97,-45286.93},{-6625.71,-45292.28},
};
inline const std::vector<std::array<double,2>> left{
    {-6722.78,-45233.20},{-6717.39,-45235.66},{-6712.00,-45238.12},{-6706.61,-45240.57},{-6701.22,-45243.03},
    {-6695.83,-45245.49},{-6690.44,-45247.95},{-6685.06,-45250.41},{-6679.67,-45252.88},{-6673.93,-45255.00},
    {-6668.03,-45256.30},{-6662.05,-45256.91},{-6656.10,-45256.96},{-6650.24,-45256.82},{-6644.40,-45257.25},
    {-6638.58,-45258.59},{-6633.24,-45261.13},{-6628.48,-45263.38},{-6622.32,-45263.73},{-6617.11,-45261.75},
    {-6613.86,-45257.14},{-6613.32,-45250.74},
};
} // namespace turn_lane_end
