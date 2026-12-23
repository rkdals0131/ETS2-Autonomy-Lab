#pragma once
// The city simulator's road network (P3-3a): the lane graph file of contract C1 (docs/37), as the
// map provider's --export-lane-graph writes it, plus, optionally, the provider's --dump-junction
// output for the prefabs in it (the curves' PriorityModifier and the descriptor's intersection
// records, docs/39). The AI traffic drives on these lanes; the ego follows the provider's own lane
// files, which the provider builds from the same map by the same rules (the strip's lanes and the
// followed lane agree to the centimetre, docs/37).
//
// Conflicts between junction lanes of one prefab: from the dump's intersection records when the
// prefab is in it (kinds 0 cross, 2 merge, 4 cross_same_flow; the point read as a fraction of the
// curve's length, as the provider's conflict events read it, else as metres), then from the geometry
// (polyline crossings and shared end points) for every pair without a record. Priorities: the dump's PriorityModifier (byte), else a guess
// from the turn (straight 12, right 11, left 10 on the strip's own items; 6, 5, 4 on branches).
#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace city {

struct Semaphore {
    double s=0;                 // from the lane's start (2D, as the lane file's events)
    uint64_t prefab=0;uint32_t number=0;
    std::string type;           // TrafficLightMajor, TrafficLightMinor, Barrier..., UseProfile
    bool barrier=false;         // a toll_gate (any Barrier* type)
};

struct LanePoint {double x,y,z,s;};

struct Lane {
    std::string id;
    bool junction=false;        // kind "junction": one prefab navigation curve
    uint64_t item=0;            // map item uid (road or prefab)
    int rank=0,group=1;         // road: rank from the left and lanes in the group; junction: curve number
    bool on_route=false,route_item=false;
    double width=4.5,speed_mps=0;
    std::string cls;
    std::vector<LanePoint> points;   // s: 2D arc length
    double length=0;            // 2D
    std::vector<int> next,prev;
    // 어긋난 진입로에서 시작하는 중심선. 같은 s에서 원래 차로의 신호와 교통 정보를 사용한다.
    struct Entry {
        int from;double start,span;
        std::vector<LanePoint> points;
        // 같은 곡선을 거쳐도 다음 분기에 따라 연결 길이가 달라질 수 있다.
        std::vector<int> path;
        int part;
    };
    std::vector<Entry> entries;
    int left=-1,right=-1;
    std::vector<Semaphore> semaphores;
    // A building that stops only the player's truck crosses the lane (C1 player_blocked, docs/37,
    // 2026-12-01): its s and scheme; NaN s without one (older files have no such field). The AI uses
    // the lane; the ego's paths here (its route polyline, its plan on the graph) avoid it.
    double player_blocked_s=NAN;std::string player_blocked_scheme;
    bool player_blocked() const {return player_blocked_s==player_blocked_s;}
    // Junction lanes: the curve's PriorityModifier (dump) or the guess, and the priority this lane
    // takes in a conflict (its own, else the first non-zero along its chain in the prefab).
    int priority=0,effective_priority=0;
    bool priority_known=false;  // from the dump
    double turn_deg=0;          // heading change start to end (left positive)
    // The semaphore controlling travel on this lane (its own, else inherited from the previous
    // junction lane of the same prefab): index into Graph::signals, -1 none. signal_lane: the lane
    // carrying it (where the stop line is), signal_s: the stop line's s on that lane.
    int signal=-1,signal_lane=-1;double signal_s=0;
    // Junction lanes with the dump (the AI's intent, P1-17): the map node index (the prefab's node list
    // in map order, the provider's map_index) where the curve enters / leaves the prefab, -1 inside or
    // unknown; the intersection records on the curve (every kind: the game keeps a slot for each, docs/34),
    // their point's s on the lane (the lane's end when it lies past it) and radius, in s order.
    int node_in=-1,node_out=-1;
    struct Record {double s=0,radius=0;int kind=0;};
    std::vector<Record> records;
};

// A conflict between two junction lanes of one prefab at a point: s on each lane and the zone's
// length (the record's radius, or 2 lane widths for the geometric ones).
struct Conflict {
    int a=-1,b=-1;double sa=0,sb=0,radius=6;
    enum Kind {Cross,Merge,CrossSameFlow} kind=Cross;
    bool from_dump=false;
    // The stretch of each lane around the point where vehicles on the two lanes would touch.
    double a_in=0,a_out=0,b_in=0,b_out=0;
};

// A semaphore key in the network (prefab, number) and its type.
struct SignalKey {
    uint64_t prefab=0;uint32_t number=0;std::string type;bool barrier=false;double x=0,y=0;
    double yaw=0,half_width=2.25;
    bool usable=true;
};

struct Pose {double x=0,y=0,z=0,yaw=0;};

class Graph {
public:
    std::vector<Lane> lanes;
    std::vector<int> entries,exits;
    std::vector<Conflict> conflicts;
    std::vector<std::vector<int>> conflicts_of;   // per lane: indices into conflicts
    std::vector<SignalKey> signals;
    std::array<double,2> route_start{},route_goal{};
    std::string source;          // route source of the file
    int dump_prefabs=0,dump_records=0,geometric_conflicts=0;

    // The C1 file and, when not empty, the provider's --dump-junction JSON for its prefabs. complete_prefabs
    // (P1-17): the dump's curves of a strip prefab that its strip curves lead to but the strip left out (a
    // roundabout's exits to the roads the strip does not follow) become junction lanes too, from the dump's
    // points; one that ends at a prefab node without a strip road beyond is an exit (the vehicle leaves).
    // Without it the strip's AI cannot leave a roundabout by such an exit.
    static Graph load(const std::string& lane_graph,const std::string& junction_dump="",bool complete_prefabs=false);
    // Built from a parsed C1 document (tests).
    static Graph from_json(const std::string& text,const std::string& junction_dump_text="",bool complete_prefabs=false);
    int completed_curves=0;   // junction lanes complete_prefabs added

    int find(const std::string& id) const {auto it=index_.find(id);return it==index_.end()?-1:it->second;}
    Pose at(int lane,double s,int entry=-1) const;           // beyond either end: along the end segment
    double heading(int lane,double s,int entry=-1) const;
    // entry가 음수면 원래 중심선, 그 외에는 해당 진입로에서 이어진 중심선의 위치와 방향이다.
    struct Hit {int lane=-1;double s=0,d=1e9,heading=0;int entry=-1;};
    Hit project(int lane,double x,double y,double from=-1e9,double to=1e9) const;
    // Lanes with a point within radius of (x, y) (grid lookup), projected.
    std::vector<Hit> near(double x,double y,double radius) const;
    // The least d - width/2 over near(x, y, radius); NaN without a lane. Equal to that minimum over near()'s hits.
    double nearest_edge(double x,double y,double radius) const;
    // The signal index of a key, -1 when not in the network.
    int signal_index(uint64_t prefab,uint32_t number) const;
private:
    std::unordered_map<std::string,int> index_;
    std::unordered_map<int64_t,std::vector<int>> grid_;   // 32 m cells -> lanes
    static constexpr double cell_=32;
    void finish(const std::string& dump_text);
    void complete_from_dump(const std::string& dump_text);
    void add_entry(int from,int to);
    void build_grid();
    void build_conflicts_from_dump(const std::string& dump_text);
    void measure_conflicts();
    void build_conflicts_geometric(uint64_t prefab,const std::vector<int>& lanes_of_prefab);
    void build_priorities();
    void build_signals();
};

// Hex uid as the files write it (no leading zeros); 0 for a bad string.
uint64_t parse_uid(const std::string& hex);
std::string uid_hex(uint64_t uid);

} // namespace city
