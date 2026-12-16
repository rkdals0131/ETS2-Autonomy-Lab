/// 검증 수준: 구성요소 시험
/// @covers sensor_rest.hpp
// Game-free checks of when the camera rig rests its sensor views (sensor_rest.hpp,
// docs/28 §11.23-11.24): nothing rests before a rest condition was observed.
#include "sensor_rest.hpp"
#include <cstdio>

using namespace ot;
namespace {
int failures=0;
void check(bool ok,const char* what) {std::printf("%s %s\n",ok?"PASS":"FAIL",what);if(!ok) ++failures;}

void last_observed() {
    LastObserved rest;
    bool any=false;
    for(uint64_t present=0;present<100;++present) any|=rest.within(present,30);
    check(!any,"no rest at the rig start before a condition was observed (presents 0-99)");
    rest.mark(1000);
    check(!rest.within(999,30),"no rest before the marked present");
    check(rest.within(1000,30) && rest.within(1029,30),"rest for 30 presents from the marked one");
    check(!rest.within(1030,30),"rest ends 30 presents after the mark");
    rest.mark(0);
    check(rest.within(0,30) && rest.within(29,30) && !rest.within(30,30),"a condition observed at present 0 rests presents 0-29");
}

void proxy_record_watch() {
    ProxyRecordWatch watch;
    // Values that look record-less against the zero initial state.
    check(!watch.recordless(0,5),"the first selection is not record-less");
    check(!watch.recordless(1,6),"frame and record moved on: a record");
    check(watch.recordless(1,7),"frame moved on, record did not: record-less");
    check(!watch.recordless(1,7),"frame did not move on: not record-less");
    watch.reset();
    check(!watch.recordless(1,8),"after reset the first selection only takes the values");
    check(watch.recordless(1,9),"and the next one compares again");
}
}

int main() {
    last_observed();
    proxy_record_watch();
    std::printf("%d failure(s)\n",failures);
    return failures?1:0;
}
