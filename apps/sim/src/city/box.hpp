#pragma once
#include <cmath>

namespace city {

struct Box {double x,y,yaw,length,width;};

// Oriented boxes overlap (separating axis test).
inline bool overlap(const Box& a,const Box& b) {
    const double ca=std::cos(a.yaw),sa=std::sin(a.yaw),cb=std::cos(b.yaw),sb=std::sin(b.yaw);
    const double ax[2][2]{{ca,sa},{-sa,ca}};
    const double bx[2][2]{{cb,sb},{-sb,cb}};
    const double dx=b.x-a.x,dy=b.y-a.y;
    const double* axes[4]{ax[0],ax[1],bx[0],bx[1]};
    for(const double* n:axes) {
        const double ra=a.length/2*std::abs(ax[0][0]*n[0]+ax[0][1]*n[1])+a.width/2*std::abs(ax[1][0]*n[0]+ax[1][1]*n[1]);
        const double rb=b.length/2*std::abs(bx[0][0]*n[0]+bx[0][1]*n[1])+b.width/2*std::abs(bx[1][0]*n[0]+bx[1][1]*n[1]);
        if(std::abs(dx*n[0]+dy*n[1])>ra+rb) return false;
    }
    return true;
}

} // namespace city
