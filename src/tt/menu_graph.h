#pragma once

#include "base/ee_math.h"
#include <algorithm>
#include <cmath>
#include <vector>

namespace tt::studio {
// mGraphFace, 23F490 -> 240838 / 2403A0. MPNT stores at most 256
// normalized points. The original walks distances in that coordinate
// system, before scaling the two axes to the map's drawing rectangle.
struct Graph {
    using F=gt3r::ee::F;
    struct Point {float x,y;};
    std::vector<Point> points;
    std::vector<float> segments;
    float index=-1,speed=0,total=0;
    bool enabled=false,repeat=false,turn_back=false;

    bool load(gt3r::ByteSpan bytes) {
        if(bytes.size()<12 || gt3r::read_le<gt3r::u32>(bytes,0)!=0x544e504d)return false;
        const size_t n=gt3r::read_le<gt3r::u32>(bytes,8);
        if(!n || n>256 || bytes.size()<12+8*n)return false;
        std::vector<Point> path;
        path.reserve(n);
        for(size_t i=0;i<n;++i) {
            const auto x=gt3r::read_le<float>(bytes,12+8*i),y=gt3r::read_le<float>(bytes,16+8*i);
            if(!std::isfinite(x) || !std::isfinite(y))return false;
            path.push_back({x,y});
        }
        points=std::move(path);
        index=1;
        segments.clear();
        F sum;
        for(size_t i=1;i<n;++i) {
            const F x=F(points[i].x)-F(points[i-1].x),y=F(points[i].y)-F(points[i-1].y);
            const F len=gt3r::ee::sqrt(x*x+y*y);
            segments.push_back(len.host());
            sum=sum+len;
        }
        total=sum.host();
        return true;
    }

    // 240940, 240958, 2402E0. A bouncing line changes direction
    // at the end, a repeating one starts over without the overshoot.
    void velocity(float per_second){speed=(F(per_second)/F(60)).host();}
    float velocity() const {return (F(speed)*F(60)).host();}
    void advance() {
        if(speed==0 || points.empty())return;
        index=(F(index)+F(speed)).host();
        const float last=float(points.size());
        if(index>=1 && index<=last)return;
        const bool forward=index>last;
        index=forward?last:1;
        if(turn_back)speed=-speed;
        else if(repeat)index=forward?1:last;
        else speed=0;
    }

    // 240400. Divide by the point count, even though there is one
    // fewer segment. Preserve the last partial span when speed hits 0.
    float distance_index() const {
        if(points.size()<2)return float(points.size());
        const F target=F(total)/F(int(points.size()))*(F(index)-F(1));
        F start;
        for(size_t i=0;i<segments.size();++i) {
            const F length(segments[i]),end=start+length;
            if(target<end && length!=F{})return (F(int(i+1))+(target-start)/length).host();
            start=end;
        }
        return float(points.size());
    }
};
} // namespace tt::studio
