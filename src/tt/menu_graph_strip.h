#pragma once
#include "tt/menu_graph_bindings.h"
#include <array>

namespace tt::studio {
// mRenderContextPS2::vf84, 1CA780 / Online 370960. Emit one pair of
// vertices per point. The next span reuses the preceding span's edge.
// The two caps have their own image, length and aspect ratio.
struct GraphStrip {
    using Point=Graph::Point;
    using Edge=std::array<Point,2>;
    std::vector<Edge> ribbon;
    std::array<Edge,2> head{},tail{};

    GraphStrip(const GraphFace& face,bool distance,float width,float height,float pen) {
        const auto& line=face.line;
        if(line.points.size()<2)return;
        const float n=std::min(float(line.points.size()),distance?line.distance_index():
            line.enabled?line.index:float(line.points.size()));
        if(!(n>1))return;
        const size_t count=size_t(std::ceil(n));
        ribbon.reserve(count);
        const auto scale=[&](Point p){return Point{p.x*width,p.y*height};};
        const auto edge=[](Point p,float x,float y)->Edge {
            return {{{p.x+x,p.y-y},{p.x-x,p.y+y}}};
        };
        const auto cap=[&](Point p,float dx,float dy,const GraphFace::End& end) {
            const float len=end.length!=0?end.length:pen*.5f;
            const Point q{p.x+dx*len,p.y+dy*len};
            const float x=dy*len*end.ratio,y=dx*len*end.ratio;
            return std::array<Edge,2>{edge(p,x,y),edge(q,x,y)};
        };
        Point p=scale(line.points[0]);
        for(size_t i=1;i<count;++i) {
            auto point=line.points[i];
            if(i+1==count) {
                const auto a=line.points[i-1];
                const float part=n-float(i);
                point={a.x+(point.x-a.x)*part,a.y+(point.y-a.y)*part};
            }
            const auto q=scale(point);
            const float dx=q.x-p.x,dy=q.y-p.y,len=std::sqrt(dx*dx+dy*dy);
            if(!len)continue;
            // A9DC..A9F8 extends the horizontal component of the
            // half-width by one menu unit, including horizontal lines.
            const float half=pen*.5f/len;
            const float x=half*dy+(half*dy>=0?1.f:-1.f),y=half*dx;
            if(ribbon.empty()) {
                ribbon.push_back(edge(p,x,y));
                tail=cap(p,-dx/len,-dy/len,face.tail);
            }
            ribbon.push_back(edge(q,x,y));
            if(i+1==count)head=cap(q,dx/len,dy/len,face.head);
            p=q;
        }
    }
};
} // namespace tt::studio
