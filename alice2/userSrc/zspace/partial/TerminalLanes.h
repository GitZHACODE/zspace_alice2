#pragma once
// The station limits bracket the remote part of the wall replaced by the brace.
// points always runs from the lower to the higher wall station.
struct TerminalLane {double a,b;Line points;};

inline std::array<TerminalLane,2> terminalLanes(const Course& tracks,size_t brace,double overlap){
    if(brace==0||brace+1>=tracks.size())throw std::runtime_error("Invalid terminal brace index");
    const auto& rib=tracks[brace];const auto& axis=rib.points;
    const double offset=.5*(rib.width-overlap);
    if(axis.size()<2||!(offset>0))throw std::runtime_error("Invalid terminal brace offset");
    auto normal=[](const Point& v)->Point{
        const double length=std::hypot(v.x(),v.y());
        if(length<1.e-8)throw std::runtime_error("Repeated terminal brace knot");
        return Point(-v.y()/length,v.x()/length,0.);
    };
    auto cross=[](const Point& a,const Point& b){return a.x()*b.y()-a.y()*b.x();};
    std::array<Line,2> lanes;
    for(size_t j=0;j<axis.size();++j){
        const Point n0=normal(j?axis[j]-axis[j-1]:axis[1]-axis[0]);
        const Point n1=j+1<axis.size()?normal(axis[j+1]-axis[j]):n0;
        if(n0.dot(n1)<-.95)throw std::runtime_error("Folded terminal brace guide");
        const Point shift=offset*(n0+n1)/(1.+n0.dot(n1));
        lanes[0].push_back(axis[j]-shift);lanes[1].push_back(axis[j]+shift);
    }
    auto clip=[&](const Line& lane,const Line& loop)->TerminalLane{
        const RouteMeasure guide(lane),wall(loop);
        struct Hit {double axisStation,wallStation;};
        std::vector<Hit> hits;
        for(size_t j=1;j<lane.size();++j){
            const Point d=lane[j]-lane[j-1];
            const double length=guide.at[j]-guide.at[j-1];
            if(length<1.e-8)throw std::runtime_error("Collapsed terminal brace offset");
            for(size_t i=1;i<loop.size();++i){
                const Point e=loop[i]-loop[i-1],r=loop[i-1]-lane[j-1];
                const double det=cross(d,e);
                if(std::abs(det)<1.e-12*length*e.norm())continue;
                if(det==0.)continue;
                const double t=cross(r,e)/det,u=cross(r,d)/det;
                // Extending the first and last tangents also handles an offset
                // endpoint already inside the rim at an oblique junction.
                if((j!=1&&t< -1.e-8)||(j+1!=lane.size()&&t>1.+1.e-8)||u< -1.e-8||u>1.+1.e-8)continue;
                hits.push_back({guide.at[j-1]+t*length,wall.at[i-1]+std::clamp(u,0.,1.)*(wall.at[i]-wall.at[i-1])});
            }
        }
        std::sort(hits.begin(),hits.end(),[](const Hit& a,const Hit& b){return a.axisStation<b.axisStation;});
        hits.erase(std::unique(hits.begin(),hits.end(),[](const Hit& a,const Hit& b){
            return std::abs(a.axisStation-b.axisStation)<1.e-6;
        }),hits.end());
        if(hits.size()<2)throw std::runtime_error("Terminal lane misses wall mouth");
        auto nearest=[&](double s){return std::min_element(hits.begin(),hits.end(),[&](const Hit& a,const Hit& b){
            return std::abs(a.axisStation-s)<std::abs(b.axisStation-s);
        });};
        const auto lo=nearest(0.),hi=nearest(guide.total());
        if(hi!=std::next(lo)||hi->axisStation-lo->axisStation<1.e-5)
            throw std::runtime_error("Terminal lane does not cross a single bay");
        TerminalLane result{lo->wallStation,hi->wallStation,{wall.sample(lo->wallStation)}};
        for(size_t j=1;j+1<lane.size();++j)
            if(guide.at[j]>lo->axisStation+1.e-6&&guide.at[j]<hi->axisStation-1.e-6)result.points.push_back(lane[j]);
        result.points.push_back(wall.sample(hi->wallStation));
        if(result.b<result.a){std::swap(result.a,result.b);std::reverse(result.points.begin(),result.points.end());}
        return result;
    };
    std::array<TerminalLane,2> inner{clip(lanes[0],tracks.front().points),clip(lanes[1],tracks.front().points)};
    const size_t entry=inner[0].a<inner[1].a?0:1;
    if(inner[entry].b<=inner[1-entry].b)throw std::runtime_error("Terminal brace straddles the seam");
    return {std::move(inner[entry]),clip(lanes[1-entry],tracks.back().points)};
}
