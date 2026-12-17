#pragma once
// The two polylines share endpoints with the same routing meaning (a seam,
// side transition or brace turn). Sample their own 3D arclength between them.
template<class Emit>
void pairedStations(const Line& lower,const Line& upper,double pitch,Emit emit){
    const RouteMeasure a(lower),b(upper);
    const double length=std::max(a.total(),b.total());
    if(length<1.e-8)return;
    std::vector<double> breaks{0.,1.};
    for(const auto* path:{&a,&b})if(path->total()>1.e-8)
        for(size_t i=1;i+1<path->at.size();++i)breaks.push_back(path->at[i]/path->total());
    std::sort(breaks.begin(),breaks.end());
    double from=0.;
    emit(lower.front(),upper.front(),true);
    for(double to:breaks){
        if((to-from)*length<1.e-7 && to!=1.)continue;
        const int count=std::max(1,int(std::ceil((to-from)*length/pitch)));
        for(int i=1;i<=count;++i){
            const double u=std::lerp(from,to,double(i)/count);
            emit(a.sample(u*a.total()),b.sample(u*b.total()),false);
        }
        from=to;
    }
}

// Each native field contour is already registered to the perimeter rails.
// Only interior rail crossings split a clipped wall stroke; brace vertices
// explicitly delimit the two mouths, legs and the tip of the return.
struct NeighborRun { int end; Line points; int side=-1; };
inline std::vector<NeighborRun> bodyRuns(const Stroke& stroke,const Section& section){
    const auto& points=stroke.points;
    std::vector<NeighborRun> out;
    if(stroke.role=="inner"||stroke.role=="outer"){
        const auto& lane=section.fieldLanes->at(Walls::track(stroke.role));
        RouteMeasure path(points);
        std::vector<std::pair<double,int>> cuts;
        for(size_t i=0;i<lane.sides.size();++i){
            const Point& p=lane.sides[i].front();
            double s=path.nearest(p);
            if(s>1.e-6 && s<path.total()-1.e-6 && (path.sample(s)-p).norm()<1.e-5)
                cuts.emplace_back(s,int(i));
        }
        std::sort(cuts.begin(),cuts.end());cuts.emplace_back(path.total(),-1);
        double from=0.;
        for(auto [to,id]:cuts){
            out.push_back({id,section.mapped(path.sub(from,to))});
            const Point mid=path.sample(.5*(from+to));
            double best=std::numeric_limits<double>::max();
            for(size_t j=0;j<lane.sides.size();++j){
                RouteMeasure span(lane.sides[j]);
                double d=(span.sample(span.nearest(mid))-mid).squaredNorm();
                if(d<best){best=d;out.back().side=int(j);}
            }
            from=to;
        }
    }else for(size_t j=1;j<points.size();++j)
        out.push_back({int(j),section.mapped({points[j-1],points[j]})});
    return out;
}

// A moving brace mouth can cross a design corner. The disappearing side
// shrinks to that mouth on the other section instead of sliding the corner
// along the next wall side.
inline void alignWallEnds(std::vector<NeighborRun>& a,std::vector<NeighborRun>& b){
    size_t i=0,j=0;
    while(i<a.size() && j<b.size() && a[i].side!=b[j].side){
        if(std::any_of(a.begin()+i+1,a.end(),[&](const auto& run){return run.side==b[j].side;}))++i;
        else ++j;
    }
    if(i==a.size() || j==b.size()){
        // The clipped stroke moved completely around the corner. Its two
        // mouth/seam endpoints still give an ordered correspondence.
        auto whole=[](std::vector<NeighborRun>& runs){
            Line line=runs.front().points;
            for(size_t n=1;n<runs.size();++n)line.insert(line.end(),runs[n].points.begin()+1,runs[n].points.end());
            runs={{-1,std::move(line),runs.front().side}};
        };
        whole(a);whole(b);return;
    }
    auto prefix=[](std::vector<NeighborRun>& dest,const std::vector<NeighborRun>& src,size_t count){
        const Point mouth=dest.front().points.front();
        for(size_t n=0;n<count;++n)dest.insert(dest.begin()+n,{-1,{mouth},src[n].side});
    };
    if(i)prefix(b,a,i);
    if(j)prefix(a,b,j);
    auto suffix=[](std::vector<NeighborRun>& dest,const std::vector<NeighborRun>& src){
        const Point mouth=dest.back().points.back();
        while(dest.size()<src.size())dest.push_back({-1,{mouth},src[dest.size()].side});
    };
    suffix(a,b);suffix(b,a);
    for(size_t n=0;n<a.size();++n)if(a[n].side!=b[n].side)
        throw std::runtime_error("Neighbor wall sides change order");
}

inline BaySamples neighborBay(const Course& lower,const Section& prev,const Course& upper,const Section& sec,
                              const zTsIO::SlicerUSDInput& input){
    if(lower.size()!=upper.size())throw std::runtime_error("Neighbor bay stroke counts differ");
    BaySamples out;
    for(size_t i=0;i<upper.size();++i){
        const auto& s=upper[i];
        if(s.role!=lower[i].role)throw std::runtime_error("Neighbor bay stroke order differs");
        auto a=bodyRuns(lower[i],prev),b=bodyRuns(s,sec);
        const bool wall=s.role=="inner"||s.role=="outer";
        if(wall)alignWallEnds(a,b);
        if(a.size()!=b.size())throw std::runtime_error("Neighbor "+s.role+" span counts differ: "+
            std::to_string(a.size())+"/"+std::to_string(b.size()));
        auto& upperSamples=out.strokes.emplace_back();
        auto& lowerSamples=out.lower.emplace_back();
        const auto role=s.role.starts_with("terminal_")?std::string("brace_partial"):s.role;
        const double pitch=s.role=="outer"?input.PrintSettings.ResampleLength:input.PrintSettings.InnerResampleLength;
        for(size_t k=0;k<b.size();++k){
            if(!wall && a[k].end!=b[k].end)throw std::runtime_error("Neighbor span endpoints differ on "+s.role);
            pairedStations(a[k].points,b[k].points,pitch,[&](const Point& lo,const Point& hi,bool start){
                if(start && (k||i))return;
                Point axis=sec.normal(hi),base=prev.normal(lo);
                Point below;prev.normal(hi,&below);
                if(axis.dot(hi-below)<0.)axis=-axis;
                if(base.dot(axis)<0.)base=-base;
                // A staggered seam pairs stations by stroke fraction, not
                // by material height. A long tangential walk can even reverse
                // the projected chord on a curved wall. Keep the pairing for
                // interpolation, but use the local previous section for depth.
                const bool shifted=(wall || s.role=="wall_return") &&
                    (lo-below).squaredNorm()>pitch*pitch;
                // A reversed correspondence is also invalid within one sample pitch.
                const double projected=(hi-lo).dot(axis);
                const double gap=(shifted || projected<=0.)?(hi-below).dot(axis):projected;
                if(gap<=0.)throw std::runtime_error("Nonpositive corresponding section height");
                upperSamples.push_back({hi,axis,gap,s.width,role});
                upperSamples.back().wallSide=b[k].side;
                lowerSamples.emplace_back(lo,base);
                out.minimum=std::min(out.minimum,gap);
            });
        }
    }
    return out;
}
