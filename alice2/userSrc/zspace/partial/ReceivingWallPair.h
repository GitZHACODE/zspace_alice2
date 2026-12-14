// Route both seam arms at the requested level, keeping the opening
// on the same inner lip and the lift on the original TCP axis.
Move receivingPair(const Course& lower,const Course& g,const Course& next,
                   const Move& prev,const domain::RayTree& support,double target,
                   double innerStep,double outerStep,double reachA,double reachB,int level,bool interpolateEnd=false,double slack=0.,std::array<double,2> trim={}){
    Arm arms[2];for(int side=0;side<2;++side){
        const double cut=side?reachB:reachA;
        arms[side]=arm(lower,g,next,bool(side),0.,innerStep,outerStep,{},false,cut-trim[side],interpolateEnd,cut);
        if(arms[side].move.targets.empty())return {};
    }
    // On the mapped wall, arm zero starts at the authored inner entry.
    // Keep the legacy choice only for the separate extension workflow.
    int first=0;
    if(!g.front().advanceToNext && prev.role!="bed"){
        Point tangent=(prev.targets.back().p-prev.targets[prev.targets.size()-2].p).normalized();
        auto dir=[&](bool side){const auto& l=side?lower[lower.size()-3].points:lower.front().points;
            return tangent.dot((side?Point(l[l.size()-2]-l.back()):Point(l[1]-l.front())).normalized());};
        first=dir(true)>dir(false);
    }
    Move m=wallPair(arms[first],arms[1-first],g,next,innerStep,outerStep);
    if(m.targets.empty())return m;
    auto anchor=[&](bool side)->Target{
        const Point& p=side?lower[lower.size()-3].points.back():lower.front().points.front();
        Point d=-layerAdvance(p,g,next,"inner",true);
        return {p+.5*d,d.normalized(),.5*d.norm(),lower.front().width,"inner"};
    };
    auto start=anchor(first),stop=anchor(!first);
    // A further paired pass must also fit in the clearance above both
    // pinned entries. Avoid dividing by three when only two beads can fit.
    const double available=std::min(start.height,stop.height);
    const int capacity=1+wallPieces(available,target);
    if(level>=capacity)return {};
    for(auto& t:m.targets){
        // Shift only candidate interiors along the slicing direction. Both
        // original seam lips are pinned again below.
        double gap=2*t.height;
        int pieces=std::min(capacity,wallPieces(gap,target,slack));
        if(level>=pieces)return {};
        double delta=gap*(double(level)/pieces-.5);
        t.p+=delta*t.axis;t.height+=delta;
    }
    // Blend the end corrections into the inner wall over the distance
    // required to absorb the offset, without translating either seam lip.
    auto pin=[&](bool last,const Target& end){
        size_t n=m.targets.size();auto ix=[&](size_t i){return last?n-1-i:i;};
        Point shift=end.p-m.targets[ix(0)].p;Point old=m.targets[ix(0)].p;double arc=0;
        double span=2*std::max(shift.norm(),end.width);
        for(size_t j=0;j<n;++j){auto& t=m.targets[ix(j)];Point p=t.p;arc+=(p-old).norm();old=p;
            if(arc>=span)break;double w=1-arc/span;w=w*w*(3-2*w);
            t.p+=w*shift;t.axis=blend(t.axis,end.axis,w).normalized();
            t.height=(1-w)*t.height+w*end.height;
        }m.targets[ix(0)]=end;
    };
    // The first entry stays pinned to the original midpoint on its TCP.
    // Later entries must fit above it without squeezing the remaining gap.
    if(level>1){
        for(auto* end:{&start,&stop}){
            const double half=end->height;
            if(half+1e-7<level*target)return {};
            double rise=half*(level-1)/(capacity-1);
            end->p+=rise*end->axis;end->height+=rise;
        }
    }
    pin(false,start);pin(true,stop);
    // A curved predecessor can sit above its guide. Move the deposited
    // point along its TCP and ray-test the result, never clamp the metadata.
    // Recheck the remaining clearance to the receiver in improvePeaks.
    if(!g.front().advanceToNext) for(size_t i=1;i+1<m.targets.size();++i){
        auto& t=m.targets[i];
        double h=support.distance(t.p,t.axis,4*t.height);
        if(!std::isfinite(h))continue;
        const double ceiling = g.front().advanceToNext ? 2*target : std::numeric_limits<double>::infinity();
        if (h < target || h > ceiling) {
            const double desired = std::clamp(h,target,ceiling);
            t.p+=(desired-h)*t.axis;
            h=support.distance(t.p,t.axis,4*std::max(target,t.height));
            if(!std::isfinite(h) || h<target-1e-7 || h>ceiling+1e-7)return {};
        }
        t.height=h;
    }
    std::vector<Target> out{m.targets.front()};
    for(size_t i=1;i<m.targets.size();++i){auto& t=m.targets[i];auto p=out.back();double l=(t.p-p.p).norm();if(l<1e-6)return {};
        int n=std::max(1,int(std::ceil(l/(t.role=="outer"||t.role=="seam_outer"?outerStep:innerStep))));
        for(int j=1;j<n;++j){double f=double(j)/n;out.push_back({blend(p.p,t.p,f),blend(p.axis,t.axis,f).normalized(),
            (1-f)*p.height+f*t.height,t.width,t.role});}out.push_back(t);}
    m.targets.swap(out);if(!domain::simpleTrace(m))return {};
    m.localReview="Paired wall course | original seam lips | support unverified";return m;
}
