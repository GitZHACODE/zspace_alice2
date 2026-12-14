// Concatenate both directions in deposition order. A course enters on the
// inner track, turns on the first arm, follows the exterior past the opening,
// turns on the opposite arm and finishes on the other inner lip.
Move wallPair(const Arm& a,const Arm& b,const Course& low,const Course& high,
              double step,double outerStep){
    Move out{{},"partial",0};if(a.move.targets.empty()||b.move.targets.empty())return out;
    auto& ts=out.targets;
    auto lineTo=[&](Target t,const std::string& role,double sampling){
        t.role=role;Target prev=ts.back();double len=(t.p-prev.p).norm();
        if(len<1e-7)return;int n=std::max(1,int(std::ceil(len/sampling)));
        for(int i=1;i<=n;++i){double f=double(i)/n;Point axis=blend(prev.axis,t.axis,f);
            if(axis.squaredNorm()<1e-12)throw std::runtime_error("Opposed TCPs at seam");
            ts.push_back({blend(prev.p,t.p,f),axis.normalized(),(1-f)*prev.height+f*t.height,t.width,role});}
    };
    // The incoming full course ends on the outer wall. It is not a vertex of
    // this partial. Preserve the green inner-lip TCP and the original winding.
    ts=a.move.targets;
    Line ring=low.back().points;
    if (!low.front().advanceToNext) {
        ring.pop_back();
        ring=inset(ring,.5*low.back().width);
        ring.push_back(ring.front());
    }
    RouteMeasure wall(ring);
    auto foot=[](const Target& t)->Point{return t.p-t.axis*t.height;};
    auto& aEnd=a.move.targets.back();auto& bEnd=b.move.targets.back();
    double u=wall.nearest(foot(aEnd)),v=wall.nearest(foot(bEnd)),arc=std::remainder(v-u,wall.total());
    if(std::abs(arc)>wall.total()*.5-1e-6)return {};
    // Include ring corners inside the omitted interval; a chord can cut a
    // corner even when the two seam lips appear close in projected XY.
    std::vector<double> knots{0.,1.};
    if(std::abs(arc)>1e-8)for(double t:wall.at){double dt=std::remainder(t-u,wall.total())/arc;if(dt>0&&dt<1)knots.push_back(dt);}
    std::sort(knots.begin(),knots.end());
    for(size_t j=1;j<knots.size();++j){
        int n=std::max(1,int(std::ceil(std::abs(arc)*(knots[j]-knots[j-1])/outerStep)));
        for(int i=1;i<=n;++i){double f=knots[j-1]+(knots[j]-knots[j-1])*i/n;
            if(f>=1.-1e-9){lineTo(bEnd,"seam_outer",outerStep);continue;}
            double x=std::fmod(u+f*arc+wall.total(),wall.total());Point p=wall.sample(x);
            Point d=-layerAdvance(p,low,high,"outer",true);if(d.norm()<1e-7)return {};
            lineTo({p+.5*d,d.normalized(),.5*d.norm(),aEnd.width,"seam_outer"},"seam_outer",outerStep);
        }
    }
    for(size_t i=b.move.targets.size()-1;i>0;--i){
        auto t=b.move.targets[i-1];t.role=b.move.targets[i].role;t.width=b.move.targets[i].width;
        lineTo(t,t.role,t.role=="outer"?outerStep:step);
    }
    if(!domain::simpleTrace(out))return {};
    out.localReview="Two seam arms | original inner entry | support unverified";
    return out;
}
Course sampledCourse(const Move& m){
    Course c;for(size_t i=1;i<m.targets.size();++i){auto& t=m.targets[i];
        if(c.empty()||c.back().role!=t.role||c.back().width!=t.width)c.push_back({{m.targets[i-1].p},t.width,t.role});
        if(m.role=="partial"){
            auto& fractions=c.back().sectionFractions;
            if(fractions.empty())fractions.push_back(m.targets[i-1].sectionFraction);
            fractions.push_back(t.sectionFraction);
        }
        c.back().points.push_back(t.p);
    }return c;
}
