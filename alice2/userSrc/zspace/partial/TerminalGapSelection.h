#pragma once
// Measured upper points are shared by the clearance test and deposition.
// Sample a candidate only on demand, and at most once in a full interval.
struct BaySamples {
    std::vector<std::vector<Target>> strokes;
    std::vector<std::vector<std::pair<Point,Point>>> lower;
    double minimum=std::numeric_limits<double>::max();
};
inline BaySamples measureBay(const Course& path,const Section& sec,const Section& prev,
                             const Move& original,const zTsIO::SlicerUSDInput& input){
    BaySamples sampled;
    const auto& settings=input.Settings;
    const double w=zTsField::printedWidth(settings.BoundaryWidth.front(),true,settings.DoubleBoundary,settings.OverlapWidth);
    const Line inner=inset(sec.rim,1.5*w-settings.OverlapWidth),outer=inset(sec.rim,.5*w);
    for(const auto& s:path){
        const bool first=sampled.strokes.empty();
        auto& points=sampled.strokes.emplace_back();
        const bool brace=s.role=="brace_partial"||s.role=="terminal_inner"||s.role=="terminal_outer";
        const std::string role=brace?"brace_partial":s.role;
        const double step=s.role=="outer"?input.PrintSettings.ResampleLength:input.PrintSettings.InnerResampleLength;
        std::vector<int> sides;
        const Line line=sec.mapped(s.points,role=="inner"?&inner:(role=="outer"?&outer:nullptr),&sides);
        for(size_t e=1;e<line.size();++e){
            const int steps=std::max(1,int(std::ceil((line[e]-line[e-1]).norm()/step)));
            for(int j=first&&e==1?0:1;j<=steps;++j){
                Point p=blend(line[e-1],line[e],double(j)/steps),below;
                Point axis=sec.normal(p);prev.normal(p,&below);
                if(axis.dot(p-below)<0)axis=-axis;
                const double gap=brace?axis.dot(p-below):wallGap(original,p,role);
                sampled.minimum=std::min(sampled.minimum,gap);
                points.push_back({p,axis,gap,s.width,role});
                points.back().wallSide=sides[e-1];
            }
        }
    }
    return sampled;
}
