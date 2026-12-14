#pragma once
// Only the web carrying a reference top is probed. Cache the full course's
// unsupported centerline samples once and test them against each legal bay.
struct CentralProbe {
    Point p,axis;
    double depth,weight;
};
inline std::vector<CentralProbe> centralMisses(const Move& move,const domain::RayTree& base){
    std::vector<CentralProbe> missing;
    for(size_t j=1;j<move.targets.size();++j){
        const auto& a=move.targets[j-1];const auto& b=move.targets[j];
        if(!b.supportsTop)continue;
        const Point edge=b.p-a.p;
        const double length=edge.norm();
        const size_t count=std::max(size_t(1),size_t(std::ceil(length/2.)));
        for(size_t k=0;k<count;++k){
            const double f=(double(k)+.5)/count;
            const Point p=a.p+f*edge;
            const Point normal=blend(a.axis,b.axis,f).normalized();
            auto probe=[&](const Point& axis,double depth){
                if(!std::isfinite(base.distance(p,axis,depth)))
                    missing.push_back({p,axis,depth,length/count});
            };
            probe(normal,6.);
            probe(Point::UnitZ(),12.);
        }
    }
    return missing;
}
inline double missingLength(const std::vector<CentralProbe>& probes){
    double total=0.;
    for(const auto& p:probes)total+=p.weight;
    return total;
}
inline void removeSupported(std::vector<CentralProbe>& probes,const domain::RayTree& roof){
    probes.erase(std::remove_if(probes.begin(),probes.end(),[&](const auto& s){
        return std::isfinite(roof.distance(s.p,s.axis,s.depth));
    }),probes.end());
}
