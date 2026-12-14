#pragma once
// Work in a single continuous brace turn at a time. The two turns opposite
// a staggered slot are separate tracks and may never be bridged.
namespace braceHalves {
struct Track {
    size_t first,last;
    std::vector<double> station;
    double at(size_t j)const{return station.at(j-first);}
};
inline std::vector<Track> tracks(const Move& m){
    std::vector<Track> out;
    for(size_t j=1;j<m.targets.size();){
        if(m.targets[j].role!="brace"){++j;continue;}
        Track t{j-1,j-1,{0.}};
        for(;j<m.targets.size()&&m.targets[j].role=="brace";++j){
            t.station.push_back(t.station.back()+(m.targets[j].p-m.targets[j-1].p).norm());
            t.last=j;
        }
        out.push_back(std::move(t));
    }
    return out;
}
}
