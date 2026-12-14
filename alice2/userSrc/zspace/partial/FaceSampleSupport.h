#pragma once

// The sampler can introduce wall targets between the TCPs audited by the
// router. Check those stations in deposition order using the same support
// window as the router for this tier.
inline void checkFaceSampleSupport(std::vector<Move>& moves,
        const std::vector<std::vector<size_t>>& changed,const std::vector<BeadFacet>& bed,
        double layerSpacing,bool drawnExtension){
    std::vector<seamCourses::BeadFootprintSupport> below;
    below.emplace_back(bed);
    std::vector<BeadFacet> bodyRoof;
    bool reachedExtension=false;
    size_t tested=0,missing=0;
    for(size_t i=0;i<moves.size();++i){
        auto& move=moves[i];
        const bool upper=move.role=="extension" || move.role=="extension_partial";
        if(upper && !reachedExtension){
            reachedExtension=true;
            if(drawnExtension){
                below.clear();
                below.emplace_back(bodyRoof);
                std::vector<BeadFacet>().swap(bodyRoof);
            }
        }
        for(size_t id:changed.at(i)){
            auto& t=move.targets.at(id);
            double nearest=std::numeric_limits<double>::infinity();
            for(const auto& support:below){
                const double hit=upper?support.tree.distance(t.p,t.axis,6.*layerSpacing):
                    support.distance(t.p,t.axis,1.e6,nullptr,t.height);
                nearest=std::min(nearest,hit);
            }
            ++tested;
            if(std::isfinite(nearest)){
                if(upper)t.height=nearest;
            }else{
                move.unsupported.push_back(id);
                ++missing;
            }
        }
        std::sort(move.unsupported.begin(),move.unsupported.end());
        move.unsupported.erase(std::unique(move.unsupported.begin(),move.unsupported.end()),move.unsupported.end());
        if(move.role=="lower" || (upper && move.role=="extension" && !drawnExtension))below.clear();
        below.emplace_back(move);
        if(!upper && drawnExtension)
            bodyRoof.insert(bodyRoof.end(),below.back().facets.begin(),below.back().facets.end());
    }
    std::cout<<"Resampled wall support: "<<tested<<" stations checked, "<<missing<<" missed"<<std::endl;
}
