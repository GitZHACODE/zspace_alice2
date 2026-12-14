// Work on the final deposited edges. The destination owns each incoming
// edge's role. Intermediate cuts are real TCPs on that same polyline.
inline bool innerFieldStroke(const std::string& role){
    return role=="inner" || role=="seam_inner" || role=="brace" || role=="brace_partial" ||
           role=="terminal_inner" || role=="terminal_outer" || role.starts_with("top_guide_") ||
           role=="extension_wall_width_inner" || role=="extension_brace_width_inner";
}

template<class Query>
void segmentInner(Move& move,const Query& query,double cell,std::vector<size_t>& added){
    const auto& original=move.targets;
    if(original.size()<2)return;
    std::vector<Target> out;
    std::vector<size_t> remap(original.size()),inserted;
    out.reserve(original.size());
    for(size_t edge=0;edge+1<original.size();++edge){
        const auto& a=original[edge];
        const auto& b=original[edge+1];
        remap[edge]=out.size();
        out.push_back(a);
        if(!innerFieldStroke(b.role))continue;
        if(b.wallTag>=3){
            out.back().outgoingInnerOwner=b.wallTag;
            continue;
        }
        const double length=(b.p-a.p).norm();
        if(length<=1.e-10)continue;
        auto owner=[&](double u){
            return query(std::lerp(a.sectionFraction,b.sectionFraction,u),blend(a.p,b.p,u));
        };
        // Sample inside both ends. A transition within the sampler's normal
        // welding clearance belongs to the existing endpoint.
        const double pad=std::min(.25,faceSampling::coincidence/length);
        const int probes=std::max(2,int(std::ceil(length/cell)));
        int previous=owner(pad);
        out.back().outgoingInnerOwner=previous;
        double lo=pad;
        for(int j=1;j<=probes;++j){
            const double hi=std::lerp(pad,1.-pad,double(j)/probes);
            const int next=owner(hi);
            if(next!=previous){
                double left=lo,right=hi;
                for(int k=0;k<28;++k){
                    const double mid=.5*(left+right);
                    if(owner(mid)==previous)left=mid;else right=mid;
                }
                Target cut=faceSampling::at(a,b,.5*(left+right));
                if((cut.p-out.back().p).norm()>=faceSampling::coincidence){
                    inserted.push_back(out.size());
                    out.push_back(std::move(cut));
                }
                out.back().outgoingInnerOwner=next;
                previous=next;
            }
            lo=hi;
        }
    }
    remap.back()=out.size();
    out.push_back(original.back());
    for(size_t i=1;i+1<out.size();++i){
        const auto& a=out[i-1];auto& b=out[i];
        const int before=a.outgoingInnerOwner?a.outgoingInnerOwner:a.outgoingFaceTag;
        const int after=b.outgoingInnerOwner?b.outgoingInnerOwner:b.outgoingFaceTag;
        b.innerFeature=(a.outgoingInnerOwner||b.outgoingInnerOwner)&&before&&after&&before!=after;
    }
    for(auto& r:move.faceRuns)r.edge=remap.at(r.edge);
    for(auto& i:move.unsupported)i=remap.at(i);
    for(auto& i:move.terminalRanges)if(i>=0)i=int(remap.at(i));
    for(auto& i:added)i=remap.at(i);
    added.insert(added.end(),inserted.begin(),inserted.end());
    move.targets=std::move(out);
}
