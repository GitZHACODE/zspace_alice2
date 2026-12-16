namespace originalFeatures {
inline bool outerTrack(const Target& t){
    return t.role=="outer" || t.role=="seam_outer" ||
           t.role=="extension_wall_width_outer" || t.role=="extension_brace_width_outer";
}

template<class Provider>
void mark(Move& move,Provider chartAt,std::vector<size_t>& added){
    auto& targets=move.targets;
    for(auto& t:targets){t.faceTagFeature=false;t.innerFeature=false;}
    if(targets.size()<2)return;
    std::vector<Target> out;
    std::vector<size_t> remap(targets.size()),inserted;
    std::vector<int> owners;
    double cachedFraction=-1.;
    FaceFieldChart chart;
    auto select=[&](double f){
        if(std::abs(f-cachedFraction)>1.e-10){chart=chartAt(f);cachedFraction=f;}
        if(!chart.owner||!chart.project)throw std::runtime_error("Missing 2D ownership field");
    };
    for(size_t j=0;j+1<targets.size();++j){
        const auto& a=targets[j];const auto& b=targets[j+1];
        remap[j]=out.size();out.push_back(a);
        const bool outer=outerTrack(b);
        // Body wall samples already carry the incoming edge's design
        // strip. At concave corners nearest-field probes can alternate
        // between two tags several times along a single rounded turn.
        if(outer && move.role=="lower" && b.wallTag>=3){
            owners.push_back(b.wallTag);
            out.back().outgoingFaceTag=b.wallTag;
            out.back().outgoingInnerOwner=0;
            continue;
        }
        if(!outer&&!innerFieldStroke(b.role)){
            owners.push_back(0);out.back().outgoingFaceTag=out.back().outgoingInnerOwner=0;continue;
        }
        const double f=a.sectionFraction,g=b.sectionFraction,length=(b.p-a.p).norm();
        select(.5*(f+g));
        const Point left=chart.project(a.p),right=chart.project(b.p);
        auto label=[&](double u){
            if(std::abs(f-g)<1.e-10)return chart.owner(blend(left,right,u));
            select(std::lerp(f,g,u));return chart.owner(chart.project(blend(a.p,b.p,u)));
        };
        // Same eight chart probes and thirty bisections as the SDK's
        // labelFaceTagSegments, with physical wall/brace IDs as categories.
        std::vector<double> cuts{0.};
        double prev=1.e-7;int owner=label(prev);
        for(int n=1;n<=8;++n){
            const double u=n==8?1.-1.e-7:n/8.;const int next=label(u);
            if(next!=owner){
                double lo=prev,hi=u;
                for(int it=0;it<30;++it){double mid=.5*(lo+hi);if(label(mid)==owner)lo=mid;else hi=mid;}
                const double cut=.5*(lo+hi);
                if((cut-cuts.back())*length>=faceSampling::coincidence && (1.-cut)*length>=faceSampling::coincidence)
                    cuts.push_back(cut);
            }
            owner=next;prev=u;
        }
        cuts.push_back(1.);
        for(size_t k=1;k<cuts.size();++k){
            if(k>1){inserted.push_back(out.size());out.push_back(faceSampling::at(a,b,cuts[k-1]));}
            int id=label(.5*(cuts[k-1]+cuts[k]));owners.push_back(id);
            out.back().outgoingFaceTag=outer&&id>0?id:0;
            out.back().outgoingInnerOwner=outer&&id>=0?0:id;
        }
    }
    remap.back()=out.size();out.push_back(targets.back());
    out.back().outgoingFaceTag=out.back().outgoingInnerOwner=0;
    // The SDK supports categorical IDs 3..6. On an ordered open path each
    // vertex has two incident edges. Alternating SDK codes at nonzero owner
    // changes preserves exactly the incident-label test for any physical IDs.
    PrintPath path;Line points;points.reserve(out.size());
    for(const auto& t:out)points.push_back(t.p);
    int previous=0,code=3;
    for(int id:owners){
        if(id && id!=previous)code=7-code;
        path.edgeFaceTags.push_back(id?code:0);previous=id;
    }
    // This call uses only graph adjacency and categorical edge labels.
    path.graph=sectionFieldGraph(points,false);
    for(int j:zPrintSyn::featureVertexIds(path,0)){
        if(out[j-1].outgoingInnerOwner||out[j].outgoingInnerOwner)out[j].innerFeature=true;
        else out[j].faceTagFeature=true;
    }
    move.faceRuns.clear();
    for(size_t j=0;j<owners.size();++j){
        int id=out[j].outgoingFaceTag;
        if(!j||id!=out[j-1].outgoingFaceTag)move.faceRuns.push_back({j,0.,id});
    }
    for(auto& j:move.unsupported)j=remap.at(j);
    for(auto& j:move.terminalRanges)if(j>=0)j=int(remap.at(j));
    for(auto& j:added)j=remap.at(j);
    added.insert(added.end(),inserted.begin(),inserted.end());
    targets.swap(out);
}
}

// Set the interval budget on final ownership runs, after the 2D field has
// located the physical junctions. Every existing junction and pose survives.
inline void matchFullCounts(std::vector<Move>& moves,std::vector<std::vector<size_t>>& added){
    using Key=std::tuple<std::string,bool,int>;
    using Group=std::map<Key,std::vector<size_t>>;
    std::vector<Group> groups(moves.size());
    std::map<Key,size_t> budgets;
    for(size_t i=0;i<moves.size();++i){
        const auto& m=moves[i];
        if(m.role!="lower" && m.role!="extension")continue;
        for(size_t j=0;j+1<m.targets.size();++j){
            const auto& t=m.targets[j];
            int owner=t.outgoingFaceTag?t.outgoingFaceTag:t.outgoingInnerOwner;
            if(owner)groups[i][{m.role,bool(t.outgoingFaceTag),owner}].push_back(j);
        }
        for(const auto& [key,edges]:groups[i])budgets[key]=std::max(budgets[key],edges.size());
    }
    for(size_t i=0;i<moves.size();++i){
        if(groups[i].empty())continue;
        auto& m=moves[i];auto& t=m.targets;
        std::vector<size_t> counts(t.size(),1),remap(t.size()),extra;
        for(const auto& [key,edges]:groups[i]){
            const size_t deficit=budgets.at(key)-edges.size();
            if(!deficit)continue;
            std::priority_queue<std::pair<double,size_t>> lengths;
            for(size_t j:edges)lengths.emplace((t[j+1].p-t[j].p).norm(),j);
            for(size_t n=0;n<deficit;++n){
                const size_t j=lengths.top().second;lengths.pop();
                ++counts[j];lengths.emplace((t[j+1].p-t[j].p).norm()/counts[j],j);
            }
        }
        std::vector<Target> out;
        for(size_t j=0;j<t.size();++j){
            remap[j]=out.size();out.push_back(t[j]);
            for(size_t k=1;k<counts[j];++k){
                auto q=faceSampling::at(t[j],t[j+1],double(k)/counts[j]);
                q.outgoingFaceTag=t[j].outgoingFaceTag;q.outgoingInnerOwner=t[j].outgoingInnerOwner;
                q.faceTagFeature=q.innerFeature=false;
                extra.push_back(out.size());out.push_back(std::move(q));
            }
        }
        for(auto& r:m.faceRuns)r.edge=remap.at(r.edge);
        for(auto& j:m.unsupported)j=remap.at(j);
        for(auto& j:m.terminalRanges)if(j>=0)j=int(remap.at(j));
        for(auto& j:added[i])j=remap.at(j);
        added[i].insert(added[i].end(),extra.begin(),extra.end());
        t.swap(out);
    }
}
