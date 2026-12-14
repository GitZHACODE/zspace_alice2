#pragma once
namespace targetInterpolation {
using Index=size_t;
using Mouth=std::pair<int,int>; // drawn level and terminal range endpoint
using Key=std::pair<bool,int>; // wall track and physical FaceTag or brace face
using Family=std::tuple<std::string,Index,Key,Index>;

inline bool full(const Move& m){return m.role=="lower" || m.role=="extension";}
inline int track(const Target& t){
    if(originalFeatures::outerTrack(t))return 2;
    if(t.role=="wall_return")return 3;
    if(t.role.starts_with("top_guide_")||t.role=="brace"||t.role=="brace_partial")return 1;
    return 0;
}
inline Key owner(const Target& t){
    return {bool(t.outgoingFaceTag),t.outgoingFaceTag?t.outgoingFaceTag:t.outgoingInnerOwner};
}
inline void applyOwner(Target& t,Key key){
    t.outgoingFaceTag=key.first?key.second:0;
    t.outgoingInnerOwner=key.first?0:key.second;
}
inline void mark(Move& m){
    m.faceRuns.clear();
    for(Index j=0;j<m.targets.size();++j){
        auto& t=m.targets[j];t.faceTagFeature=t.innerFeature=false;
        if(j+1==m.targets.size()){applyOwner(t,{});break;}
        if(!j||m.targets[j-1].outgoingFaceTag!=t.outgoingFaceTag)m.faceRuns.push_back({j,0.,t.outgoingFaceTag});
        if(j){
            const auto prev=owner(m.targets[j-1]),next=owner(t);
            if(prev.second && next.second && prev.second!=next.second){
                t.faceTagFeature=prev.first && next.first;t.innerFeature=!t.faceTagFeature;
            }
        }
    }
}
struct Run {Index a,b;Key owner;Index ordinal,count;double length;};
struct Block {int track;std::vector<Run> runs;};
struct Plan {
    Move* move=nullptr;
    std::vector<double> arc;
    std::vector<Block> blocks;
    std::map<Mouth,Index> boundary;
};
inline Target sample(const std::vector<Target>& targets,const std::vector<double>& arc,Index a,Index b,double u){
    if(u<=0.)return targets[a];
    if(u>=1.)return targets[b];
    const double s=std::lerp(arc[a],arc[b],u);
    const Index j=std::clamp<Index>(std::upper_bound(arc.begin()+a,arc.begin()+b,s)-arc.begin(),a+1,b);
    return faceSampling::at(targets[j-1],targets[j],(s-arc[j-1])/std::max(1.e-15,arc[j]-arc[j-1]));
}
inline double locateMouth(const Move& m,int side,const Point& p){
    const auto& ts=m.targets;
    double best=1.e100,station=-1.;
    if(side<2){
        for(Index j=1;j+1<ts.size();++j){
            const int in=track(ts[j]),out=track(ts[j+1]);
            if(in!=(side?1:0)||out!=(side?0:1))continue;
            double d=(ts[j].p-p).squaredNorm();
            if(d<best){best=d;station=double(j);}
        }
    }else for(Index j=1;j<ts.size();++j){
        if(track(ts[j])!=2)continue;
        const Point a=ts[j-1].p,d=ts[j].p-a;
        const double u=std::clamp((p-a).dot(d)/std::max(1.e-18,d.squaredNorm()),0.,1.);
        const double error=(a+u*d-p).squaredNorm();
        if(error<best){best=error;station=j-1+u;}
    }
    if(best>.05*.05)throw std::runtime_error("Return mouth misses its full track by "+std::to_string(std::sqrt(best))+" mm");
    return station;
}
inline Plan prepare(Move& m,const std::vector<const Move*>& gap,double innerStep,double outerStep){
    Plan plan;plan.move=&m;
    auto& ts=m.targets;
    std::map<double,std::vector<Mouth>> cuts;
    for(const auto* part:gap)for(int e=0;e<4;++e){
        const Point& p=part->upperReference.at(part->terminalRanges[e]);
        double pos=locateMouth(m,e,p);
        if(std::abs(pos-std::round(pos))<1.e-7)pos=std::round(pos);
        cuts[pos].push_back({part->braceReachLevel,e});
    }
    std::map<Index,std::vector<Mouth>> anchors;
    std::vector<Target> expanded;
    for(Index j=0;j<ts.size();++j){
        if(cuts.contains(double(j)))anchors[expanded.size()]=cuts.at(double(j));
        expanded.push_back(ts[j]);
        for(auto it=cuts.upper_bound(double(j));it!=cuts.end() && it->first<double(j+1);++it){
            auto q=faceSampling::at(ts[j],ts.at(j+1),it->first-j);
            applyOwner(q,owner(ts[j]));
            anchors[expanded.size()]=it->second;expanded.push_back(q);
        }
    }
    ts.swap(expanded);plan.arc={0.};
    for(Index j=1;j<ts.size();++j)plan.arc.push_back(plan.arc.back()+(ts[j].p-ts[j-1].p).norm());
    for(Index a=0;a+1<ts.size();){
        if(anchors.contains(a))for(auto k:anchors[a])plan.boundary[k]=plan.blocks.size();
        Block block{track(ts[a+1])};
        std::map<Key,Index> occurrences;
        do{
            const Key id=owner(ts[a]);Index b=a+1;
            while(b+1<ts.size()&&!anchors.contains(b)&&track(ts[b+1])==block.track&&owner(ts[b])==id)++b;
            const double length=plan.arc[b]-plan.arc[a],step=block.track==2?outerStep:innerStep;
            const Index n=std::max<Index>(1,std::ceil(length/step));
            block.runs.push_back({a,b,id,occurrences[id]++,n,length});
            a=b;
        }while(a+1<ts.size()&&!anchors.contains(a)&&track(ts[a+1])==block.track);
        plan.blocks.push_back(std::move(block));
    }
    if(plan.boundary.size()!=4*gap.size())throw std::runtime_error("Incomplete full-layer mouth registration");
    return plan;
}
inline void finalize(std::vector<Plan>& plans){
    using Segment=std::tuple<std::string,Index,Key>;
    using Group=std::pair<std::string,Key>;
    std::map<Segment,Index> counts;
    std::map<Group,Index> totals;
    auto distribute=[](const std::vector<Run*>& runs,Index target){
        Index used=0;
        for(auto* r:runs)used+=r->count;
        for(;used<target;++used){
            auto longest=*std::max_element(runs.begin(),runs.end(),[](auto a,auto b){
                return a->length/a->count<b->length/b->count;
            });++longest->count;
        }
    };
    for(auto& p:plans)for(Index i=0;i<p.blocks.size();++i){
        std::map<Key,Index> local;
        for(const auto& r:p.blocks[i].runs)local[r.owner]+=r.count;
        for(auto [key,n]:local){
            auto& maximum=counts[{p.move->role,i,key}];maximum=std::max(maximum,n);
        }
    }
    for(auto& p:plans){
        std::map<Group,Index> local;
        for(Index i=0;i<p.blocks.size();++i){
            std::map<Key,std::vector<Run*>> runs;
            for(auto& r:p.blocks[i].runs)runs[r.owner].push_back(&r);
            for(auto& [key,pieces]:runs){
                const auto budget=counts.at({p.move->role,i,key});
                distribute(pieces,budget);local[{p.move->role,key}]+=budget;
            }
        }
        for(auto [k,n]:local)totals[k]=std::max(totals[k],n);
    }
    for(auto& p:plans){
        std::map<Key,std::vector<Run*>> groups;
        for(auto& b:p.blocks)for(auto& r:b.runs)groups[r.owner].push_back(&r);
        for(auto& [key,runs]:groups)if(key.second){
            distribute(runs,totals.at({p.move->role,key}));
        }
        auto& ts=p.move->targets;std::vector<Target> out{ts.front()};
        for(auto& b:p.blocks)for(auto& r:b.runs){
            const Index first=out.size()-1;
            for(Index j=1;j<=r.count;++j){
                applyOwner(out.back(),r.owner);
                out.push_back(sample(ts,p.arc,r.a,r.b,double(j)/r.count));
            }
            r.a=first;r.b=out.size()-1;
        }
        ts.swap(out);mark(*p.move);
    }
}

struct Bound {const Target* low;const Target& high;};
struct Portion {
    const Move& route;Index begin,end;
    Line footprint;
    RouteMeasure measure;
    Portion(const Move& path,Index a,Index b):route(path),begin(a),end(b),
        footprint(path.upperReference.begin()+a,path.upperReference.begin()+b+1),measure(footprint){}
    Target interpolate(const Bound& bound)const{
        double s=measure.nearest(bound.high.p);
        Index j=std::clamp<Index>(std::lower_bound(measure.at.begin(),measure.at.end(),s)-measure.at.begin(),1,end-begin);
        double u=std::clamp((s-measure.at[j-1])/std::max(1.e-16,measure.at[j]-measure.at[j-1]),0.,1.);
        auto q=faceSampling::at(route.targets[begin+j-1],route.targets[begin+j],u);
        const double f=q.sectionFraction;
        const Point low=bound.low?bound.low->p:blend(route.lowerReference[begin+j-1],route.lowerReference[begin+j],u);
        q.p=blend(low,bound.high.p,f);
        if(bound.low)q.axis=blend(bound.low->axis,bound.high.axis,f).normalized();
        q.width=bound.high.width;
        return q;
    }
};
struct PairWalker {
    const Plan* low;const Plan& high;Move& result;
    const std::vector<Target>& hi()const{return high.move->targets;}
    void add(const Portion& part,Index a,Index b,Key owner,const std::string& role,bool initial=false){
        auto q=part.interpolate({low?&low->move->targets[a]:nullptr,hi()[b]});
        if(!result.targets.empty()){
            applyOwner(result.targets.back(),owner);
            if((result.targets.back().p-q.p).norm()<1.e-7)return;
        }
        q.role=role;result.targets.push_back(std::move(q));
    }
    std::string role(const Target& src)const{
        if(src.role=="brace")return "brace_partial";
        return src.role;
    }
    // Every emitted station selects an existing target from each full. An
    // ownership interval that ends at a moving mouth can taper to one target.
    void run(const Portion& part,Index a,Index z,Index b,Index y,Key key,const std::string& name){
        const Index n=std::max(z-a,y-b);
        if(result.targets.empty())add(part,a,b,key,name,true);
        for(Index i=1;i<=n;++i)
            add(part,a+Index(std::llround(double(i)*(z-a)/n)),b+Index(std::llround(double(i)*(y-b)/n)),key,name);
    }
    void block(const Portion& part,Index ix,Index jx){
        const auto& top=high.blocks.at(jx);
        const auto& base=low?low->blocks.at(ix):top;
        if(base.track!=top.track)throw std::runtime_error("Adjacent full tracks have different routing order");
        // A slot can interrupt one side's label with a short unowned
        // interval. Register the physical face-to-face junctions first.
        // A slot edge itself is still a target on its own full.
        auto cuts=[](const Block& block){
            std::vector<std::tuple<Key,Key,Index>> found;
            for(Index k=1;k<block.runs.size();++k){
                const auto& a=block.runs[k-1];const auto& b=block.runs[k];
                if(a.owner.second&&b.owner.second)found.emplace_back(a.owner,b.owner,b.a);
            }
            return found;
        };
        const auto lowerCuts=cuts(base),upperCuts=cuts(top);
        Index a=base.runs.front().a,b=top.runs.front().a,next=0;
        auto span=[&](Index z,Index y){
            const Index n=std::max(z-a,y-b);
            if(result.targets.empty())add(part,a,b,owner(hi()[b]),role(hi()[b+1]));
            for(Index k=1;k<=n;++k){
                const Index lower=a+Index(std::llround(double(k)*(z-a)/n));
                const Index upper=b+Index(std::llround(double(k)*(y-b)/n));
                const Index prior=b+Index(std::llround(double(k-1)*(y-b)/n));
                add(part,lower,upper,owner(hi()[std::min(prior,y-1)]),role(hi()[std::max(b+1,upper)]));
            }
            a=z;b=y;
        };
        for(auto [from,to,end]:lowerCuts){
            for(Index k=next;k<upperCuts.size();++k){
                auto [first,last,station]=upperCuts[k];
                if(first==from && last==to){span(end,station);next=k+1;break;}
            }
        }
        span(base.runs.back().b,top.runs.back().b);
    }
};
inline void rebuild(Move& m,const Plan* low,const Plan& hi,double step){
    const auto& lo=low?*low:hi;
    const auto old=m.terminalRanges;
    const int level=m.braceReachLevel;
    Move next=m;next.targets.clear();next.unsupported.clear();
    PairWalker w{low,hi,next};
    auto blockAt=[&](const Plan& p,int e){return p.boundary.at({level,e});};
    auto extend=[&](Index a,Index z,int first,int last){
        Portion part(m,a,z);
        Index i=first<0?0:blockAt(lo,first),j=first<0?0:blockAt(hi,first);
        Index ie=last<0?lo.blocks.size():blockAt(lo,last),je=last<0?hi.blocks.size():blockAt(hi,last);
        if(ie-i!=je-j)throw std::runtime_error("Returning wall spans have different routing order");
        for(;j<je;++i,++j)w.block(part,i,j);
    };
    auto terminal=[&](int lane){
        const int e=lane*2;
        Portion part(m,old[e],old[e+1]);
        const std::string name=m.targets.at(old[e]+1).role;
        const auto first=[&](const Plan& p)->const Run&{
            const Index i=lane?blockAt(p,1)-1:blockAt(p,0);
            return p.blocks.at(i).runs.front();
        };
        const auto last=[&](const Plan& p)->const Run&{
            const Index i=lane?blockAt(p,0):blockAt(p,1)-1;
            return p.blocks.at(i).runs.back();
        };
        const Run &a=first(lo),&b=first(hi),&c=last(lo),&d=last(hi);
        if(b.owner!=d.owner || b.owner.second>=0)throw std::runtime_error("Return lanes do not identify the same brace face");
        auto join=[&](Index il,Index iu){
            auto end=part.interpolate({low?&low->move->targets[il]:nullptr,hi.move->targets[iu]});
            const Target start=next.targets.back();
            const int n=std::max(1,int(std::ceil((end.p-start.p).norm()/step)));
            for(int j=1;j<n;++j){
                auto q=faceSampling::at(start,end,double(j)/n);
                applyOwner(next.targets.back(),b.owner);q.role=name;next.targets.push_back(q);
            }
            w.add(part,il,iu,b.owner,name);
        };
        next.terminalRanges[e]=int(next.targets.size()-1);
        if(lane)join(a.a,b.a);
        w.run(part,a.a,a.b,b.a,b.b,b.owner,name);
        join(c.a,d.a);
        w.run(part,c.a,c.b,d.a,d.b,d.owner,name);
        if(lane){
            auto mouth=[&](const Plan& p){return p.blocks.at(blockAt(p,3)).runs.front().a;};
            join(mouth(lo),mouth(hi));
        }
        next.terminalRanges[e+1]=int(next.targets.size()-1);
    };
    extend(0,old[0],-1,0);
    terminal(0);
    extend(old[1],old[2],1,2);
    terminal(1);
    extend(old[3],m.targets.size()-1,3,-1);
    mark(next);m=std::move(next);
}
// The bed course has no lower printed neighbor. Sample its wall runs
// directly between flattened-field transitions and keep the authored returns.
inline void sampleBedWalls(Move& m,const zTsIO::SlicerUSDInput& input){
    const auto& ts=m.targets;
    std::vector<double> arc{0.};
    for(Index j=1;j<ts.size();++j)arc.push_back(arc.back()+(ts[j].p-ts[j-1].p).norm());
    auto ranges=m.terminalRanges;
    std::vector<Target> out{ts.front()};
    for(Index a=0,b=0;a+1<ts.size();a=b){
        const int side=track(ts[a+1]);const Key label=owner(ts[a]);
        b=a+1;
        if(side==0||side==2)while(b+1<ts.size() && ts[b+1].role==ts[a+1].role &&
                owner(ts[b])==label && std::find(ranges.begin(),ranges.end(),int(b))==ranges.end())++b;
        const double step=side==2?input.PrintSettings.ResampleLength:input.PrintSettings.InnerResampleLength;
        const Index count=(side==0||side==2)?std::max<Index>(1,std::ceil((arc[b]-arc[a])/step)):1;
        for(Index k=1;k<=count;++k){
            applyOwner(out.back(),label);
            out.push_back(sample(ts,arc,a,b,double(k)/count));
        }
        for(Index j=0;j<ranges.size();++j)if(ranges[j]==int(b))m.terminalRanges[j]=int(out.size()-1);
    }
    m.targets.swap(out);mark(m);
}
// Register the first extension return to the two printed arms on the cap.
inline void seatJunction(Move& pass,const Move& cap){
    using Arm=std::pair<Index,Index>;
    const auto& ts=cap.targets;
    std::vector<Arm> arms;
    for(Index j=1;j<ts.size();){
        if(ts[j].role!="brace"){++j;continue;}
        Index a=j-1;
        while(j<ts.size()&&ts[j].role=="brace")++j;
        arms.emplace_back(a,j-1);
    }
    const Point n=pass.targets.front().axis.normalized();
    const Point plane=pass.targets.front().p;
    auto lateral=[&](Point v)->Point{return v-n*v.dot(n);};
    auto dst=[&](Point a,Point b){return lateral(a-b).squaredNorm();};
    if(arms.size()<2)throw std::runtime_error("Missing junction arms on the printed cap");
    const auto ranges=pass.terminalRanges;
    auto closest=[&](Point p,Point tip){
        return *std::min_element(arms.begin(),arms.end(),[&](Arm a,Arm b){
            auto score=[&](Arm r){
                double approach=1.e100;
                for(Index j=r.first;j<=r.second;++j)approach=std::min(approach,dst(ts[j].p,tip));
                return approach+std::min(dst(ts[r.first].p,p),dst(ts[r.second].p,p));
            };
            return score(a)<score(b);
        });
    };
    const Point transverse=n.cross(pass.targets[ranges[1]].p-pass.targets[ranges[0]].p).normalized();
    auto middle=[&](int k)->Point{
        return .5*(pass.targets[ranges[2*k]].p+pass.targets[ranges[2*k+1]].p);
    };
    const bool innerPositive=transverse.dot(middle(0)-middle(1))>0;
    for(int lane=0;lane<2;++lane){
        Index a=ranges[2*lane],b=ranges[2*lane+1];
        const Point from=pass.targets[a].p,to=pass.targets[b].p;
        const Point dir=lateral(to-from).normalized();
        auto leg=[&](Point mouth,Point opposite){
            Arm arm=closest(mouth,.5*(mouth+opposite));Line line;
            for(Index j=arm.first;j<=arm.second;++j)line.push_back(ts[j].p);
            const bool frontPositive=transverse.dot(line.front()-line.back())>0;
            if(frontPositive!=(lane==0?innerPositive:!innerPositive))std::reverse(line.begin(),line.end());
            // The crosswise segment at the slot separates the two brace faces.
            const Point along=lateral(opposite-mouth).normalized();
            double best=-1.e100;Index tip=0;
            for(Index j=1;j+1<line.size();++j){
                double depth=std::min(along.dot(line[j]-mouth),along.dot(line[j+1]-mouth));
                if(depth>best){best=depth;tip=j;}
            }
            line.resize(tip+1);return line;
        };
        Line left=leg(from,to),right=leg(to,from);
        left.insert(left.end(),right.rbegin(),right.rend());
        std::vector<double> station;
        for(const Point& p:left)station.push_back(dir.dot(p-left.front()));
        if(!std::is_sorted(station.begin(),station.end()) || station.back()<=0)
            throw std::runtime_error("Printed cap junction lanes reverse before their meeting point");
        for(Index j=a;j<=b;++j){
            auto& target=pass.targets[j];
            double u=std::clamp(dir.dot(target.p-from)/dir.dot(to-from),0.,1.);
            double s=u*station.back();
            Index k=std::clamp<Index>(std::lower_bound(station.begin(),station.end(),s)-station.begin(),1,left.size()-1);
            Point foot=blend(left[k-1],left[k],(s-station[k-1])/std::max(1.e-12,station[k]-station[k-1]));
            double h=n.dot(plane-foot);
            if(h<=0)throw std::runtime_error("First extension brace intersects cap");
            target.p=foot+h*n;target.height=h;
        }
    }
}
inline void generate(std::vector<Move>& moves,const Move& first,const zTsIO::SlicerUSDInput& input,bool seatCap,std::function<void(size_t,Move&,const std::vector<size_t>&)> deform={}){
    std::vector<Plan> plans;
    std::vector<const Move*> pending;
    for(auto& m:moves){
        if(!full(m)){pending.push_back(&m==&moves.front()?&first:&m);continue;}
        plans.push_back(prepare(m,pending,input.PrintSettings.InnerResampleLength,input.PrintSettings.ResampleLength));
        pending.clear();
    }
    finalize(plans);
    if(deform){
        size_t row=0;
        for(auto& plan:plans)if(plan.move->role=="lower"){
            std::vector<size_t> locked;
            for(const auto& block:plan.blocks)for(const auto& run:block.runs){
                locked.push_back(run.a);locked.push_back(run.b);
            }
            deform(++row,*plan.move,locked);
        }
    }
    sampleBedWalls(moves.front(),input);
    Index row=0;
    for(auto& m:moves){
        if(full(m)){++row;continue;}
        if(&m==&moves.front())continue;
        const auto& hi=plans.at(row);
        const Plan* low=row && plans[row-1].move->role==hi.move->role?&plans[row-1]:nullptr;
        rebuild(m,low,hi,input.PrintSettings.InnerResampleLength);
        if(seatCap && !low && row && m.role=="extension_partial" && m.terminalBrace==3)
            seatJunction(m,*plans[row-1].move);
    }
}
}
