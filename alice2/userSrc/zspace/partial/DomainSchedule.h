#pragma once
#include "DomainSearch.h"
#include "DomainRoutes.h"
#include "DomainContact.h"
namespace domain {
struct Patch {size_t start,end;Job paths;std::vector<Move> moves;int change=0;};
struct Diagnostics {size_t keep=0,more=0,less=0,rails=0,unsupported=0,preparations=0,anchors=0,routes=0,crossed=0,contactMiss=0,partialFail=0,windowFail=0,accepted=0;};
// Transport the schedule with the authored section. At a shared brace both
// sides have one elevation. Fade the displacement into the neighbouring wall
// across one bead width instead of introducing a step at the attachment.
Course warp(const Course& base,const Course& local,const Region& region,const Region& all){
    Course c=base;auto borders=boundaries(region,all);
    for(size_t h=0;h<c.size();++h){
        bool wall=h==0||h+1==c.size();
        Chart chart(base,h==0?0:base.size()-1);
        for(size_t j=0;j<c[h].points.size();++j){
            Point p=c[h].points[j];double u=0;
            if(wall)u=region.count(chart.key(double(j)))?1.:0.;
            else{
                for(const auto& k:region){auto b=k;b[h-1]=k[h-1]=='1'?'0':'1';if(all.count(b)){u=1;break;}}
            }
            for(auto id:borders){const auto& l=base[id].points;
                for(size_t t=1;t<l.size();++t)u=std::max(u,1.-(p-nearestOnLine(p,l[t-1],l[t])).norm()/base[h].width);}
            c[h].points[j]=blend(p,local[h].points[j],std::clamp(u,0.,1.));
        }
        if(wall)c[h].points.back()=c[h].points.front();
    }
    return c;
}
Move sampled(const Course& path,const Course& current,const Course& below,double outer,double inner){
    return sampleJob(Job{Course{},path},Job{below,current},{},2,outer,inner).front();
}
struct Support {Course path;Move move;std::vector<Rail> rails;std::vector<BeadFacet> top;};
bool buildSupport(Support& s,const Job& routes,const Job& g,const std::vector<Move>& moves,size_t lo,
                  const std::vector<size_t>& cut,double slot,bool alt,double wall,double inner,const Support* earlier=nullptr){
    s.path=routes[lo];if(!closeRails(s.path,g[lo],cut,slot,alt,s.rails))return false;
    s.move=sampled(s.path,g[lo],g[lo-1],wall,inner);
    // The two retained wall runs already exist. Start with the new material
    // at each slit: no prior bead directly under a new tip means no support.
    for(auto& r:s.rails){
        Point q=r.joint;Point delta=layerAdvance(q,g[lo],g[lo-1],"brace",true);
        if(delta.norm()<1e-6)return false;
        BeadHit present=closestBead(q,moves[lo-1],"brace"),below=closestBead(q-delta,earlier?earlier->move:moves[lo-2],"brace");
        if(present.d2>present.width*present.width*.25 && below.d2>below.width*below.width*.25)return false;
    }
    // Check edited facets first. Unchanged regions can use the identical
    // original bottom surface. Added material must contact the actual layer below.
    auto under=earlier?earlier->top:beadSurface(moves[lo-2],true),original=beadSurface(moves[lo-1],false);
    if(under.empty()||original.empty())return false;
    auto combined=original;combined.insert(combined.end(),under.begin(),under.end());
    if(!footprintCovered(s.move,combined)){
        std::vector<double> spread(s.move.targets.size(),0);
        for(size_t i=0;i<s.move.targets.size();++i){
            auto& t=s.move.targets[i];if(t.role!="brace")continue;
            bool changed=true;auto hit=closestBead(t.p,moves[lo-1],"brace");
            if(hit.d2<1e-10)changed=false;
            if(changed && !fitSample(s.move,i,under,2*t.height,spread[i]))return false;
        }
        if(!seated(s.move,combined,spread))return false;
    }
    s.top=beadSurface(s.move,true);return !s.top.empty();
}
bool assignContact(Move& m,const std::vector<BeadFacet>& below,double limit){
    if(below.empty())return false;RayTree index(below);
    for(auto& t:m.targets){
        double h=index.distance(t.p,t.axis,limit);
        if(!std::isfinite(h)||h<1e-5)return false;t.height=h;
    }
    if(footprintCovered(m,below))return true;
    std::vector<double> spread(m.targets.size());
    for(size_t i=0;i<m.targets.size();++i)if(!fitSample(m,i,below,limit,spread[i],&index))return false;
    return seated(m,below,spread);
}
struct Errors{double mass[2]{},sum[2]{},peak[2]{};};
void measure(Errors& e,const Move& m,double target){
    for(size_t i=1;i<m.targets.size();++i){auto& p=m.targets[i];int t=p.role=="inner"?0:p.role=="outer"?1:-1;if(t<0)continue;
        double w=(p.p-m.targets[i-1].p).norm(),err=std::abs(p.height-target);
        e.mass[t]+=w;e.sum[t]+=err*w;e.peak[t]=std::max(e.peak[t],err);}
}
// Subdivide at authored attachments on every section in the window. Warping
// only the original polygon corners can move a brace end off its wall.
Job refineWindow(const Job& g,size_t lo,size_t hi){
    Job window(g.begin()+lo,g.begin()+hi+1);
    for(size_t wall:{size_t(0),g[lo].size()-1}){
        std::vector<double> knots;size_t last=g[lo][wall].points.size()-1;
        for(size_t j=0;j<=last;++j)knots.push_back(double(j));
        for(const auto& c:window){Chart chart(c,wall);for(auto [a,b]:chart.cuts)for(double t:{a,b}){
            t=std::clamp(t,0.,double(last));knots.push_back(t);size_t j=std::min(last-1,size_t(t));
            double len=(c[wall].points[j+1]-c[wall].points[j]).norm();if(len<1e-6)continue;
            knots.push_back(std::max(double(j),t-c[wall].width/len));knots.push_back(std::min(double(j+1),t+c[wall].width/len));
        }}
        std::sort(knots.begin(),knots.end());knots.erase(std::unique(knots.begin(),knots.end(),[](double a,double b){return std::abs(a-b)<1e-7;}),knots.end());
        for(auto& c:window){auto l=c[wall].points;Line dense;for(double t:knots){
            size_t j=std::min(last-1,size_t(t));dense.push_back(blend(l[j],l[j+1],t-j));
        }c[wall].points=std::move(dense);}
    }return window;
}
bool simpleTrace(const Move& m){
    for(size_t i=1;i<m.targets.size();++i){Point a=m.targets[i-1].p,u=m.targets[i].p-a;
        for(size_t j=i+2;j<m.targets.size();++j){Point b=m.targets[j-1].p,v=m.targets[j].p-b;
            Point d=a-b;double uu=u.squaredNorm(),vv=v.squaredNorm(),uv=u.dot(v),den=uu*vv-uv*uv;
            if(uu<1e-16||vv<1e-16)return false;
            double t=den>1e-12*uu*vv?std::clamp((uv*v.dot(d)-vv*u.dot(d))/den,0.,1.):0.;
            double h=std::clamp((v.dot(d)+uv*t)/vv,0.,1.);t=std::clamp((uv*h-u.dot(d))/uu,0.,1.);
            if((d+t*u-h*v).squaredNorm()<1e-8)return false;
        }
    }return true;
}
bool construct(Patch& patch,const Plan& p,const Support& support,const Job& job,const Job& guides,
               const std::vector<Move>& moves,double target,double wall,double inner,Diagnostics& audit,bool synchronise){
    const size_t lo=p.start,hi=lo+p.count;Region region=partialRegion(p);
    auto runs=pieces(support.path,guides[lo],region,p.all,support.rails);
    if(runs.empty())return false;
    Course path;std::vector<bool> used(runs.size());if(!orderParts(runs,support.rails,path,used,0,false))return false;
    ++audit.routes;
    const double first=p.change>0?double(p.count)/(p.count+1):1.;
    Course guide=section(guides,lo+first);
    Course partialPath;Move partial;
    double limit=0;for(size_t k=lo;k<hi;++k)for(auto& t:moves[k].targets)limit=std::max(limit,t.height);
    limit*=p.count;
    bool ok=false;
    for(bool lift:{false,true}){
        if(!lift){partialPath=transportPath(path,guides[lo],guide);
            partial=sampled(partialPath,guide,guides[lo],wall,inner);
        }else{
            // Transport a sample directly from its bearing point along the
            // local advance. This removes the tangential slide produced by
            // interpolating the same parameter on a changing guide segment.
            partialPath.clear();partial=Move{{},"partial",0};bool valid=true;
            for(auto& stroke:path){Line ln;size_t owner=stroke.role=="brace"?braceOwner(guides[lo],stroke.points[stroke.points.size()/2]):
                    stroke.role=="inner"?0:guide.size()-1;
                double width=guide[owner].width;
                for(size_t j=1;j<stroke.points.size();++j){
                    Point a=stroke.points[j-1],b=stroke.points[j];double len=(b-a).norm();if(len<1e-6)continue;
                    int n=std::max(1,int(std::ceil(len/(stroke.role=="outer"||stroke.role=="wall_return"?wall:inner))));
                    for(int u=ln.empty()?0:1;u<=n;++u){
                        Point foot=blend(a,b,double(u)/n),delta=-layerAdvance(foot,guides[lo],guide,stroke.role,true);
                        double h=delta.norm();if(h<1e-6||!std::isfinite(h)){valid=false;break;}
                        Point point=foot+delta;if(ln.empty()&&!partial.targets.empty())point=partial.targets.back().p;
                        ln.push_back(point);if(ln.size()==1&&!partial.targets.empty())continue;
                        partial.targets.push_back({point,delta/h,h,width,stroke.role});
                    }if(!valid)break;
                }if(!valid||ln.size()<2){valid=false;break;}partialPath.push_back({std::move(ln),width,stroke.role});
            }
            if(!valid)continue;
        }
        if(!simpleTrace(partial)){++audit.crossed;continue;}
        if(!assignContact(partial,support.top,limit)){++audit.contactMiss;continue;}
        ok=true;break;
    }
    if(!ok){++audit.partialFail;return false;}
    partial.role="partial";partial.localReview="Supported partial course bounded by authored bracing";
    Patch staged{lo,hi,{support.path,partialPath},{support.move,partial},p.change};
    staged.moves.front().localReview="Prior brace trim repositioned for regional schedule";
    auto half=beadSurface(partial,true),below=support.top;below.insert(below.end(),half.begin(),half.end());
    // The first full pass following a partial sees two possible support heights.
    // Fixed top and bottom sections keep the neighbouring windows registered.
    Job window=refineWindow(guides,lo,hi);Course prev=window.front();Errors original,trial;
    for(size_t k=lo;k<hi;++k)measure(original,moves[k],target);
    measure(trial,partial,target);
    for(int j=p.change>0?1:2;j<=p.count;++j){
        size_t k=lo+j;double t=double((j+p.change)*p.count)/(p.count+p.change);
        Course now=j==p.count?window[j]:synchronise?section(window,t):warp(window[j],section(window,t),p.cells,p.all);
        Course full=j==p.count?job[k]:transportPath(job[k],window[j],now);
        Move m=sampled(full,now,prev,wall,inner);
        if(j==p.count){
            const auto& fixed=moves[k-1];if(m.targets.size()!=fixed.targets.size())return false;
            for(size_t i=0;i<m.targets.size();++i)m.targets[i].axis=fixed.targets[i].axis;
        }
        Move nominal=m;
        if(!assignContact(m,below,limit)){
            auto gaps=oldOpenings(moves[k-1],moves[k-2]);auto permitted=below;
            permitted.insert(permitted.end(),gaps.begin(),gaps.end());
            m=nominal;
            // Only exempt an unchanged baseline bottom. No fitted penetration
            // or raised underside is allowed to borrow a pre-existing opening.
            for(auto& t:m.targets){double h=firstBeadContact(t.p,t.axis,permitted,limit);
                if(!std::isfinite(h)){++audit.windowFail;return false;}t.height=h;}
            if(!footprintCovered(m,permitted)){++audit.windowFail;return false;}
        }
        measure(trial,m,target);below=beadSurface(m,true);prev=std::move(now);
        m.localReview="Full course registered to adjacent brace-bounded region";
        staged.paths.push_back(std::move(full));staged.moves.push_back(std::move(m));
    }
    for(int t=0;t<2;++t)if(trial.mass[t]<=0||original.mass[t]<=0||
        trial.sum[t]/trial.mass[t]>=original.sum[t]/original.mass[t]-1e-6||
        trial.peak[t]>original.peak[t]+1e-6){++audit.windowFail;return false;}
    // Keep the last course's TCPs and bead top identical at the upper interface.
    auto& last=staged.moves.back();auto& ref=moves[hi-1];
    if(last.targets.size()!=ref.targets.size())return false;
    for(size_t i=0;i<ref.targets.size();++i)
        if((last.targets[i].axis-ref.targets[i].axis).norm()>1e-6)return false;
    patch=std::move(staged);return true;
}
size_t optimize(Job& job,std::vector<Move>& moves,const Job& guides,size_t boundary,double target,double wall,double inner){
    if(boundary<6||guides.front().size()<3)return 0;
    std::vector<Plan> proposals;Diagnostics audit;
    double widest=0;for(auto& s:guides.front())widest=std::max(widest,s.width);
    int maxW=std::min<int>(boundary-3,std::max(4,int(std::ceil(2*widest/target))));
    for(int w=2;w<=maxW;w*=2)for(size_t lo=2;lo+w<boundary;++lo){
        auto batch=search(guides,lo,w,target,wall);
        for(auto& q:batch){if(q.change>0)++audit.more;else ++audit.less;proposals.push_back(std::move(q));}
    }
    std::stable_sort(proposals.begin(),proposals.end(),[](const auto& a,const auto& b){return a.gain>b.gain;});
    // Cache independently verified trim variants across overlapping windows.
    using CacheKey=std::tuple<size_t,std::vector<size_t>,bool,int>;
    std::map<CacheKey,std::shared_ptr<Support>> cache;std::vector<Patch> accepted;std::map<CacheKey,std::shared_ptr<Support>> direct;std::map<CacheKey,std::shared_ptr<Support>> preparation;
    std::map<std::pair<size_t,std::vector<size_t>>,std::vector<Support>> asPrinted;
    size_t originalRoutes=0,originalPartialFail=0,originalWindows=0;
    auto anchor=[&](size_t start,const std::vector<size_t>& cuts,bool side,int n)->std::shared_ptr<Support>{
        CacheKey key{start,cuts,side,n};auto it=direct.find(key);if(it!=direct.end())return it->second;
        auto s=std::make_shared<Support>();++audit.preparations;
        try{if(!buildSupport(*s,job,guides,moves,start,cuts,.5*n,side,wall,inner))s.reset();}
        catch(const std::runtime_error&){s.reset();}
        direct.emplace(key,s);return s;
    };
    for(auto& p:proposals){
        if(std::any_of(accepted.begin(),accepted.end(),[&](auto& a){return p.start<=a.end+2&&a.start<=p.start+p.count+1;}))continue;
        Region region=partialRegion(p);auto cut=boundaries(region,p.all);bool done=false;
        // A gap between U-turn centrelines does not imply a gap in the solid
        // deposited footprint. Probe returns across the width of the original
        // brace before changing its trim. Include the authored brace centre.
        auto& options=asPrinted[{p.start,cut}];
        if(options.empty()){
            std::vector<Rail> l,r;Course left=job[p.start],right=left;
            if(closeRails(left,guides[p.start],cut,.5,false,l)&&closeRails(right,guides[p.start],cut,.5,true,r)){
                Support seed;seed.path=job[p.start];seed.move=moves[p.start-1];seed.top=beadSurface(seed.move,true);
                for(double fraction:{.5,0.,1.,.25,.75}){
                    auto opt=seed;
                    for(size_t b=0;b<l.size();++b){
                        RouteMeasure a(l[b].path),c(r[b].path);
                        std::vector<double> knots=arc(l[b].path);auto rightKnots=arc(r[b].path);
                        knots.insert(knots.end(),rightKnots.begin(),rightKnots.end());
                        std::sort(knots.begin(),knots.end());knots.erase(std::unique(knots.begin(),knots.end(),[](double x,double y){return std::abs(x-y)<1e-6;}),knots.end());
                        Rail rail=l[b];rail.path.clear();for(double t:knots)rail.path.push_back(blend(a.sample(t*a.total()),c.sample(t*c.total()),fraction));
                        opt.rails.push_back(std::move(rail));
                    }
                    options.push_back(std::move(opt));
                }
                // A cell between two braces has two disjoint perimeter arcs.
                // Its inner arcs and outer arcs may require three crossings.
                // Allow both distinct lanes of one boundary brace, or of all
                // boundary braces; never print the same lane twice.
                for(size_t extra=0;extra<=l.size();++extra){
                    auto opt=seed;for(size_t i=0;i<l.size();++i){
                        opt.rails.push_back(l[i]);
                        if(i==extra || extra==l.size())opt.rails.push_back(r[i]);
                    }
                    if(extra==l.size()&&l.size()==1)continue;
                    options.push_back(std::move(opt));
                }
            }
        }
        for(const auto& opt:options){
            Patch patch;auto before=audit;
            try{if(construct(patch,p,opt,job,guides,moves,target,wall,inner,audit,false)||
                   construct(patch,p,opt,job,guides,moves,target,wall,inner,audit,true)){
                    patch.moves.front()=moves[p.start-1];accepted.push_back(std::move(patch));done=true;++originalWindows;
                }}catch(const std::runtime_error&){++audit.windowFail;}
            originalRoutes+=audit.routes-before.routes;originalPartialFail+=audit.partialFail-before.partialFail;if(done)break;
        }
        for(bool alt:{false,true})for(int n:{1,0,2}){
            if(done)continue;
            auto key=CacheKey{p.start,cut,alt,n};auto found=cache.find(key);
            if(found==cache.end()){
                ++audit.rails;auto s=anchor(p.start,cut,alt,n);bool viable=static_cast<bool>(s);
                if(!viable&&p.start>2){
                    // A previously staggered slit can require one more support
                    // course. Change it only if it is itself seated on old material.
                    for(int prevSlot:{1,0,2}){auto lower=anchor(p.start-1,cut,alt,prevSlot);if(!lower)continue;
                        s=std::make_shared<Support>();try{viable=buildSupport(*s,job,guides,moves,p.start,cut,.5*n,alt,wall,inner,lower.get());}
                        catch(const std::runtime_error&){viable=false;}
                        if(viable){preparation.emplace(key,lower);++audit.anchors;break;}
                    }
                }
                if(!viable){s.reset();++audit.unsupported;}
                found=cache.emplace(std::move(key),std::move(s)).first;
            }
            if(!found->second)continue;
            Patch patch;try{if(construct(patch,p,*found->second,job,guides,moves,target,wall,inner,audit,false)||
                construct(patch,p,*found->second,job,guides,moves,target,wall,inner,audit,true)){
                auto it=preparation.find(key);if(it!=preparation.end()){
                    auto& pre=*it->second;--patch.start;patch.paths.insert(patch.paths.begin(),pre.path);
                    patch.moves.insert(patch.moves.begin(),pre.move);
                }
                accepted.push_back(std::move(patch));done=true;
            }}catch(const std::runtime_error&){++audit.windowFail;}
        }
    }
    std::sort(accepted.begin(),accepted.end(),[](auto& a,auto& b){return a.start>b.start;});
    for(auto& a:accepted){
        job.erase(job.begin()+a.start,job.begin()+a.end+1);
        job.insert(job.begin()+a.start,a.paths.begin(),a.paths.end());
        moves.erase(moves.begin()+a.start-1,moves.begin()+a.end);
        moves.insert(moves.begin()+a.start-1,a.moves.begin(),a.moves.end());
    }
    for(size_t i=0;i<moves.size();++i)moves[i].layer=int(i);
    std::cout<<"Regional optimizer: insert candidates="<<audit.more<<", trim candidates="<<audit.less
             <<", trim variants="<<audit.rails<<", unsupported prior="<<audit.unsupported
             <<", distinct single-course support trials="<<audit.preparations<<", two-layer preparations="<<audit.anchors<<", connected routes="<<audit.routes<<", unsupported partial="<<audit.partialFail
             <<", existing-brace routes="<<originalRoutes<<", existing-brace partial rejected="<<originalPartialFail<<", accepted on existing brace="<<originalWindows
             <<", crossing traces="<<audit.crossed<<", contact failures="<<audit.contactMiss<<", full window rejected="<<audit.windowFail<<", accepted windows="<<accepted.size()<<std::endl;
    return accepted.size();
}
}
