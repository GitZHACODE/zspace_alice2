#pragma once
namespace seamCourses {
// Minimum distance between corresponding wall edges. Include interior/interior
// minima as well as endpoints. Solver rails identify homologous edges.
double pitch(const Course& a,const Course& b){
    double low=std::numeric_limits<double>::infinity();
    for(size_t s:{size_t(0),a.size()-1})for(size_t j=1;j<a[s].points.size();++j){
        Point p=a[s].points[j-1],q=b[s].points[j-1];
        Point u=a[s].points[j]-p,v=b[s].points[j]-q,w=p-q;
        double A=u.squaredNorm(),B=u.dot(v),C=v.squaredNorm();
        if(A<1e-12||C<1e-12)continue;
        auto eval=[&](double x,double y){low=std::min(low,(w+x*u-y*v).norm());};
        for(double t:{0.,1.}){eval(t,std::clamp(v.dot(w+t*u)/C,0.,1.));eval(std::clamp(-u.dot(w-t*v)/A,0.,1.),t);}
        double det=A*C-B*B;
        if(det>1e-12*A*C){double x=(B*v.dot(w)-C*u.dot(w))/det,y=(A*v.dot(w)-B*u.dot(w))/det;
            if(x>0&&x<1&&y>0&&y<1)eval(x,y);}
    }
    if(!std::isfinite(low))throw std::runtime_error("Empty wall when sizing seam courses");return low;
}
void space(Job& job,double target,int maximumCourses=std::numeric_limits<int>::max()){
    if(job.size()<2||!(target>0))throw std::runtime_error("Invalid seam scheduling domain");
    std::vector<double> d{0};for(size_t i=1;i<job.size();++i)d.push_back(d.back()+pitch(job[i-1],job[i]));
    const int n=std::min(maximumCourses,std::max(1,int(std::round(d.back()/target))));
    {
        Job out{job.front()};double lo=1e100;
        for(int i=1;i<=n;++i){
            if(i==n)out.push_back(job.back());else{
                double s=d.back()*i/n;size_t j=std::upper_bound(d.begin(),d.end(),s)-d.begin();
                out.push_back(domain::section(job,j-1+(s-d[j-1])/(d[j]-d[j-1])));
            }
            lo=std::min(lo,pitch(out[out.size()-2],out.back()));
        }
        {std::cout<<"Seam base: "<<n<<" full, minimum corresponding wall pitch "<<lo<<" mm"<<std::endl;job.swap(out);return;}
    }
}
// Borrow excess advance from subsequent full intervals. End sections stay fixed.
// On a seam-side rail with N original gaps and one added deposition, the first
// full interval holds two shares, and the next N-1 intervals hold one each.
size_t phaseWindows(Job& g,const Job& routed,size_t boundary,double target,std::vector<std::pair<size_t,size_t>>& bands){
    Job base=g;size_t windows=0;
    for(size_t lo=1;lo+1<boundary;){
        const auto& src=base[lo];const auto anchor=routed[lo].front().points.front();
        double seamLength=0;size_t hi=lo;
        for(size_t k=lo+1;k<boundary;++k){
            Point seam=routed[k].front().points.front();
            seamLength+=layerAdvance(seam,base[k],base[k-1],"inner",true).norm();
            if(seamLength>=(k-lo+1)*target){hi=k;break;}
        }
        if(hi==lo){++lo;continue;}
        if(hi==lo+1){bands.emplace_back(lo,hi);lo=hi;continue;}
        size_t n=hi-lo;
        auto dist=[&](size_t s,size_t j){
            std::vector<double> v{0};
            for(size_t k=lo+1;k<=hi;++k)v.push_back(v.back()+layerAdvance(base[k][s].points[j],base[k],base[k-1],src[s].role,true).norm());
            return v;
        };
        // Stop propagation behind a short wall sector even if a disconnected
        // sector beyond it would also benefit. Work in cyclic boundary order.
        size_t count=src.front().points.size()-1;
        std::vector<double> cap(count),reach(count);
        for(size_t j=0;j<count;++j)
            cap[j]=std::clamp((std::min(dist(0,j).back(),dist(src.size()-1,j).back())-n*target)/target,0.,1.);
        size_t start=size_t(rimParameter(Line(src.front().points.begin(),src.front().points.end()-1),anchor))%count;
        for(int dir:{1,-1}){
            double w=1;for(size_t h=0;h<count;++h){size_t j=dir==1?(start+1+h)%count:(start+count-h)%count;
                w=std::min(w,cap[j]);reach[j]=std::max(reach[j],w);}
        }
        RouteMeasure wall(src.front().points);
        for(size_t s=0;s<src.size();++s)for(size_t j=0;j<src[s].points.size();++j){
            auto v=dist(s,j);double mass=v.back();if(mass<1e-8)continue;
            double weight=reach[j%count];
            if(s>0&&s+1<src.size()){
                auto along=[&](const Point& p){double t=wall.nearest(p);auto it=std::upper_bound(wall.at.begin(),wall.at.end(),t);
                    size_t i=std::min(count-1,size_t(it-wall.at.begin()-1));
                    double f=(t-wall.at[i])/std::max(1e-9,wall.at[i+1]-wall.at[i]);return (1-f)*reach[i]+f*reach[(i+1)%count];};
                auto knots=arc(src[s].points);weight=(1-knots[j])*along(src[s].points.front())+knots[j]*along(src[s].points.back());
            }
            for(size_t i=1;i<n;++i){
                double budget=mass-(n-i)*std::max(target,mass/(n+1));
                double t=std::clamp(v[i]+weight*std::max(0.,budget-v[i]),0.,mass);
                size_t k=std::min(n,size_t(std::upper_bound(v.begin(),v.end(),t)-v.begin()));
                g[lo+i][s].points[j]=blend(base[lo+k-1][s].points[j],base[lo+k][s].points[j],(t-v[k-1])/std::max(1e-10,v[k]-v[k-1]));
            }
        }
        bands.emplace_back(lo,hi);++windows;lo=hi;
    }
    std::cout<<"Seam redistribution: "<<windows<<" windows"<<std::endl;return windows;
}
struct Arm {Course path;Move move;size_t capFirst=0,capLast=0;bool capSupported=false,allSupported=false;};
// Work outward from the two physical seam lips on the deposited course. Each
// arm turns locally onto the parallel outer bead, without closing the seam slot.
Arm arm(const Course& lower,const Course& g,const Course& upper,bool reverse,double target,double step,double outerStep,
        const std::vector<BeadFacet>& support,bool homologous=false,double maxLength=1e100,bool interpolateEnd=false,double outerCut=-1.,bool drawn=false,double innerTrim=0.){
    Arm a;Course inside(lower.begin(),lower.end()-2);if(reverse)inside=domain::reversed(inside);
    Line out=lower.back().points;if(!reverse)std::reverse(out.begin(),out.end());RouteMeasure outer(out);
    auto delta=[&](const Point& p,const std::string& role)->Point{return -layerAdvance(p,g,upper,role,true);};
    double last=0;Course prefix;bool stop=false,atCut=false;
    if(drawn){
        // Cut at exactly the authored outer station. The corresponding
        // inner endpoint is on the contiguous inner pass on the same side.
        if(inside.size()!=1 || !(maxLength>1e-6 && maxLength<outer.total()))return {};
        RouteMeasure in(inside.front().points);
        double station=in.nearest(outer.sample(maxLength))-innerTrim;
        if(station<=1e-6 || station>=in.total() || station>in.total()*.5+2*lower.back().width)return {};
        prefix.push_back({in.sub(0,station),inside.front().width,"inner"});
    }else for(auto& s:inside){
        if(s.role=="brace"){
            // Include the entire trim detour when splitting improves the local
            // deviation from the target. Never place a turn inside a slot.
            bool ok=true;for(auto& p:s.points){double h=delta(p,s.role).norm();if(target>0 && std::abs(.5*h-target)>std::abs(h-target))ok=false;}
            if(!ok)break;prefix.push_back(s);continue;
        }
        Line pts{s.points.front()};
        for(size_t j=1;j<s.points.size()&&!stop;++j){
            Point x=s.points[j-1],y=s.points[j];int n=std::max(1,int(std::ceil((y-x).norm()/step)));
            for(int i=0;i<=n;++i){
                Point p=blend(x,y,double(i)/n);double t=outer.nearest(p);
                // Resolve the global station inside this mapped segment. An
                // outer nearest-point jump at a corner is not a valid chord.
                if(interpolateEnd && g.front().advanceToNext && t>maxLength && last<maxLength && i>0){
                    Point lo=pts.back(),hi=p;
                    for(int it=0;it<26;++it){
                        Point mid=.5*(lo+hi);
                        if(outer.nearest(mid)<=maxLength)lo=mid;else hi=mid;
                    }
                    if((lo-pts.back()).norm()>1e-4)pts.push_back(lo);
                    atCut=true;
                    stop=true;break;
                }
                // Bisect the two seam-directed searches in arclength. A
                // width of clearance prevents the two returns overlapping.
                if(t<last-1e-5 || t>std::min(maxLength,(outer.total()-s.width)*.5) ||
                   [&](){double h=std::min(delta(p,"inner").norm(),delta(outer.sample(t),"outer").norm());return target>0 && std::abs(.5*h-target)>std::abs(h-target);}()){stop=true;break;}
                if((pts.back()-p).norm()>1e-5)pts.push_back(p);
                last=t;
            }
        }
        if(pts.size()>1)prefix.push_back({pts,s.width,"inner"});
        if(stop)break;
    }
    // A return must terminate on wall, never in a brace or in the seam opening.
    while(!prefix.empty()&&prefix.back().role!="inner")prefix.pop_back();
    if(prefix.empty())return a;
    const Point end=prefix.back().points.back();last=outer.nearest(end);
    // At a convex corner the inner vertex projects onto two different
    // outer edges. Preserve the continuous outer station through that fan
    // only when the connector remains short. Both passes are validated later.
    const double w=lower.back().width;
    if(outerCut>0.)maxLength=outerCut;
    if(atCut && std::abs(maxLength-last)<=2*w &&
       maxLength<=(outer.total()-w)*.5 && (outer.sample(maxLength)-end).norm()<=1.5*w)
        last=maxLength;
    if(drawn)last=maxLength;
    if((!drawn && last<2*w) || last>=outer.total())return a;
    Line back=outer.sub(0,last);std::reverse(back.begin(),back.end());
    const size_t cap=prefix.size();prefix.push_back({{end,back.front()},lower.back().width,"wall_return"});
    prefix.push_back({std::move(back),lower.back().width,"outer"});
    a.move.role="partial";a.move.layer=0;
    for(size_t k=0;k<prefix.size();++k){
        auto& s=prefix[k];Line line;const auto& l=s.points;
        if(k==cap)a.capFirst=a.move.targets.size()-1;
        for(size_t j=1;j<l.size();++j){
            int n=std::max(1,int(std::ceil((l[j]-l[j-1]).norm()/(s.role=="outer"?outerStep:step))));
            for(int i=j==1?0:1;i<=n;++i){
                double f=double(i)/n;Point p=blend(l[j-1],l[j],f);
                auto lift=[&](const Point& q,const std::string& r)->Point{
                    return homologous?domain::transport(q,r,g,upper)-q:delta(q,r);};
                Point d;
                if(k==cap)d=blend(lift(l.front(),"inner"),lift(l.back(),"outer"),f);
                else d=lift(p,s.role);
                Point tcp=delta(p,s.role);if(k==cap)tcp=blend(delta(l.front(),"inner"),delta(l.back(),"outer"),f);
                if(tcp.norm()<1e-6)return {};
                Point top=p+.5*d;
                if(j==1&&i==0&&k)top=a.move.targets.back().p; // shared stroke vertex
                if(line.empty()||(line.back()-top).norm()>1e-6)line.push_back(top);
                if(a.move.targets.empty()||(a.move.targets.back().p-top).norm()>1e-6)
                    a.move.targets.push_back({top,tcp.normalized(),.5*tcp.norm(),s.width,s.role});
            }
        }
        if(k==cap)a.capLast=a.move.targets.size()-1;
        if(line.size()<2)return {};a.path.push_back({std::move(line),s.width,s.role});
    }
    // Sampling limits apply in the deposited frame, including transported corners.
    auto original=std::move(a.move.targets);auto& dense=a.move.targets;dense.push_back(original.front());
    size_t first=a.capFirst,lastCap=a.capLast;
    for(size_t i=1;i<original.size();++i){
        const auto& l=original[i-1];const auto& r=original[i];
        int n=std::max(1,int(std::ceil((r.p-l.p).norm()/(r.role=="outer"?outerStep:step))));
        for(int j=1;j<n;++j){double t=double(j)/n;Point axis=blend(l.axis,r.axis,t);
            if(axis.norm()<1e-6)return {};dense.push_back({blend(l.p,r.p,t),axis.normalized(),(1-t)*l.height+t*r.height,r.width,r.role});}
        dense.push_back(r);if(i==first)a.capFirst=dense.size()-1;if(i==lastCap)a.capLast=dense.size()-1;
    }
    // A chart split within the trace tolerance of a second split makes
    // two adjacent segments look non-adjacent to the crossing test.
    // Keep both lips and turn endpoints fixed. Only merge redundant
    // samples on the same stroke, then run the original crossing check.
    if(drawn&&!domain::simpleTrace(a.move)){
        const double tol=1.01e-4;
        for(size_t i=1;i<dense.size();){
            if((dense[i].p-dense[i-1].p).norm()>=tol){++i;continue;}
            auto fixed=[&](size_t j){return j==0||j==a.capFirst||j==a.capLast||j+1==dense.size();};
            size_t remove=fixed(i)?i-1:i;
            if(fixed(remove)||dense[remove].role!=dense[remove+1].role){++i;continue;}
            if(remove<a.capFirst)--a.capFirst;
            if(remove<a.capLast)--a.capLast;
            dense.erase(dense.begin()+remove);
            if(i>1)--i;
        }
    }
    if(!domain::simpleTrace(a.move))return {};
    // Use the cross-sections of the entire swept bead. An isolated cap has
    // different end tangents and shoulders and is not the printed footprint.
    auto surface=beadSurface(a.move,true);if(surface.empty()||support.empty())return a;
    domain::RayTree tree(support);Move fitted=a.move;
    std::vector<double> spread(fitted.targets.size());bool complete=true,capOK=true;
    for(size_t i=0;i<fitted.targets.size();++i){
        auto& t=fitted.targets[i];Point left=i?surface[2*i-1][2]:surface.front()[0];
        Point right=i?surface[2*i-1][1]:surface.front()[1];
        double lo=1e100,hi=0;bool ok=true;
        for(Point p:{left,t.p,right}){
            double h=tree.distance(p,t.axis,4*t.height);if(!std::isfinite(h)||h<1e-5){ok=false;break;}
            lo=std::min(lo,h);hi=std::max(hi,h);
        }
        if(!ok){complete=false;if(i>=a.capFirst && i<=a.capLast)capOK=false;continue;}
        t.height=hi;spread[i]=hi-lo;
    }
    a.capSupported=capOK&&domain::seated(fitted,support,spread,a.capFirst,a.capLast);
    a.allSupported=a.capSupported&&complete&&domain::seated(fitted,support,spread);
    if(a.allSupported)a.move=std::move(fitted);
    return a;
}
#include "PairedWallSeam.h"
struct Stats {int arms=0,caps=0,seated=0,second=0;};
Stats preview(Job& job,std::vector<Move>& moves,const Job& guides,size_t boundary,double target,double outerStep,double step,const std::vector<std::pair<size_t,size_t>>& bands,bool /* reserved */=false){
    Stats stats;Job raw{job.front()};std::vector<Move> all;
    for(size_t k=1;k<job.size();++k){
        auto full=moves[k-1];std::vector<BeadFacet> patches;
        if(k>1&&k<boundary){
            auto support=beadSurface(moves[k-2],true);
            bool paired=guides[k].size()==2;
            if(paired && std::any_of(bands.begin(),bands.end(),[&](auto w){return k==w.first+1;})){
                // Both arms are required even if only one arm passes the height
                // test independently. Review the joined path over its full window.
                Arm arms[2];
                for(int side=0;side<2;++side){
                    arms[side]=arm(job[k-1],guides[k-1],guides[k],bool(side),target,step,outerStep,support);
                    if(arms[side].move.targets.empty())
                        arms[side]=arm(job[k-1],guides[k-1],guides[k],bool(side),0.,step,outerStep,support);
                }
                if(!arms[0].move.targets.empty()&&!arms[1].move.targets.empty()){
                    auto pastCorner=[](const Arm& a){
                        const Line& l=a.path.back().points;Point start=(l.back()-l[l.size()-2]).normalized();double remaining=0;
                        for(size_t j=1;j<l.size();++j){Point v=l[j]-l[j-1];if(v.norm()<1e-6)continue;
                            if(std::abs(v.normalized().dot(start))<.985 && remaining+v.norm()>=a.path.back().width)return true;
                            remaining+=v.norm();}return false;
                    };
                    if(!pastCorner(arms[0])||!pastCorner(arms[1])){arms[0].move.targets.clear();}
                }
                if(!arms[0].move.targets.empty()&&!arms[1].move.targets.empty()){
                    auto& prev=moves[k-2];
                    // The full outer traversal approaches the green side of
                    // the slot. Keep that side and its inner entry unchanged;
                    // never start at the preceding outer endpoint.
                    Point tangent=(prev.targets.back().p-prev.targets[prev.targets.size()-2].p).normalized();
                    auto direction=[&](const Arm& a){return tangent.dot((a.move.targets[1].p-a.move.targets.front().p).normalized());};
                    int first=direction(arms[1])>direction(arms[0]);
                    auto m=wallPair(arms[first],arms[1-first],guides[k-1],guides[k],step,outerStep);
                    if(!m.targets.empty()){m.layer=int(all.size());patches=beadSurface(m,true);
                        ++stats.arms;raw.push_back(sampledCourse(m));all.push_back(std::move(m));}
                }
            }
            if(!paired)for(bool rev:{false,true}){
                auto a=arm(job[k-1],guides[k-1],guides[k],rev,target,step,outerStep,support);
                if(!a.move.targets.empty()&&!a.allSupported){
                    auto b=arm(job[k-1],guides[k-1],guides[k],rev,target,step,outerStep,support,true);
                    if(b.allSupported||(b.capSupported&&!a.capSupported)){a=std::move(b);++stats.second;}
                }
                if(!a.move.targets.empty()&&!a.allSupported){
                    double length=RouteMeasure(a.path.back().points).total();
                    // Test earlier landing stations on the same seam arm, at
                    // one and two bead widths and at its half-length station.
                    for(double at:{length-a.path.back().width,length-2*a.path.back().width,.5*length}){
                        if(at<=2*job[k-1].back().width)continue;
                        auto b=arm(job[k-1],guides[k-1],guides[k],rev,target,step,outerStep,support,false,at);
                        if(!b.move.targets.empty()&&(b.allSupported||(b.capSupported&&!a.capSupported))){a=std::move(b);++stats.second;}
                        if(a.allSupported)break;
                    }
                }
                if(a.move.targets.empty())continue;
                ++stats.arms;stats.caps+=a.capSupported;stats.seated+=a.allSupported;
                a.move.localReview=a.allSupported?"Seam partial: modeled bead contact":"Preview only: incomplete bead contact";
                a.move.seamArm=rev?1:0; a.move.layer=int(all.size());auto f=beadSurface(a.move,true);patches.insert(patches.end(),f.begin(),f.end());
                raw.push_back(std::move(a.path));all.push_back(std::move(a.move));
            }
        }
        if(!patches.empty()){domain::RayTree tree(patches);
            for(auto& t:full.targets){double h=tree.distance(t.p,t.axis,t.height);if(std::isfinite(h)&&h>1e-5)t.height=std::min(h,t.height);}
        }
        full.layer=int(all.size());raw.push_back(job[k]);all.push_back(std::move(full));
    }
    job.swap(raw);moves.swap(all);
    if(guides.front().size()==2)std::cout<<"Continuous paired wall candidates: "<<stats.arms<<std::endl;
    else std::cout<<"Seam partials: "<<stats.arms<<" routes, "<<stats.caps<<" supported caps, "<<stats.seated<<" full footprints, "<<stats.second<<" alternate lifts"<<std::endl;
    return stats;
}
// Compare the sampled outcome across every full and partial move affected
// by a shift. Untouched sections and extension moves come from the base.
struct WallCost {double lo=1e100,loss=0,length=0;int arms=0;};
void add(WallCost& c,const Move& m,double target){
    c.arms+=m.role=="partial";for(size_t i=0;i<m.targets.size();++i){
        auto& t=m.targets[i];if(t.role!="inner"&&t.role!="outer"&&t.role!="seam_outer")continue;
        c.lo=std::min(c.lo,t.height);if(!i)continue;
        double l=(t.p-m.targets[i-1].p).norm();c.loss+=l*std::abs(t.height-target);c.length+=l;
    }
}
void choose(Job& paths,std::vector<Move>& moves,const Job& base,const std::vector<Move>& full,
            const std::vector<std::pair<size_t,size_t>>& bands,double target,Job* selected=nullptr,const Job* baseGuides=nullptr){
    std::vector<std::vector<size_t>> groups(base.size());size_t section=1;
    for(size_t i=0;i<moves.size();++i){groups.at(section).push_back(i);if(moves[i].role!="partial")++section;}
    if(section!=base.size())throw std::runtime_error("Mismatched seam schedule");
    std::vector<bool> use(base.size());int accepted=0;
    for(auto [lo,hi]:bands){
        WallCost proposed,original;
        for(size_t k=lo+1;k<=hi;++k){add(original,full[k-1],target);for(auto id:groups[k])add(proposed,moves[id],target);}
        if(proposed.arms && proposed.length>0 && original.length>0 && proposed.loss/proposed.length<original.loss/original.length){
            std::fill(use.begin()+lo+1,use.begin()+hi+1,true);++accepted;}
    }
    if(selected&&baseGuides){for(size_t k=1;k<base.size();++k)if(!use[k])selected->at(k)=baseGuides->at(k);}
    Job out{base.front()};std::vector<Move> result;
    for(size_t k=1;k<base.size();++k){
        if(use[k])for(auto i:groups[k]){out.push_back(std::move(paths[i+1]));result.push_back(std::move(moves[i]));result.back().layer=int(result.size()-1);}
        else {out.push_back(base[k]);result.push_back(full[k-1]);result.back().layer=int(result.size()-1);}
    }
    moves.swap(result);paths.swap(out);
    std::cout<<"Seam height review: "<<accepted<<" of "<<bands.size()<<" redistribution windows retained"<<std::endl;
}

}
