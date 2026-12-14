// Ownership runs are sampled on the original polyline. Protected stations
// represent either a fabrication decision or a mandatory geometric/profile knot.
namespace faceSampling {
constexpr double coincidence = .01;        // native projected-anchor clearance, mm
constexpr double positionTolerance = 1.e-6;
constexpr double profileTolerance = 1.e-5;
using Index = size_t;
constexpr Index none=std::numeric_limits<Index>::max();

inline Target at(const Target& a,const Target& b,double t){
    Target q=b; // roles and bearing flags describe the edge arriving at b
    q.p=blend(a.p,b.p,t);
    Point n=blend(a.axis,b.axis,t);
    if(n.squaredNorm()<1.e-14)throw std::runtime_error("Opposed tool axes on a sampled outer edge");
    q.axis=n.normalized();
    q.height=std::lerp(a.height,b.height,t);
    q.width=std::lerp(a.width,b.width,t);
    q.sectionFraction=std::lerp(a.sectionFraction,b.sectionFraction,t);
    q.faceTagFeature=false;
    return q;
}

struct Knot {Target target;double arc;Index original;int tag;double sourceStation, chartArc=0.;};
struct ChartStation {double flat,physical;};
struct Budget {double length=0.;Index pieces=0;};
// Only equivalent complete route signatures share a count; the ordinal
// distinguishes repeated uses of a tag, including the pieces at a seam.
using Family=std::tuple<std::string,int,int,std::vector<int>,Index,Index,Index>;
struct Span {Index first,last;Budget* budget=nullptr;};
struct Plan {std::vector<Knot> knots;std::vector<Span> spans;std::vector<ChartStation> metric;};
using ChartMap=std::function<Point(size_t,double,const Point&)>;

// Integrate arclength in the native chart of this edge. Retain a small inverse
// map so uniform chart stations land on the original straight machine edges.
inline void chartMetric(Plan& plan,const ChartMap& project){
    auto& k=plan.knots;
    auto& metric=plan.metric;
    metric.push_back({0.,0.});
    for(Index i=1;i<k.size();++i){
        const auto& a=k[i-1];auto& b=k[i];
        if(!project||a.tag<3){
            // Rigid projection of a planar upper course is an isometry. An
            // untagged interval is preserved and never consumes a shared budget.
            metric.push_back({metric.back().flat+b.arc-a.arc,b.arc});
        }else{
            const Index edge=Index(a.sourceStation);
            auto uv=[&](double f){
                Point p=project(edge,std::lerp(a.sourceStation-edge,b.sourceStation-edge,f),blend(a.target.p,b.target.p,f));
                if(!p.allFinite())throw std::runtime_error("Nonfinite chart coordinate while spacing an outer run");
                return p;
            };
            // Within one chart triangle projection is affine. Subdivide only
            // where a change of triangle/surface makes the inverse nonlinear.
            auto subdivide=[&](auto&& self,double lo,double hi,const Point& left,const Point& right,int depth)->void{
                const double mid=(lo+hi)*.5;
                if(depth<4){
                    Point center=uv(mid);
                    if((center-.5*(left+right)).norm()>.0005){
                        self(self,lo,mid,left,center,depth+1);
                        self(self,mid,hi,center,right,depth+1);return;
                    }
                }
                metric.push_back({metric.back().flat+(right-left).norm(),std::lerp(a.arc,b.arc,hi)});
            };
            subdivide(subdivide,0.,1.,uv(0.),uv(1.),0);
        }
        b.chartArc=metric.back().flat;
    }
}
inline double physicalStation(const std::vector<ChartStation>& metric,double u){
    auto b=std::upper_bound(metric.begin(),metric.end(),u,[](double s,const ChartStation& m){return s<m.flat;});
    if(b==metric.end())return metric.back().physical;
    if(b==metric.begin())return b->physical;
    const auto& a=*std::prev(b);
    return std::lerp(a.physical,b->physical,(u-a.flat)/(b->flat-a.flat));
}

inline double deviation(const Knot& a,const Knot& b,const Knot& q){
    if(b.arc<=a.arc)return 0.;
    if(a.target.axis.dot(b.target.axis)<-.99)return std::numeric_limits<double>::infinity();
    const auto expected=at(a.target,b.target,(q.arc-a.arc)/(b.arc-a.arc));
    return std::max({(expected.p-q.target.p).norm()/positionTolerance,
        (expected.axis-q.target.axis).norm()/profileTolerance,
        std::abs(expected.width-q.target.width)/profileTolerance,
        std::abs(expected.height-q.target.height)/profileTolerance,
        std::abs(expected.sectionFraction-q.target.sectionFraction)/profileTolerance});
}

inline Plan prepare(const Move& m,std::map<Family,Budget>& budgets,Index& welded,const ChartMap& chart){
    const auto& targets=m.targets;
    Plan plan;
    if(targets.size()<2)return plan;
    std::vector<double> arcs(targets.size(),0.);
    for(Index i=1;i<targets.size();++i)arcs[i]=arcs[i-1]+(targets[i].p-targets[i-1].p).norm();
    std::map<double,int> ownership;
    for(const auto& r:m.faceRuns){
        double f=r.fraction;
        const double length=arcs[r.edge+1]-arcs[r.edge];
        if(f>0.&&std::min(f,1.-f)*length<coincidence){
            // Native welding preserves a close original geometric anchor.
            f=f<.5?0.:1.;++welded;
        }
        ownership[double(r.edge)+f]=r.tag;
    }
    // A tiny categorical island between two sub-edge cuts would manufacture
    // a sub-clearance pair. Weld that interval to its first cut, preserving
    // the two exterior incident owners on either side of the neighborhood.
    for(auto it=ownership.begin();it!=ownership.end();){
        auto next=std::next(it);
        if(next==ownership.end())break;
        Index i=Index(it->first),j=Index(next->first);
        if(i==j&&it->first>double(i)&&next->first>double(j)&&
           (next->first-it->first)*(arcs[i+1]-arcs[i])<coincidence){
            it->second=next->second;ownership.erase(next);++welded;
        }else ++it;
    }
    int last=0;
    for(auto it=ownership.begin();it!=ownership.end();){
        if(it->first>=double(targets.size()-1)||(it!=ownership.begin()&&it->second==last))it=ownership.erase(it);
        else{last=it->second;++it;}
    }
    auto owner=ownership.begin();
    int tag=0;
    for(Index j=0;j<targets.size();++j){
        if(owner!=ownership.end()&&owner->first==double(j)){tag=owner->second;++owner;}
        plan.knots.push_back({targets[j],arcs[j],j,tag,double(j)});
        while(owner!=ownership.end()&&owner->first<double(j+1)){
            const double f=owner->first-j;tag=owner->second;
            plan.knots.push_back({at(targets[j],targets[j+1],f),std::lerp(arcs[j],arcs[j+1],f),none,tag,double(j)+f});++owner;
        }
    }
    chartMetric(plan,chart);
    auto& k=plan.knots;
    std::vector<bool> required(k.size(),false);
    required.front()=required.back()=true;
    std::set<Index> locked(m.unsupported.begin(),m.unsupported.end());
    for(int index:m.terminalRanges)if(index>=0)locked.insert(Index(index));
    for(Index i=1;i+1<k.size();++i){
        const auto& here=k[i];const auto& following=k[i+1];
        required[i]=!here.tag||!k[i-1].tag||here.tag!=k[i-1].tag||
            locked.count(here.original)||here.target.role!=following.target.role||
            here.target.supportsTop!=following.target.supportsTop;
    }
    // A straight centerline may still have a change in height or TCP axes.
    // Split at the largest error until the original piecewise-linear centerline
    // and process profiles are reproduced throughout each candidate span.
    std::vector<std::pair<Index,Index>> pending;
    for(Index i=0,j=1;j<k.size();++j)if(required[j]){pending.emplace_back(i,j);i=j;}
    while(!pending.empty()){
        const auto [a,b]=pending.back();pending.pop_back();
        if(b<=a+1||!k[a].tag)continue;
        double largest=1.;Index split=none;
        for(Index i=a+1;i<b;++i){const double e=deviation(k[a],k[b],k[i]);if(e>largest){largest=e;split=i;}}
        if(split!=none){required[split]=true;pending.emplace_back(a,split);pending.emplace_back(split,b);}
    }
    std::vector<int> signature;
    for(Index i=0;i+1<k.size();++i)if(!i||k[i].tag!=k[i-1].tag)signature.push_back(k[i].tag);
    Index run=0;
    for(Index first=0;first+1<k.size();++run){
        Index end=first+1;
        while(end+1<k.size()&&k[end].tag==k[first].tag)++end;
        std::vector<Index> stops{first};
        for(Index i=first+1;i<end;++i)if(required[i])stops.push_back(i);
        stops.push_back(end);
        for(Index s=1;s<stops.size();++s){
            const Index a=stops[s-1],b=stops[s];Budget* budget=nullptr;
            if(k[first].tag>=3){
                auto& entry=budgets[{m.role,m.terminalBrace,m.braceReachLevel,signature,run,stops.size(),s}];
                entry.length+=k[b].chartArc-k[a].chartArc;++entry.pieces;budget=&entry;
            }
            plan.spans.push_back({a,b,budget});
        }
        first=end;
    }
    return plan;
}

inline std::vector<Index> emit(Move& m,const Plan& plan,double spacing){
    if(plan.spans.empty())return {};
    std::vector<Index> added,oldToNew(m.targets.size(),none);
    std::vector<Target> out;
    std::vector<FaceTagRun> runs;
    const auto& knots=plan.knots;
    auto push=[&](const Target& t,Index old){
        if(old==none)added.push_back(out.size());else oldToNew[old]=out.size();
        out.push_back(t);out.back().faceTagFeature=false;out.back().outgoingFaceTag=0;
    };
    push(knots.front().target,knots.front().original);
    for(const auto& span:plan.spans){
        const auto& a=knots[span.first];const auto& b=knots[span.last];
        if(runs.empty()||runs.back().tag!=a.tag){
            out.back().faceTagFeature=!runs.empty()&&runs.back().tag>=3&&a.tag>=3;
            runs.push_back({out.size()-1,0.,a.tag});
        }
        Index count=1;
        if(span.budget){
            const double length=b.chartArc-a.chartArc;
            double proposed=std::max(1.,std::round(span.budget->length/span.budget->pieces/spacing));
            // A short trim/profile span can occupy the same ordinal as a long
            // straight on another layer. Only share their count while that
            // count also yields a representative *local* chart spacing.
            const double relativePitch=length/(proposed*spacing);
            if(relativePitch>1.25||(proposed>1.&&relativePitch<.8))
                proposed=std::max(1.,std::round(length/spacing));
            if(proposed>2000000.)throw std::runtime_error("Outer segment sample count exceeds native limit");
            count=Index(std::min(proposed,std::max(1.,std::floor(std::min(b.arc-a.arc,length)/coincidence))));
        }
        Index edge=span.first;
        for(Index j=1;j<=count;++j){
            out.back().outgoingFaceTag=a.tag;
            if(j==count){push(b.target,b.original);continue;}
            const double s=physicalStation(plan.metric,std::lerp(a.chartArc,b.chartArc,double(j)/count));
            while(edge+1<span.last&&knots[edge+1].arc<s)++edge;
            const auto& p=knots[edge];const auto& q=knots[edge+1];
            if(std::abs(s-p.arc)<1.e-9)push(p.target,p.original);
            else if(std::abs(s-q.arc)<1.e-9)push(q.target,q.original);
            else push(at(p.target,q.target,(s-p.arc)/(q.arc-p.arc)),none);
        }
    }
    auto remap=[&](Index i){const Index n=oldToNew.at(i);
        if(n==none)throw std::runtime_error("Discarded protected route index during outer sampling");return n;};
    for(auto& i:m.unsupported)i=remap(i);
    for(int& i:m.terminalRanges)if(i>=0)i=int(remap(Index(i)));
    m.targets=std::move(out);m.faceRuns=std::move(runs);
    return added;
}
}
