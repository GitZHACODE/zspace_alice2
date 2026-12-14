inline Point runStart(const Move& m,const FaceTagRun& run){
    return blend(m.targets[run.edge].p,m.targets[run.edge+1].p,run.fraction);
}
inline bool isWallJunction(const Move& m,size_t i){
    return i>0 && m.faceRuns[i-1].tag>=3 && m.faceRuns[i].tag>=3 &&
        m.faceRuns[i-1].tag!=m.faceRuns[i].tag;
}
template<class Query>
void segmentWall(Move& m,const Query& label,double cellSize){
    auto& runs=m.faceRuns;
    runs.clear();
    for(auto& t:m.targets){t.outgoingFaceTag=0;t.faceTagFeature=false;}
    auto start=[&](size_t edge,double fraction,int tag){
        if(runs.empty()||runs.back().tag!=tag)runs.push_back({edge,fraction,tag});
    };
    for(size_t j=0;j+1<m.targets.size();++j){
        auto& a=m.targets[j];const auto& b=m.targets[j+1];
        if(b.role!="outer" && b.role!="seam_outer" && b.role!="extension_wall_width_outer" &&
           b.role!="extension_brace_width_outer"){
            start(j,0.,0);
            continue;
        }
        if(b.wallTag>=0){
            start(j,0.,b.wallTag);
            a.outgoingFaceTag=b.wallTag;
            continue;
        }
        const double length=(a.p-b.p).norm();
        if(length<1.e-9)continue;
        auto sample=[&](double t){return label(j,t,blend(a.p,b.p,t));};
        // Snap float-precision transitions at an existing vertex to that
        // vertex. Leave longer runs at their measured fractional station.
        double scale=std::max({1.,a.p.cwiseAbs().maxCoeff(),b.p.cwiseAbs().maxCoeff()});
        double tol=std::min(.01,4.*std::numeric_limits<float>::epsilon()*scale/length);
        double previous=tol;
        int owner=sample(previous);
        start(j,0.,owner);
        const int probes=std::max(8,int(std::ceil(length/cellSize)));
        for(int q=1;q<=probes;++q){
            double t=q==probes?1.-tol:double(q)/probes;
            int next=sample(t);
            if(next!=owner){
                double lo=previous,hi=t;
                for(int it=0;it<30;++it){
                    double mid=.5*(lo+hi);
                    if(sample(mid)==owner)lo=mid;else hi=mid;
                }
                start(j,.5*(lo+hi),next);
                owner=next;
            }
            previous=t;
        }
        a.outgoingFaceTag=sample(.5);
    }
    for(size_t i=1;i<runs.size();++i)
        if(runs[i].fraction==0. && isWallJunction(m,i))m.targets[runs[i].edge].faceTagFeature=true;
}

#include "ProtectedFaceSampling.h"
#include "InnerFeatureSegments.h"
#include "OriginalFeaturePoints.h"
#include "FinalTargetInterpolation.h"
inline std::vector<std::vector<size_t>> segmentFaceChanges(std::vector<Move>& moves,const nlohmann::json& geometry,
                              const zTsIO::SlicerUSDInput& input,
                              const std::function<int(size_t,size_t,double,const Point&)>& body,
                              const std::function<Point(size_t,size_t,double,const Point&)>& bodyChart,
                              const std::function<int(size_t,double,const Point&)>& bodyInner,bool direct=false){
    const double cell=input.Settings.FieldCellSize;
    if(!(cell>0.)||!std::isfinite(cell))throw std::runtime_error("Invalid face field cell size");
    const double spacing=input.PrintSettings.ResampleLength;
    if(!(spacing>0.)||!std::isfinite(spacing))throw std::runtime_error("Invalid outer target spacing");
    std::map<faceSampling::Family,faceSampling::Budget> budgets;
    std::vector<faceSampling::Plan> plans;
    size_t welded=0;
    for(size_t i=0;i<moves.size();++i){
        auto& m=moves[i];
        if(direct && (m.role=="lower" || m.role=="extension")){
            plans.emplace_back();continue;
        }
        faceSampling::ChartMap chart;
        if(m.role=="extension" || m.role=="extension_partial"){
            UpperFeatureField field(geometry,m,input);
            for(auto& t:m.targets)if(t.wallSide>=0)t.wallTag=field.sideTag(t.wallSide);
            segmentWall(m,[&](size_t,double,const Point& p){return field.label(p);},cell);
        }else{
            if(!bodyChart)throw std::runtime_error("Missing native chart for outer target sampling");
            chart=[&](size_t edge,double f,const Point& p){return bodyChart(i,edge,f,p);};
            segmentWall(m,[&](size_t edge,double f,const Point& p){return body(i,edge,f,p);},cell);
        }
        plans.push_back(faceSampling::prepare(m,budgets,welded,chart));
    }
    std::vector<std::vector<size_t>> newTargets;
    for(size_t i=0;i<moves.size();++i){
        auto& move=moves[i];
        if(direct && i)newTargets.emplace_back();
        else newTargets.push_back(faceSampling::emit(move,plans[i],spacing));
    }
    std::cout<<"Outer face sampling: "<<welded<<" sub-clearance transitions welded at 0.01 mm"<<std::endl;
    return newTargets;
}
