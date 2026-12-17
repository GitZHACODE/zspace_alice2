#include "BraceHalves.h"
#include "DrawnBraces.h"
#include "TerminalBrace.h"
using BraceLimits=std::vector<std::array<double,2>>;
BraceLimits braceLimits(const Job& routed){
    BraceLimits limits(routed.size(),{0.,0.});
    for(size_t k=1;k<routed.size();++k){
        const auto& lower=routed[k-1];
        const RouteMeasure rim(lower.back().points);
        const double length=rim.total();
        limits[k]={length,length};
    }
    return limits;
}
template<typename Drop>
void finishBraced(const nlohmann::json& geometry,const Rings& columns,const std::vector<Section>& sections,
                  const zTsIO::SlicerUSDInput& input,Job& job,std::vector<Move>& moves,
                  const std::vector<Move>& originals,const Job& routed,Drop drop,bool checkRays,seamCourses::WallFrontierPreview* view,bool railSchedule){
    const bool manual=view&&view->drawing.complete();
    size_t k=0,rejected=0;
    for(size_t i=0;i<moves.size();){
        const size_t start=i;
        bool safe=true;
        while(i<moves.size()&&moves[i].role=="partial"){
            ++i;
        }
        if(i>=moves.size()||moves[i].role!="lower")throw std::runtime_error("Missing braced receiver");
        // Even when the global end-turn tolerance is enabled, the next
        // full wall must keep its nominal minimum.
        for(const auto& t:moves[i].targets)
            if(!manual && !railSchedule && t.height<input.Settings.LayerSpacing-1.e-7)safe=false;
        if(!safe){
            moves[i]=originals.at(k);
            moves.erase(moves.begin()+start,moves.begin()+i);
            job.erase(job.begin()+start+1,job.begin()+i+1);
            drop(k+1);++rejected;i=start;
        }
        ++k;++i;
    }
    for(size_t i=0;i<moves.size();++i)moves[i].layer=int(i);
    if(k!=originals.size())throw std::runtime_error("Bad braced schedule");
    // Rebuild receiver heights from the native full measurement. The new
    // brace-bounded footprint replaces the previous wall-only footprint.
    size_t receiver=0;
    for(auto& m:moves)if(m.role=="lower"){
        const auto& native=originals.at(receiver++).targets;
        if(native.size()!=m.targets.size())throw std::runtime_error("Mismatched native receiver targets");
        for(size_t j=0;j<native.size();++j)m.targets[j].height=native[j].height;
    }
    Job chartTracks,chartPaths;
    Course bedTracks,bedPath;
    const bool neighbors=geometry.contains("insertionCurves") && sections.front().fieldLanes;
    routeBracedFull(geometry,columns,sections,input,job,moves,originals,&chartTracks,&chartPaths,view?&view->drawnBodyAxes:nullptr,
                   neighbors?&bedTracks:nullptr,neighbors?&bedPath:nullptr);
    size_t count=0,low=0,high=0,full=0;double minimum=1e30,maximum=0;
    for(size_t i=0;i<moves.size();++i){
        auto& m=moves[i];
        if(m.role!="lower")continue;
        size_t turns=0;
        for(const auto& s:job.at(i+1))turns+=s.role=="brace";
        if(turns!=2*(chartTracks.at(full++).size()-2))throw std::runtime_error("Incomplete brace routing");
        for(auto& t:m.targets){
            if(!t.p.allFinite()||!t.axis.allFinite()||std::abs(t.axis.norm()-1)>1.e-5||!std::isfinite(t.height)||t.height<=0)
                throw std::runtime_error("Invalid braced TCP");
            if(t.role!="brace")continue;
            ++count;low+=t.height<input.Settings.LayerSpacing-1.e-7;high+=t.height>2*input.Settings.LayerSpacing+1.e-7;
            minimum=std::min(minimum,t.height);maximum=std::max(maximum,t.height);
        }
    }
    if(!count)throw std::runtime_error("No brace targets");
    std::cout<<"BRACED full "<<k<<" partial "<<moves.size()-k<<" rejected "<<rejected
             <<" brace targets "<<count<<" range "<<minimum<<".."<<maximum<<" low "<<low<<" high "<<high<<std::endl;
    if(view){
        view->braceStations.assign(view->chartRims.size(),{});
        view->supportStations.clear();
        if(geometry.contains("insertionCurves") && geometry.contains("centralTop")){
            Line bottom,top;
            for(const auto& col:columns){bottom.push_back(col.front());top.push_back(col.back());}
            const size_t id=geometry.at("centralTop").at("centralBraceId").get<size_t>()-1;
            const Line a=readLine(geometry.at("lower").at(id)),z=readLine(geometry.at("upper").at(id));
            const double width=chartTracks.front().back().width;
            for(size_t row=0;row<view->chartRims.size();++row){
                const auto& sec=sections.at(row);
                auto axis=authoredBraceAxis(a,z,bottom,top,sec);
                view->supportStations.push_back(supportReach(sec,axis,view->chartRims[row],width));
            }
        }
        for(size_t row=0;row<originals.size();++row){
            const RouteMeasure rim(view->chartRims.at(row));
            const auto& source=(routed.empty()?job:routed).at(row?row:1);
            size_t arm=0;
            for(const auto& s:source)if(s.role=="brace"){
                double u=braceStation(source,arm++,rim);
                view->braceStations[row].push_back(u<=rim.total()*.5?u:-(rim.total()-u));
            }
        }
    }
    const bool prescribed=geometry.contains("insertionCurves");
    if(prescribed)terminalBrace::routePrescribed(job,moves,originals,sections,chartTracks,chartPaths,input,checkRays,bedTracks,bedPath);
    else terminalBrace::route(job,moves,originals,sections,chartTracks,chartPaths,input,manual,false,drop);
    if(view){
        for(auto& level:view->levels)for(auto& marks:level.accepted)marks={};
        size_t row=1;
        for(const auto& move:moves){
            if(move.role=="lower"){++row;continue;}
            if(!move.terminalBrace)continue;
            const size_t pass=size_t(std::max(1,move.braceReachLevel)-1);
            if(view->levels.size()<=pass)view->levels.resize(pass+1);
            auto& marks=view->levels[pass].accepted;
            if(marks.size()<originals.size()+1)marks.resize(originals.size()+1);
            const auto& lane=move.terminalRanges;
            const auto& a=move.targets.at(lane[2]).p;const auto& b=move.targets.at(lane[3]).p;
            const RouteMeasure rim(view->chartRims.at(row-1));
            const bool aFirst=rim.nearest(a)<rim.nearest(b);
            marks[row][1]=aFirst?a:b;marks[row][0]=aFirst?b:a;
        }
        if(prescribed)for(auto& level:view->levels)level.planned=level.accepted;
    }
}
