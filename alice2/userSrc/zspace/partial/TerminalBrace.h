#pragma once
#include "TerminalLanes.h"
namespace terminalBrace {
// Splice the two brace lanes into the *same* directed perimeter strokes
// and seam bridge used by the receiving full. Whole prior brace detours
// inside the bay survive with their original mouth and slot coordinates.
inline Course bay(const Course& tracks,const Course& full,const std::array<TerminalLane,2>& lanes,bool terminalSupportsTop=false){
    RouteMeasure inner(tracks.front().points),outer(tracks.back().points);
    Course out;
    auto add=[&](Line pts,double width,const std::string& role,bool bearing=false){
        if(pts.size()<2)return;
        if(!out.empty()&&(out.back().points.back()-pts.front()).norm()>1.e-4)
            throw std::runtime_error("Disconnected terminal bay");
        out.push_back({std::move(pts),width,role,bearing});
    };
    auto wall=[&](double lo,double hi){
        for(const auto& s:full){
            if(s.role!="inner"&&s.role!="brace")continue;
            double a=inner.nearest(s.points.front()),b=inner.nearest(s.points.back());
            if(s.role=="brace"){
                if(a>=lo-1e-6&&b<=hi+1e-6)add(s.points,s.width,"brace_partial",s.receiving);
            }else{
                a=std::max(a,lo);b=std::min(b,hi);
                if(b>a+1.e-6)add(inner.sub(a,b),s.width,"inner");
            }
        }
    };
    const auto& first=lanes[0];const auto& second=lanes[1];
    wall(0.,first.a);add(first.points,tracks.at(1).width,"terminal_inner",terminalSupportsTop);wall(first.b,inner.total());
    const auto& transfer=full.at(full.size()-2);
    if(transfer.role!="wall_return")throw std::runtime_error("Missing full seam transfer");
    add(transfer.points,transfer.width,transfer.role);
    auto reverse=[&](Line pts,double width,const char* role,bool bearing=false){std::reverse(pts.begin(),pts.end());add(std::move(pts),width,role,bearing);};
    reverse(outer.sub(second.b,outer.nearest(full.back().points.front())),tracks.back().width,"outer");
    reverse(second.points,tracks.at(1).width,"terminal_outer",terminalSupportsTop);
    reverse(outer.sub(outer.nearest(full.back().points.back()),second.a),tracks.back().width,"outer");
    Move m;
    for(const auto& s:out)for(size_t j=m.targets.empty()?0:1;j<s.points.size();++j)
        m.targets.push_back({s.points[j],Point::UnitZ(),1.,s.width,s.role});
    if(!domain::simpleTrace(m))throw std::runtime_error("Self-intersecting terminal bay");
    return out;
}

struct Bay {size_t guide;double a,b;Course path;};
template<class Measure>
inline size_t choose(const std::vector<Bay>& bays,const Course& tracks,const Section& sec,const Move& requested,double requiredGap,Measure&& measure){
    // The old wall returns mark the extent on both sides of the seam.
    const auto& ts=requested.targets;
    size_t first=0,last=ts.size()-1;
    while(first+1<ts.size()&&ts[first+1].role=="inner")++first;
    while(last>0&&ts[last].role=="inner")--last;
    RouteMeasure ring(tracks.front().points);
    double a=ring.nearest(braceChartPoint(sec,ts[first].p)),b=ring.nearest(braceChartPoint(sec,ts[last].p));
    if(b<a)std::swap(a,b);
    std::vector<std::pair<double,size_t>> ranked;
    for(size_t i=0;i<bays.size();++i)
        ranked.emplace_back(std::abs(bays[i].a-a)+std::abs(bays[i].b-b),i);
    std::sort(ranked.begin(),ranked.end());
    if(requiredGap<=0.)return ranked.front().second;
    size_t best=ranked.front().second;
    double largest=-std::numeric_limits<double>::infinity();
    for(const auto& item:ranked){
        const size_t i=item.second;
        const double gap=measure(i).minimum;
        if(gap>=requiredGap-1.e-7)return i;
        if(gap>largest+1.e-7){largest=gap;best=i;}
    }
    return best;
}

// Reuse the uninserted full wall's measured gap on its homologous track.
// New terminal-lane stations use the two consecutive slice surfaces.
inline double wallGap(const Move& original,const Point& p,const std::string& role){
    double best=std::numeric_limits<double>::max(),h=0.;
    for(size_t j=1;j<original.targets.size();++j){
        const auto& a=original.targets[j-1];const auto& b=original.targets[j];
        if(b.role!=role)continue;
        Point edge=b.p-a.p;double f=std::clamp((p-a.p).dot(edge)/std::max(1.e-16,edge.squaredNorm()),0.,1.);
        double d=(p-a.p-f*edge).squaredNorm();
        if(d<best){best=d;h=(1-f)*a.height+f*b.height;}
    }
    return h;
}
#include "TerminalGapSelection.h"
inline double rise(double gap,size_t pass,size_t count,double floor){
    // At a full target already at its floor an added pass has no positive
    // budget. Use a geometric half rather than manufacture a zero-height TCP.
    const double top=gap>floor+1.e-6?std::max(gap/(count+1),floor):gap/(count+1);
    return (gap-top)*double(pass)/double(count);
}
inline bool covered(const Point& p,const Move& upper){
    // The footprints are indexed in the receiver surface (upper TCP space).
    // A newly omitted wall or brace segment therefore recovers its measured
    // full gap instead of retaining the previous frontier's correction.
    for(size_t j=1;j<upper.targets.size();++j){
        const auto& a=upper.targets[j-1];const auto& b=upper.targets[j];
        const Point e=b.p-a.p;double f=std::clamp((p-a.p).dot(e)/std::max(1.e-16,e.squaredNorm()),0.,1.);
        if((p-a.p-f*e).squaredNorm()<=.25*b.width*b.width+1.e-8)return true;
    }
    return false;
}

inline Target intermediate(const Target& a,const Target& b,double f){
    Target t{blend(a.p,b.p,f),blend(a.axis,b.axis,f).normalized(),
             (1-f)*a.height+f*b.height,(1-f)*a.width+f*b.width,b.role};
    t.sectionFraction=(1.-f)*a.sectionFraction+f*b.sectionFraction;
    t.wallSide=b.wallSide;
    return t;
}
// Distinct surface normals at a triangle corner can create a microscopic
// loop even when each individual lowered edge still points forward. Collapse
// its interior samples to the nearest corner; keep sharp turns and junctions.
inline void coalesceCornerLoops(const std::vector<Target>& ts,std::vector<size_t>& keep){
    auto cross=[](const Point& a,const Point& b){return a.x()*b.y()-a.y()*b.x();};
    for(size_t i=0;i+3<keep.size();++i){
        for(size_t j=i+2;j+1<keep.size()&&j<=i+5;++j){
            const Point a=ts[keep[i]].p,b=ts[keep[j]].p;
            const Point e=ts[keep[i+1]].p-a,f=ts[keep[j+1]].p-b;
            const double den=cross(e,f);
            if(std::abs(den)<1.e-9)continue;
            const double u=cross(b-a,f)/den,v=cross(b-a,e)/den;
            if(u<=0.||u>=1.||v<=0.||v>=1.)continue;
            const Point start=a+u*e,end=b+v*f;
            if(std::abs(start.z()-end.z())>=.05)continue;
            const Point corner=(start+end)*.5;
            const double radius=.125*ts[keep[j]].width;
            size_t nearest=i+1;
            double closest=std::numeric_limits<double>::max(),extent=0.;
            for(size_t k=i+1;k<=j;++k){
                const double dist=(ts[keep[k]].p-corner).norm();
                if(dist<closest){closest=dist;nearest=k;}
                extent=std::max(extent,dist);
            }
            if(extent>radius)continue;
            keep[i+1]=keep[nearest];
            keep.erase(keep.begin()+i+2,keep.begin()+j+1);
            j=i+1;
        }
    }
}
inline void finishStroke(std::vector<Target>& ts,std::vector<Target>& ref,size_t start,
                         double step,const Point* entry,const Point* exit){
    // Lowering in distinct triangle normals can send a tiny facet sample
    // backwards past its neighbor. Keep the stroke's exact two junctions;
    // compare each retained edge to its directed receiver-space counterpart.
    const size_t last=ts.size()-1;
    if(last<=start)throw std::runtime_error("Empty terminal bay stroke");
    auto forward=[&](size_t a,size_t b){
        Point d=ts[b].p-ts[a].p,u=ref[b].p-ref[a].p;
        if(d.norm()<1.e-7||d.dot(u)<=.05*d.norm()*u.norm())return false;
        if(entry&&a==start&&d.dot(*entry)<.51*d.norm()*entry->norm())return false;
        if(exit&&b==last&&d.dot(*exit)<.51*d.norm()*exit->norm())return false;
        return true;
    };
    std::vector<size_t> keep{start};
    for(size_t i=start+1;i<last;++i)if(forward(keep.back(),i))keep.push_back(i);
    while(keep.size()>1&&!forward(keep.back(),last))keep.pop_back();
    if(!forward(keep.back(),last))throw std::runtime_error("Folded terminal bay stroke");
    keep.push_back(last);
    coalesceCornerLoops(ts,keep);
    // The first wall sample can fall back across the incoming brace as
    // different facet normals lower the wall. Preserve the exact mouth
    // and suppress only a reversing interior wall sample at this join.
    if(start && ts[start].role=="brace_partial" && keep.size()>2 &&
       (ts[keep[1]].role=="inner"||ts[keep[1]].role=="outer")){
        const Point mouth=ts[start].p,previous=ts[start-1].p;
        const Point first=ts[keep[1]].p,next=ts[keep[2]].p;
        const Point u=mouth-previous,v=next-first;
        auto cross=[](const Point& a,const Point& b){return a.x()*b.y()-a.y()*b.x();};
        const double det=cross(u,v);
        if((first-mouth).norm()<=.125*ts[keep[1]].width && std::abs(det)>1.e-9){
            const double a=cross(first-previous,v)/det,b=cross(first-previous,u)/det;
            if(a>0.&&a<1.&&b>0.&&b<1.&&
               std::abs((previous+a*u).z()-(first+b*v).z())<.05 && forward(start,keep[2]))
                keep.erase(keep.begin()+1);
        }
    }
    std::vector<Target> lower,upper;
    for(size_t k=1;k<keep.size();++k){
        size_t a=keep[k-1],b=keep[k];
        int n=std::max(1,int(std::ceil((ts[b].p-ts[a].p).norm()/step)));
        for(int j=1;j<n;++j){
            double f=double(j)/n;
            lower.push_back(intermediate(ts[a],ts[b],f));
            upper.push_back(intermediate(ref[a],ref[b],f));
        }
        lower.push_back(ts[b]);upper.push_back(ref[b]);
    }
    ts.resize(start+1);ref.resize(start+1);
    ts.insert(ts.end(),lower.begin(),lower.end());ref.insert(ref.end(),upper.begin(),upper.end());
}
#include "TerminalBearing.h"
#include "NeighborSampling.h"
inline Move depositTerminal(Move& patch,const Bay& choice,const BaySamples& samples,const Move& full,
        const zTsIO::SlicerUSDInput& input,const std::vector<Move>& footprints,size_t pass,size_t n,double floor,const Course* bearing=nullptr,double alignment=0.,
        const std::function<double(const Target&)>& staggerAltitude={}){
    const auto& strokes=samples.strokes;
    size_t stroke=0;
    Move upper;std::vector<Target> ts;
    for(const auto& s:choice.path){
        const size_t start=ts.empty()?0:ts.size()-1;
        const bool terminal=s.role=="terminal_inner"||s.role=="terminal_outer";
        int lane=s.role=="terminal_inner"?0:2;
        if(terminal)patch.terminalRanges[lane]=int(ts.size())-1;
        const double step=s.role=="outer"?input.PrintSettings.ResampleLength:input.PrintSettings.InnerResampleLength;
        const auto& pts=strokes[stroke++];
        std::optional<BearingStroke> transfer;
        if(bearing&&s.role!="wall_return"){
            const bool entry=stroke==1||choice.path[stroke-2].role=="wall_return";
            const bool exit=stroke==choice.path.size()||choice.path[stroke].role=="wall_return";
            transfer.emplace((*bearing)[stroke-1].points,pts,upper.targets,
                             stroke==1?2.:(entry?.5:0.),stroke==choice.path.size()?2.:(exit?.5:0.));
        }
        size_t station=0;
        for(const auto& sample:pts){
            const double gap=sample.height;
            if(!(gap>1.e-7))throw std::runtime_error("No positive gap on terminal bay");
            const double altitude=staggerAltitude?staggerAltitude(sample):rise(gap,pass,n,floor);
            double prior=0.;
            for(size_t h=0;h<footprints.size();++h)if(covered(sample.p,footprints[h]))prior=rise(gap,h+1,n,floor);
            upper.targets.push_back(sample);
            Target target=sample;target.height=altitude-prior;
            target.sectionFraction=altitude/gap;
            if(!samples.lower.empty()){
                const auto& [p,axis]=samples.lower[stroke-1].at(station++);
                patch.lowerReference.push_back(p);patch.upperReference.push_back(sample.p);
                target.p=blend(p,sample.p,target.sectionFraction);
                target.axis=blend(axis,sample.axis,target.sectionFraction).normalized();
                const bool wallPair=sample.role=="inner" || sample.role=="outer" || sample.role=="wall_return";
                const double paired=(sample.p-p).dot(target.axis);
                // Keep the local section gap selected by neighborBay when
                // stagger moves the paired endpoints along the wall.
                const bool local=wallPair && (std::abs((sample.p-p).dot(sample.axis)-gap)>1.e-7 || paired<=0.);
                upper.targets.back().height=local?gap:paired;
                target.height=upper.targets.back().height*target.sectionFraction;
            }else target.p-=sample.axis*(gap-altitude);
            if(transfer){
                // A stagger on a drawn web follows its location between the
                // two fulls, using the same fraction as its local altitude.
                const double belowUpper=staggerAltitude?1.-altitude/gap:alignment;
                target.p+=belowUpper*transfer->lateral(sample);
            }
            ts.push_back(target);
        }
        const Point entry=full.targets[1].p-full.targets[0].p;
        const Point exit=full.targets.back().p-full.targets[full.targets.size()-2].p;
        if(samples.lower.empty())finishStroke(ts,upper.targets,start,step,&s==&choice.path.front()?&entry:nullptr,
                     &s==&choice.path.back()?&exit:nullptr);
        if(s.receiving)for(size_t j=start+1;j<ts.size();++j)ts[j].supportsTop=true;
        if(terminal)patch.terminalRanges[lane+1]=int(ts.size())-1;
    }
    if(bearing){
        // Register the footprint where this adjusted bead actually lands.
        // The receiver above can use native height outside its real radius.
        for(size_t j=0;j<ts.size();++j){
            auto& ref=upper.targets[j];const Point shift=ts[j].p-ref.p;
            ref.p+=shift-ref.axis*ref.axis.dot(shift);
        }
    }
    if(staggerAltitude && patch.upperReference.empty())
        for(const auto& t:upper.targets)patch.upperReference.push_back(t.p);
    patch.terminalBrace=int(choice.guide);
    patch.targets.swap(ts);patch.axialProfile=true;patch.unsupported.clear();
    patch.localReview="Terminal brace "+std::to_string(choice.guide)+" | two untrimmed lanes";
    return upper;
}

#include "NestedBay.h"
inline void routePrescribed(Job& job,std::vector<Move>& moves,const std::vector<Move>& originals,
        const std::vector<Section>& sections,const Job& tracks,const Job& fullPaths,const zTsIO::SlicerUSDInput& input,bool checkRays,const Course& bedTracks,const Course& bedPath){
    if(moves.size()!=originals.size() || tracks.size()!=moves.size() || job.size()!=moves.size()+1)
        throw std::runtime_error("Drawn returns require one native full per interval");
    Job result{std::move(job.front())};
    std::vector<Move> deposited;
    auto append=[&](Move move,Course path){
        move.layer=int(deposited.size());
        deposited.push_back(std::move(move));result.push_back(std::move(path));
    };
    // A single prescribed return only reads its two bounding charts.
    // Multiple returns may inspect the previous deposited bead via rays.
    const bool independent=!checkRays && std::none_of(tracks.begin(),tracks.end(),[](const Course& c){
        return std::any_of(c.begin(),c.end(),[](const Stroke& s){return s.drawnLevel==2;});
    });
    std::vector<Move> passes(independent?moves.size():0);
    auto process=[&](size_t row){
        try{
            auto makeBay=[&](int level,const Course& chart,const Course& path){
                auto stroke=std::find_if(chart.begin(),chart.end(),[&](const Stroke& s){return s.drawnLevel==level;});
                if(stroke==chart.end())throw std::runtime_error("Missing drawn brace "+std::to_string(level));
                const size_t id=size_t(stroke-chart.begin());
                const auto lanes=terminalLanes(chart,id,input.Settings.OverlapWidth);
                return Bay{id,lanes[0].a,lanes[0].b,bay(chart,path,lanes,stroke->receiving)};
            };
            const auto far=makeBay(1,tracks[row],fullPaths[row]);
            const auto& prev=sections.at(row);const auto& current=sections.at(row+1);
            auto samples=[&](const Bay& choice,int level){
                if(bedTracks.empty() || (row==0 && level==2))
                    return measureBay(choice.path,current,prev,originals[row],input);
                auto lower=makeBay(level,row?tracks[row-1]:bedTracks,row?fullPaths[row-1]:bedPath);
                return neighborBay(lower.path,prev,choice.path,current,input);
            };
            const auto farSamples=samples(far,1);
            const bool third=std::any_of(tracks[row].begin(),tracks[row].end(),[](const Stroke& s){return s.drawnLevel==2;});
            if(!third){
                Move pass;pass.layer=moves[row].layer;pass.role="partial";pass.braceReachLevel=1;
                auto extent=depositTerminal(pass,far,farSamples,moves[row],input,{},1,1,input.Settings.LayerSpacing,
                    nullptr,0.,[](const Target& t){return .5*t.height;});
                for(auto& t:extent.targets)t.sectionFraction=.5;
                PathBounds index;
                if(!extent.targets.empty())index.build(extent.targets.size()-1,[&](size_t i){
                    return std::pair{extent.targets[i].p,extent.targets[i+1].p};
                });
                for(auto& t:moves[row].targets)t.height*=1.-priorCourseFraction(extent,t.p,&index);
                if(independent){passes[row]=std::move(pass);return;}
                auto path=seamCourses::sampledCourse(pass);
                append(std::move(pass),std::move(path));
                append(std::move(moves[row]),std::move(job[row+1]));
                return;
            }
            const auto near=makeBay(2,tracks[row],fullPaths[row]);
            const auto nearSamples=samples(near,2);
            std::optional<domain::RayTree> prior;
            if(checkRays)prior.emplace(row?beadSurface(deposited.back(),true):prev.facets);
            auto pair=prescribedPair(far,farSamples,near,nearSamples,moves[row],input,prior?&*prior:nullptr);
            for(Move* m:{&pair.near,&pair.far}){
                auto path=seamCourses::sampledCourse(*m);
                append(std::move(*m),std::move(path));
            }
            append(std::move(pair.receiver),std::move(job[row+1]));
        }catch(const std::exception& e){
            throw std::runtime_error("Drawn return on body interval "+std::to_string(row+1)+": "+e.what());
        }
    };
    if(independent){
        independentRows(moves.size(),process);
        for(size_t row=0;row<moves.size();++row){
            auto path=seamCourses::sampledCourse(passes[row]);
            append(std::move(passes[row]),std::move(path));
            append(std::move(moves[row]),std::move(job[row+1]));
        }
    }else for(size_t row=0;row<moves.size();++row)process(row);
    moves.swap(deposited);job.swap(result);
    std::cout<<"Prescribed active returns on all "<<tracks.size()<<" body intervals"<<std::endl;
}
#include "TerminalBand.h"
inline void route(Job& job,std::vector<Move>& moves,const std::vector<Move>& originals,const std::vector<Section>& sections,
                  const Job& tracks,const Job& chartFull,const zTsIO::SlicerUSDInput& input,bool manual,bool preferFloor,const std::function<void(size_t)>& drop){
    std::set<size_t> installed;
    planBand(job,moves,originals,sections,tracks,chartFull,input,manual,installed,drop);
    size_t layer=0,pairs=0,turns=0;
    const double floor=input.Settings.LayerSpacing;
    for(size_t i=0;i<moves.size();){
        const size_t begin=i;while(i<moves.size()&&moves[i].role=="partial")++i;
        if(i>=moves.size()||moves[i].role!="lower")throw std::runtime_error("Missing terminal bay receiver");
        const size_t row=layer++;const size_t n=i-begin;
        auto& full=moves[i++];if(!n)continue;
        if(installed.count(row)){pairs+=n;turns+=2*n;continue;}
        const auto& sec=sections.at(row+1);const auto& prev=sections.at(row);
        const auto& chart=tracks.at(row);const auto& raw=chartFull.at(row);
        std::vector<Bay> choices;std::string diagnostic;
        for(size_t b=1;b+1<chart.size();++b){
            if(size_t(moves[begin].terminalBrace)!=b)continue;
            try{
                const auto lanes=terminalLanes(chart,b,input.Settings.OverlapWidth);
                choices.push_back({b,lanes[0].a,lanes[0].b,bay(chart,raw,lanes,chart[b].receiving)});
            }catch(const std::runtime_error& e){diagnostic=e.what();}
        }
        if(choices.empty())throw std::runtime_error("No continuous terminal brace on full "+std::to_string(row+1)+": "+diagnostic);
        std::vector<std::optional<BaySamples>> samples(choices.size());
        auto measure=[&](size_t k)->const BaySamples&{
            if(!samples[k])samples[k]=measureBay(choices[k].path,sec,prev,originals[row],input);
            return *samples[k];
        };
        std::vector<Move> footprints;
        for(size_t pass=1;pass<=n;++pass){
            auto& patch=moves[begin+pass-1];
            const size_t selected=0;
            const auto& choice=choices[selected];
            std::optional<Course> bearing;
            if(patch.supportAlignment>0.)
                bearing=mappedBearing(tracks.at(row-1),chartFull.at(row-1),prev,choice,input.Settings.OverlapWidth);
            auto upper=depositTerminal(patch,choice,measure(selected),full,input,footprints,pass,n,floor,
                                       bearing?&*bearing:nullptr,patch.supportAlignment);
            job.at(begin+pass)=seamCourses::sampledCourse(patch);
            footprints.push_back(std::move(upper));++pairs;turns+=2;
        }
        for(auto& t:full.targets){
            const double gap=t.height;
            for(size_t h=0;h<n;++h)if(covered(t.p,footprints[h]))t.height=gap-rise(gap,h+1,n,floor);
        }
    }
    std::cout<<"Closed terminal-brace partials "<<pairs<<" spanning lanes "<<turns<<std::endl;
}
}
