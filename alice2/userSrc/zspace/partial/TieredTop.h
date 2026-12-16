#pragma once
// Native brace routing runs in the printed plane. Build its two local axes
// from the actual contact/free rail cut, then lift every routed stroke back.
struct UpperGuide {int middle;Line contact,free;int reachLevel=0;};
#include "DrawnUpperGuides.h"
inline std::vector<UpperGuide> readUpperGuides(const nlohmann::json& data){
    std::vector<UpperGuide> out;
    if(!data.contains("topBraceGuides"))return out;
    for(const auto& r:data.at("topBraceGuides")){
        UpperGuide g{r.at("middleGuide").get<int>(),readLine(r.at("contact")),readLine(r.at("free"))};
        if(g.middle<1||g.contact.size()<2||g.free.size()!=g.contact.size())
            throw std::runtime_error("Incomplete upper brace guide");
        out.push_back(std::move(g));
    }
    if(out.size()!=2||out[0].middle==out[1].middle)throw std::runtime_error("Expected two different upper brace guides");
    return out;
}
struct UpperRoute {
    Course chart,full,wall;
    Point origin,normal,x,y;
    std::vector<int> ids;
    std::vector<double> fieldTrims;
    double overlap;
    Point flatten(const Point& p)const{return {(p-origin).dot(x),(p-origin).dot(y),0.};}
    Point lift(const Point& p)const{return origin+x*p.x()+y*p.y();}
    UpperRoute(const Course& base,const Line& rim,const std::vector<UpperGuide>& guides,
               double rib,double wallWidth,double slot,double shift,double lap,
               const std::pair<Point,Point>* guidePlane=nullptr):wall(base),overlap(lap){
        origin=rim.front();normal=Plane(rim).normal;x=(rim[1]-origin).normalized();y=normal.cross(x).normalized();
        Line inner,outer;
        for(auto& s:wall){
            for(Point& p:s.points)p=flatten(p);
            bool in=s.role.ends_with("_inner");
            if(!in&&!s.role.ends_with("_outer"))continue;
            Line& line=in?inner:outer;
            if(line.empty())line.push_back(s.points.front());
            line.push_back(s.points.back());
        }
        std::reverse(outer.begin(),outer.end());
        const double seam=(inner.front()-inner.back()).norm();
        auto close=[](Line& l){Point center=(l.front()+l.back())*.5;l.insert(l.begin(),center);l.push_back(center);};
        close(inner);close(outer);
        chart.push_back({std::move(inner),wallWidth,"inner"});
        for(const auto& g:guides){
            Line line;
            for(size_t j=0;j<g.contact.size();++j){
                const Point v=g.free[j]-g.contact[j];
                // The partial's brace mouths follow the designed ruled web
                // where it crosses the actual intermediate deposition plane.
                const Point& gn=guidePlane?guidePlane->second:normal;
                const Point& anchor=guidePlane?guidePlane->first:origin;
                const double advance=gn.dot(v);
                if(std::abs(advance)<1.e-6)throw std::runtime_error("Upper brace rail parallel to slice");
                Point p=g.contact[j]+v*(gn.dot(anchor-g.contact[j])/advance);
                p+=normal*((origin-p).dot(normal));
                if(j==0||j+1==g.contact.size()){
                    Point closest=p;double best=std::numeric_limits<double>::max();
                    for(size_t e=0;e<rim.size();++e){
                        Point d=rim[(e+1)%rim.size()]-rim[e];
                        Point q=rim[e]+d*std::clamp((p-rim[e]).dot(d)/d.squaredNorm(),0.,1.);
                        double dist=(p-q).squaredNorm();if(dist<best){best=dist;closest=q;}
                    }
                    p=closest;
                }
                line.push_back(flatten(p));
            }
            chart.push_back({std::move(line),rib,"chart_brace"});ids.push_back(g.middle);
        }
        chart.push_back({std::move(outer),wallWidth,"outer"});
        full=joinLower(chart,seam,0.,slot,shift,overlap,&fieldTrims);
    }
    std::vector<UpperFieldBrace> fieldBraces()const{
        std::vector<UpperFieldBrace> out;
        for(size_t i=0;i<ids.size();++i){
            Line world;
            for(const auto& p:chart[i+1].points)world.push_back(lift(p));
            out.push_back({ids[i],std::move(world),fieldTrims[i]});
        }
        return out;
    }
    int guideOf(const Stroke& s)const{
        int best=0;double d=std::numeric_limits<double>::max();
        const Point mouth=.5*(s.points.front()+s.points.back());
        for(size_t j=0;j<ids.size();++j){
            const auto& line=chart[j+1].points;
            double v=std::min((line.front()-mouth).squaredNorm(),(line.back()-mouth).squaredNorm());
            if(v<d){d=v;best=ids[j];}
        }
        return best;
    }
    Course path(size_t terminal=0)const{
        Course raw=full;
        if(terminal)raw=surfaceWall::terminalBrace::bay(chart,full,surfaceWall::terminalLanes(chart,terminal,overlap));
        Course out;
        for(const auto& s:raw){
            for(size_t i=1;i<s.points.size();++i){
                const Point a=s.points[i-1],b=s.points[i],mid=(a+b)*.5;
                if((b-a).norm()<1.e-7)continue;
                double width=s.width;std::string role=s.role;int side=-1;
                if(role=="inner"||role=="outer"){
                    const bool inner=role=="inner";double distance=std::numeric_limits<double>::max();
                    for(const auto& src:wall){
                        if(!(inner?src.role.ends_with("_inner"):src.role.ends_with("_outer")))continue;
                        const Point d=src.points.back()-src.points.front();
                        const Point q=src.points.front()+d*std::clamp((mid-src.points.front()).dot(d)/d.squaredNorm(),0.,1.);
                        const double e=(q-mid).squaredNorm();
                        if(e<distance){distance=e;width=src.width;role=src.role;side=src.wallSide;}
                    }
                }else if(role=="brace"||role=="brace_partial")
                    role="top_guide_"+std::to_string(guideOf(s));
                else if(role=="terminal_inner"||role=="terminal_outer")
                    role="top_guide_"+std::to_string(ids.at(terminal-1))+"_"+role;
                out.push_back({{lift(a),lift(b)},width,role});
                out.back().wallSide=side;
            }
        }
        return out;
    }
};
struct UpperCandidate {int guide;Course path;std::vector<UpperFieldBrace> fieldBraces;};
inline bool upperInner(const std::string& role){
    return role.ends_with("_inner")||role.starts_with("top_guide_")||role.starts_with("extension_brace");
}

inline Move sampleUpper(const Course& path,const Point& normal,const Point& prevPoint,const Point& prevNormal,
                        const zTsIO::SlicerUSDInput& input){
    Move move{{},"extension",0};move.axialProfile=move.matchedHeight=true;
    for(const auto& s:path){
        const double step=upperInner(s.role)?input.PrintSettings.InnerResampleLength:input.PrintSettings.ResampleLength;
        for(size_t i=1;i<s.points.size();++i){
            const Point a=s.points[i-1],b=s.points[i];int n=std::max(1,int(std::ceil((b-a).norm()/step)));
            for(int j=move.targets.empty()?0:1;j<=n;++j){
                const Point p=blend(a,b,double(j)/n);
                const double h=(p-prevPoint).dot(prevNormal)/normal.dot(prevNormal);
                if(!(h>0.)||!std::isfinite(h))throw std::runtime_error("Upper path intersects its support plane");
                move.targets.push_back({p,normal,h,s.width,s.role});
                move.targets.back().wallSide=s.wallSide;
            }
        }
    }
    return move;
}
// Match each clipped wall side and each individual brace leg in print order.
// SDF grid crossings may differ in number between the two section contours.
inline Course upperRuns(const Course& path){
    Course out;
    for(const auto& s:path){
        if(s.wallSide>=0 && !out.empty() && out.back().role==s.role && out.back().wallSide==s.wallSide)
            out.back().points.insert(out.back().points.end(),s.points.begin()+1,s.points.end());
        else out.push_back(s);
    }
    return out;
}
inline Move interpolateUpper(const Course& lower,const Course& upper,double fraction,const Point& lowerAxis,
                             const Point& upperAxis,const zTsIO::SlicerUSDInput& input,Move& footprint){
    auto a=upperRuns(lower),b=upperRuns(upper);
    auto same=[](const Stroke& x,const Stroke& y){return x.role==y.role && x.wallSide==y.wallSide;};
    if(a.size()!=b.size() || !std::equal(a.begin(),a.end(),b.begin(),same)){
        // A drawn mouth can cross a rim vertex. Match the continuous wall
        // between bracing events, then transfer the upper side boundaries.
        auto track=[](const Stroke& s){
            return s.wallSide<0?s.role:(s.role.ends_with("_inner")?std::string("inner"):std::string("outer"));
        };
        Course aligned;
        size_t i=0,j=0;
        while(i<a.size() && j<b.size()){
            if(track(a[i])!=track(b[j]))throw std::runtime_error("Drawn extension returns change routing order");
            if(b[j].wallSide<0){aligned.push_back(a[i++]);++j;continue;}
            const auto name=track(b[j]);Line line=a[i++].points;
            while(i<a.size() && track(a[i])==name){
                line.insert(line.end(),a[i].points.begin()+1,a[i].points.end());++i;
            }
            const RouteMeasure lowerWall(line);
            size_t end=j;double length=0.,station=0.;
            while(end<b.size() && track(b[end])==name)length+=RouteMeasure(b[end++].points).total();
            while(j<end){
                auto mapped=b[j];double next=station+RouteMeasure(mapped.points).total()/length*lowerWall.total();
                mapped.points={lowerWall.sample(station)};
                double at=0.;
                for(size_t k=1;k<line.size();++k){
                    at+=(line[k]-line[k-1]).norm();
                    if(at>station+1.e-8 && at<next-1.e-8)mapped.points.push_back(line[k]);
                }
                mapped.points.push_back(lowerWall.sample(std::min(next,lowerWall.total())));
                aligned.push_back(std::move(mapped));station=next;++j;
            }
        }
        if(i!=a.size() || j!=b.size())throw std::runtime_error("Incomplete extension return correspondence");
        a.swap(aligned);
    }
    Move result;result.axialProfile=result.matchedHeight=true;
    const Point axis=blend(lowerAxis,upperAxis,fraction).normalized();
    for(size_t i=0;i<b.size();++i){
        const auto& s=b[i];
        if(a[i].role!=s.role||a[i].wallSide!=s.wallSide)throw std::runtime_error("Extension neighbor route order differs");
        const double step=upperInner(s.role)?input.PrintSettings.InnerResampleLength:input.PrintSettings.ResampleLength;
        surfaceWall::terminalBrace::pairedStations(a[i].points,s.points,step,[&](const Point& lo,const Point& hi,bool start){
            if(i&&start)return;
            result.lowerReference.push_back(lo);result.upperReference.push_back(hi);
            const Point p=blend(lo,hi,fraction);
            const double height=(p-lo).dot(axis);
            if(!(height>0.))throw std::runtime_error("Extension neighbor route reverses height");
            result.targets.push_back({p,axis,height,s.width,s.role});
            auto& t=result.targets.back();t.wallSide=s.wallSide;t.sectionFraction=fraction;
            footprint.targets.push_back(t);footprint.targets.back().p=hi;
        });
    }
    return result;
}
struct UpperCost{
    double error=0.,length=0.,excess=0.;
    void add(const Move& m){
        for(size_t j=1;j<m.targets.size();++j){
            const auto& a=m.targets[j-1];const auto& b=m.targets[j];
            const double ds=(a.p-b.p).norm(),x=a.height-1.35,y=b.height-1.35;
            length+=ds;error+=ds*(x*x+x*y+y*y)/3.;
            excess+=.5*ds*(std::max(0.,a.height-2.)+std::max(0.,b.height-2.));
        }
    }
    double mse()const{return error/std::max(length,1.e-9);}
};
inline Course upperStrokes(const Move& m){
    Course path;
    for(size_t i=1;i<m.targets.size();++i){
        const auto& a=m.targets[i-1];const auto& b=m.targets[i];
        if(path.empty()||path.back().role!=b.role)path.push_back({{a.p},b.width,b.role});
        path.back().points.push_back(b.p);
    }
    return path;
}
// Measure in print order, including the body and every partial deposited
// earlier in the same gap. A missed centre ray retains its nominal plane
// height and is explicitly flagged in the export.
inline void appendDrawnUpper(Job& paths,std::vector<Move>& moves,
                             std::vector<std::vector<Move>>& gaps,double probeDepth,bool checkRays,
                             const std::vector<std::vector<Move>>& footprints){
    if(!checkRays){
        for(size_t row=0;row<gaps.size();++row){
            auto& gap=gaps[row];
            const Point plane=gap.back().targets.front().p;
            const Point normal=gap.back().targets.front().axis;
            std::vector<Move> previous;
            for(size_t k=0;k<gap.size();++k){
                auto& move=gap[k];const double f=double(k+1)/gap.size();
                Move trace;
                for(size_t j=0;j<move.targets.size();++j){
                    auto& t=move.targets[j];
                    const Point station=k<footprints[row].size()?footprints[row][k].targets.at(j).p:
                        Point(t.p+normal*((plane-t.p).dot(normal)));
                    double prior=0.;
                    for(const auto& row:previous)prior=std::max(prior,priorCourseFraction(row,station));
                    t.height*=(f-prior)/f;
                    if(k+1<gap.size()){
                        trace.targets.push_back(t);trace.targets.back().p=station;
                        trace.targets.back().sectionFraction=f;
                    }
                }
                if(k+1<gap.size())previous.push_back(std::move(trace));
                move.layer=int(moves.size());
                paths.push_back(upperStrokes(move));
                moves.push_back(std::move(move));
            }
        }
        return;
    }
    std::vector<BeadFacet> body;
    for(const auto& m:moves){
        auto roof=beadSurface(m,true);
        body.insert(body.end(),roof.begin(),roof.end());
    }
    std::vector<domain::RayTree> roofs;
    roofs.emplace_back(body);
    for(auto& gap:gaps)for(auto& move:gap){
        move.unsupported.clear();
        for(size_t j=0;j<move.targets.size();++j){
            auto& t=move.targets[j];
            double height=std::numeric_limits<double>::infinity();
            for(auto r=roofs.rbegin();r!=roofs.rend();++r){
                const double hit=r->distance(t.p,t.axis,std::min(probeDepth,height));
                height=std::min(height,hit);
            }
            if(!std::isfinite(height)){
                move.unsupported.push_back(j);
                // A support flag describes the local seating window. A lower
                // course may still provide a measurable, larger actual gap.
                for(const auto& roof:roofs)if(!roof.nodes.empty()){
                    const auto& box=roof.nodes.front();
                    const double depth=(t.p-box.lo).cwiseAbs().cwiseMax((t.p-box.hi).cwiseAbs()).norm();
                    height=std::min(height,roof.distance(t.p,t.axis,std::min(height,depth)));
                }
            }
            if(std::isfinite(height))t.height=height;
        }
        move.layer=int(moves.size());
        roofs.emplace_back(beadSurface(move,true));
        paths.push_back(upperStrokes(move));
        moves.push_back(std::move(move));
    }
}
// Split only a complete printable bay with a measured gap above the native
// limit. The patch is one registered inner-to-outer curve. Both deposits
// must meet the floor, including receiver contacts with the new bead.
struct UpperDeposit {Move full,partial;};
inline std::vector<UpperDeposit> upperDeposits(const Move& full,const std::vector<UpperCandidate>& candidates,
        const Point& prevPoint,const Point& prevNormal,const domain::RayTree& prior,
        const zTsIO::SlicerUSDInput& input,int& triggered,int& feasible){
    const double floor=input.Settings.LayerSpacing,limit=2.*floor;
    const auto& first=full.targets.front();
    const Point normal=first.axis;
    UpperCost base;base.add(full);
    std::vector<UpperDeposit> result;
    bool fired=false;
    for(const auto& c:candidates){
        Move p=sampleUpper(c.path,normal,prevPoint,prevNormal,input);
        p.upperFieldBraces=c.fieldBraces;
        p.role="extension_partial";p.terminalBrace=c.guide;
        bool valid=true,needed=false;double clearance=1.e100;
        for(size_t j=0;j<p.targets.size();++j){
            auto& t=p.targets[j];const double gap=prior.distance(t.p,normal,6.*floor);
            needed|=std::isfinite(gap)&&gap>limit+1.e-6;
            // The native two plane families determine the partial plane.
            // On the folded contact cap the deposited bead supplies the gap.
            double shift=.5*t.height;
            t.p-=shift*normal;
            const double measured=prior.distance(t.p,normal,6.*floor);
            if(std::isfinite(measured)){t.height=measured;}
            else{
                t.height-=shift;p.unsupported.push_back(j);
                if(!j||j+1==p.targets.size())valid=false;
            }
            clearance=std::min({clearance,shift,t.height});
            if(t.height<floor-1.e-6||shift<floor-1.e-6)valid=false;
            if(t.role.find("_terminal_")!=std::string::npos){
                const size_t lane=t.role.ends_with("_inner")?0:2;
                if(p.terminalRanges[lane]<0)p.terminalRanges[lane]=int(j)-1;
                p.terminalRanges[lane+1]=int(j);
            }
        }
        fired|=needed;
        // Measure unsupported *physical extent*, including narrow trim slots
        // between two supported TCPs. A missing TCP alone is not a length.
        double open=0.,longest=0.;
        if(valid&&needed){
            for(size_t j=1;j<p.targets.size();++j){
                const auto& a=p.targets[j-1];const auto& b=p.targets[j];
                const double length=(b.p-a.p).norm();
                int taps=std::max(1,int(std::ceil(length/std::min(1.,.25*b.width))));
                for(int i=0;i<taps;++i){
                    const Point q=blend(a.p,b.p,(i+.5)/taps);
                    const double gap=prior.distance(q,normal,6.*floor);
                    if(!std::isfinite(gap)){open+=length/taps;longest=std::max(longest,open);}
                    else {open=0.;if(gap<floor-1.e-6)valid=false;}
                    if(open>b.width+1.e-6)valid=false;
                }
            }
        }
        if(std::getenv("ALICE_UPPER_DIAG"))std::cout<<"Upper option "<<c.guide<<" clearance "<<clearance<<" unsupported span "<<longest<<" valid "<<valid<<" fired "<<needed<<std::endl;
        if(!needed||!valid)continue;
        const domain::RayTree roof(beadSurface(p,true));
        Move receiver=full;receiver.unsupported.clear();
        for(size_t j=0;j<receiver.targets.size();++j){
            auto& t=receiver.targets[j];
            const double newHit=roof.distance(t.p,t.axis,6.*floor);
            const double oldHit=prior.distance(t.p,t.axis,6.*floor);
            double actual=std::min(oldHit,newHit);
            if(std::isfinite(actual))t.height=actual;else receiver.unsupported.push_back(j);
            if(t.height<floor-1.e-6){valid=false;break;}
        }
        if(!valid)continue;
        ++feasible;UpperCost score;score.add(receiver);score.add(p);
        if(score.excess>=base.excess-1.e-6||score.mse()>=base.mse()-1.e-8)continue;
        result.push_back({std::move(receiver),std::move(p)});
    }
    if(fired)++triggered;
    return result;
}
