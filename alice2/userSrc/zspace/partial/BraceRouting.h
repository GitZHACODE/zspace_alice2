#pragma once
// Include inside surfaceWall, after Section. The solver's chart and its
// spatial facets share vertex IDs. Project a transported bend onto the
// section before offsetting the two brace legs in that chart.
inline Point projectedChartPoint(const Section& sec,const Point& q){
    double best=1.e100;Point uv=Point::Zero();
    size_t hit=sec.faces.size();
    sec.candidates([&](const Section::Index::Node& n){
        const double pad=.001001+1.e-6*(n.world.hi-n.world.lo).sum();
        return !(q.array()<n.world.lo.array()-pad).any() && !(q.array()>n.world.hi.array()+pad).any();
    },[&](size_t i){
        // A successful chart hit has plane residual <= 0.001 mm. The
        // facet bounds already include the barycentric edge tolerance.
        const auto& box=sec.facetBounds[i];
        const double pad=.001001+1.e-6*(box.hi-box.lo).sum();
        if((q.array()<box.lo.array()-pad).any() || (q.array()>box.hi.array()+pad).any())return;
        auto [a,b,c]=sec.faces[i];
        Point u=sec.xyz[b]-sec.xyz[a],v=sec.xyz[c]-sec.xyz[a],r=q-sec.xyz[a],n=u.cross(v);
        double sq=n.squaredNorm();if(sq<1.e-18)return;
        double x=r.cross(v).dot(n)/sq,y=u.cross(r).dot(n)/sq;
        if(x< -1.e-6||y< -1.e-6||x+y>1.000001)return;
        double dist=(r-x*u-y*v).squaredNorm();
        if(dist<best||(dist==best&&i<hit)){hit=i;best=dist;uv=sec.uv[a]+x*(sec.uv[b]-sec.uv[a])+y*(sec.uv[c]-sec.uv[a]);}
    });
    if(best>1.e-6)throw std::runtime_error("Cannot locate brace bend on slice chart");
    return uv;
}

inline Point braceChartPoint(const Section& sec,const Point& p){
    Point q;sec.normal(p,&q);
    return projectedChartPoint(sec,q);
}

#include "CurveBraceAxes.h"

inline Line authoredBraceAxis(const Line& a,const Line& z,const Line& bottom,const Line& top,const Section& sec){
    const double fraction=sec.nativeFraction;
    if(a.size()<2||z.size()<2)throw std::runtime_error("Incomplete brace cap");
    auto u=arc(a),v=arc(z);auto knots=u;
    knots.insert(knots.end(),v.begin(),v.end());std::sort(knots.begin(),knots.end());
    knots.erase(std::unique(knots.begin(),knots.end(),[](double x,double y){return std::abs(x-y)<1.e-8;}),knots.end());
    // Same authored-edge interpolation as buildCourses. Carry each
    // interior knot relative to the chord so both cap shapes survive.
    auto attachment=[&](const Point& p,const Point& q,bool lifted=false)->Point{
        double i=rimParameter(bottom,p),j=rimParameter(top,q),n=double(sec.rim.size());
        double t=std::fmod(i+fraction*std::remainder(j-i,n)+n,n);size_t e=size_t(t);
        if(lifted)return blend(sec.lift(sec.rim[e]),sec.lift(sec.rim[(e+1)%sec.rim.size()]),t-e);return blend(sec.rim[e],sec.rim[(e+1)%sec.rim.size()],t-e);
    };
    Point start=attachment(a.front(),z.front()),end=attachment(a.back(),z.back());
    Point left=attachment(a.front(),z.front(),true)-blend(a.front(),z.front(),fraction);
    Point right=attachment(a.back(),z.back(),true)-blend(a.back(),z.back(),fraction);
    Line axis{start};
    for(size_t j=1;j+1<knots.size();++j){
        double t=knots[j];
        Point p=blend(interpolate(a,u,t),interpolate(z,v,t),fraction)+blend(left,right,t);
        axis.push_back(braceChartPoint(sec,p));
    }
    axis.push_back(end);
    return axis;
}

inline void routeBracedFull(const nlohmann::json& geometry,const Rings& columns,
        const std::vector<Section>& sections,const zTsIO::SlicerUSDInput& input,
        Job& job,std::vector<Move>& moves,const std::vector<Move>& originals,Job* chartTracks=nullptr,Job* chartPaths=nullptr,Rings* capAxes=nullptr,Course* bedTracks=nullptr,Course* bedPath=nullptr){
    const auto& lower=geometry.at("lower");const auto& upper=geometry.at("upper");
    if(lower.empty())return;
    if(lower.size()!=upper.size()||sections.size()!=originals.size()+1||job.size()!=moves.size()+1)
        throw std::runtime_error("Mismatched brace guides or full course schedule");
    const auto& s=input.Settings;const auto& ps=input.PrintSettings;
    const double w=zTsField::printedWidth(s.BoundaryWidth.front(),true,s.DoubleBoundary,s.OverlapWidth);
    const double rib=zTsField::printedWidth(s.BracingWidth,false,s.DoubleBoundary,s.OverlapWidth);
    if(!(rib>0&&ps.InnerResampleLength>0))throw std::runtime_error("Invalid rib dimensions");
    Line bottom,top;
    for(const auto& c:columns){bottom.push_back(c.front());top.push_back(c.back());}
    const double anchor=rimParameter(bottom,Point(input.StartPoint.x,input.StartPoint.y,input.StartPoint.z));
    std::optional<seamCourses::BraceCurveSet> curves;
    size_t fixedId=0;
    if(geometry.contains("insertionCurves")){
        curves=seamCourses::BraceCurveSet::read(geometry.at("insertionCurves"));
        fixedId=geometry.at("centralTop").at("centralBraceId").get<size_t>();
        if(fixedId<1||fixedId>lower.size())throw std::runtime_error("Missing central bearing brace");
    }
    const auto junction=seamCourses::junctionBraceRails(geometry);
    auto makeTracks=[&](const Section& sec,size_t k){
        const double parity=k%2?1.:-1.;
        Course tracks{{sec.wallLoop(0,1.5*w-s.OverlapWidth),w,"inner"},
                      {sec.wallLoop(1,.5*w),w,"outer"}};
        for(auto& track:tracks){
            RouteMeasure loop(track.points);
            double at=sec.wallStation(Walls::track(track.role),loop,anchor);
            at=std::fmod(at+ps.SeamOffset+parity*s.SlotOffset*ps.SeamSize*.5+loop.total(),loop.total());
            if(at>1.e-5&&at<loop.total()-1.e-5){
                Line tail=loop.sub(at,loop.total()),head=loop.sub(0,at);
                tail.insert(tail.end(),head.begin()+1,head.end());track.points.swap(tail);
            }
        }
        for(size_t b=0;b<lower.size();++b){
            if(curves && b+1!=fixedId)continue;
            Line axis=authoredBraceAxis(readLine(lower.at(b)),readLine(upper.at(b)),bottom,top,sec);
            const bool backbone=geometry.contains("centralTop") && int(b+1)==geometry.at("centralTop").at("centralBraceId").get<int>();
            Stroke brace{std::move(axis),rib,"chart_brace",backbone};
            if(backbone && curves && curves->supportReturn)brace.drawnLevel=1;
            tracks.insert(tracks.end()-1,std::move(brace));
        }
        if(curves){
            const double row=seamCourses::FrontierDrawing::row(std::max(size_t(1),k),originals.size());
            auto axes=curveBraceAxes(sec,*curves,row,anchor,ps.SeamOffset,w);
            int level=curves->supportReturn?2:1;
            for(auto& axis:axes){
                for(size_t guide=1;guide+1<tracks.size();++guide){
                    if(drawnBraceCrosses(axis,tracks[guide].points))
                        throw std::runtime_error(std::string(level==2?"Near":"Far")+" drawn brace crosses "+
                            (guide==1?"the central support":"the other drawn brace")+" on body layer "+std::to_string(k));
                }
                Stroke brace{std::move(axis),rib,"chart_brace"};
                brace.drawnLevel=level++;
                tracks.insert(tracks.end()-1,std::move(brace));
            }
            if(!junction.empty()){
                Line axis{sec.rim.at(junction[0]),sec.rim.at(junction[1])};
                Stroke web{std::move(axis),rib,"chart_brace"};web.drawnLevel=-1;
                web.closeJunctionSlot=k==originals.size() && curves->extension.is_null();
                tracks.insert(tracks.end()-1,std::move(web));
            }
            if(capAxes && k==originals.size()){
                capAxes->clear();
                for(const auto& brace:tracks)if(brace.drawnLevel>0){
                    // The far support continues as the extension perimeter.
                    // Its untrimmed chart chord can lie outside a folded cap.
                    // Keep the guide index without lifting a discarded chord.
                    if(curves->supportReturn && brace.drawnLevel==1)capAxes->emplace_back();
                    else capAxes->push_back(sec.mapped(brace.points));
                }
            }
        }
        return tracks;
    };
    auto routeChart=[&](const Course& tracks,size_t k){
        return joinLower(tracks,s.BracingSlot*w,0,s.BracingSlot*rib,(k%2?1.:-1.)*s.SlotOffset,s.OverlapWidth);
    };
    if(bedTracks && bedPath){
        *bedTracks=makeTracks(sections.front(),0);
        *bedPath=routeChart(*bedTracks,0);
    }
    std::vector<size_t> rows;
    for(size_t i=0;i<moves.size();++i)if(moves[i].role=="lower")rows.push_back(i);
    if(rows.size()!=originals.size())throw std::runtime_error("Missing full brace layer");
    struct Stats {size_t turns=0,samples=0,low=0,high=0;double smallest=1.e100,largest=0;};
    std::vector<Stats> stats(rows.size());
    if(chartTracks)chartTracks->resize(rows.size());
    if(chartPaths)chartPaths->resize(rows.size());
    independentRows(rows.size(),[&](size_t row){
        auto& [turns,samples,low,high,smallest,largest]=stats[row];
        const size_t index=rows[row],k=row+1;
        auto& m=moves[index];
        const auto& baseline=originals.at(row);
        const auto& prev=sections.at(row);const auto& sec=sections.at(k);
        auto tracks=makeTracks(sec,k);
        Course path;
        try{
            path=routeChart(tracks,k);
            if(chartTracks)(*chartTracks)[row]=tracks;
            if(chartPaths)(*chartPaths)[row]=path;
            for(auto& line:path){
                if(line.role!="brace"){line.points=sec.mapped(line.points);continue;}
                // Keep every designed corner and both ends of the slot. Only
                // coalesce nearby facet splits within a single straight leg.
                Line mapped;
                const double spacing=std::min(double(s.LayerSpacing),.25*rib);
                const double tolerance=std::min(.02,.02*spacing);
                for(size_t e=1;e<line.points.size();++e){
                    auto leg=sec.mapped({line.points[e-1],line.points[e]});
                    if(mapped.empty())mapped.push_back(leg.front());
                    size_t start=0;
                    for(size_t j=1;j<leg.size();++j){
                        if(j+1<leg.size() && ((leg[j]-leg[start]).norm()<spacing ||
                                               (leg[j+1]-leg[j]).norm()<spacing)){
                            const Point v=leg[j+1]-leg[start];
                            // Longer chords require intermediate TCPs on the exact surface.
                            bool straight=v.norm()<=ps.InnerResampleLength;
                            for(size_t h=start+1;h<=j;++h){
                                Point delta=leg[h]-leg[start];
                                const double f=std::clamp(delta.dot(v)/std::max(1.e-16,v.squaredNorm()),0.,1.);
                                if((delta-f*v).norm()>tolerance){straight=false;break;}
                            }
                            if(straight)continue;
                        }
                        mapped.push_back(leg[j]);start=j;
                    }
                }
                line.points.swap(mapped);
            }
        }catch(const std::exception& e){
            throw std::runtime_error("Brace course "+std::to_string(k)+": "+e.what());
        }
        // Only the inner wall is cut. Retain the scheduled TCPs, including
        // partial-adjusted receiver heights, wherever that wall survives.
        size_t count=0;Line line;
        while(count<baseline.targets.size()&&baseline.targets[count].role=="inner")
            line.push_back(baseline.targets[count++].p);
        if(count<2||baseline.targets.size()!=m.targets.size())
            throw std::runtime_error("Brace receiver lost its full wall reference");
        RouteMeasure wall(line);std::vector<Target> out;
        for(const auto& stroke:path){
            if(stroke.role=="inner"){
                double from=wall.nearest(stroke.points.front()),to=wall.nearest(stroke.points.back());
                if(!(to>from))throw std::runtime_error("Reversed brace wall trim");
                if(out.empty())out.push_back(m.targets.front());
                for(size_t j=1;j<count;++j)
                    if(wall.at[j]>from+1.e-6&&wall.at[j]<to-1.e-6)out.push_back(m.targets[j]);
                auto it=std::lower_bound(wall.at.begin()+1,wall.at.end(),to);
                size_t j=std::min(count-1,size_t(it-wall.at.begin()));
                double f=std::clamp((to-wall.at[j-1])/std::max(1.e-12,wall.at[j]-wall.at[j-1]),0.,1.);
                const auto& a=m.targets[j-1];const auto& b=m.targets[j];
                out.push_back({stroke.points.back(),blend(a.axis,b.axis,f).normalized(),
                    (1-f)*a.height+f*b.height,w,"inner"});
                out.back().wallSide=b.wallSide;
            }else if(stroke.role=="brace"){
                ++turns;
                for(size_t j=1;j<stroke.points.size();++j){
                    const Point& a=stroke.points[j-1];const Point& b=stroke.points[j];
                    int n=std::max(1,int(std::ceil((b-a).norm()/ps.InnerResampleLength)));
                    for(int l=1;l<=n;++l){
                        Point p=blend(a,b,double(l)/n),below,axis=sec.normal(p);
                        prev.normal(p,&below);double h=axis.dot(p-below);
                        if(h<0){h=-h;axis=-axis;}
                        if(!std::isfinite(h)||h<1.e-8)throw std::runtime_error("Degenerate projected brace height");
                        out.push_back({p,axis,h,rib,"brace",stroke.receiving});
                        smallest=std::min(smallest,h);largest=std::max(largest,h);
                        ++samples;low+=h<s.LayerSpacing-1.e-7;high+=h>2*s.LayerSpacing+1.e-7;
                    }
                }
            }
        }
        out.insert(out.end(),m.targets.begin()+count,m.targets.end());
        m.targets.swap(out);m.unsupported.clear();job[index+1]=std::move(path);
    });
    size_t turns=0,samples=0,low=0,high=0;
    double smallest=1.e100,largest=0;
    for(const auto& row:stats){
        turns+=row.turns;samples+=row.samples;low+=row.low;high+=row.high;
        smallest=std::min(smallest,row.smallest);largest=std::max(largest,row.largest);
    }
    const size_t guideCount=curves?(curves->levelCount()+(curves->supportReturn?0:1)+!junction.empty()):lower.size();
    if(turns!=2*guideCount*rows.size()||!samples)
        throw std::runtime_error("Incomplete full-course brace routing");
    std::cout<<"Full brace turns "<<turns<<" samples "<<samples<<" projected "<<smallest<<" .. "<<largest
             <<" low "<<low<<" high "<<high<<std::endl;
}
