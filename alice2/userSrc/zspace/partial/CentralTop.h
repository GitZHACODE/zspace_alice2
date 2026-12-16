#pragma once
// The reference shell is a ruled strip between two measured planar rims.
// Its closing edge is supported by a double-lane brace in the main block.
namespace centralTop {
#include "CentralContact.h"
struct Plane {
    Point center,normal;
    explicit Plane(const Line& ring):center(Point::Zero()),normal(Point::Zero()) {
        for(size_t i=0;i<ring.size();++i){
            center+=ring[i];
            normal+=(ring[i]-ring.front()).cross(ring[(i+1)%ring.size()]-ring.front());
        }
        center/=double(ring.size());
        if(normal.norm()<1.e-6)throw std::runtime_error("Degenerate reference top plane");
        normal.normalize();
        for(const auto& p:ring)if(std::abs((p-center).dot(normal))>.01)
            throw std::runtime_error("Reference top rim is not planar");
    }
};
#include "TieredTop.h"
// The bead loft turns its cross-section at each exported TCP. At a sharp
// wall/brace junction, preserve the straight-leg width on either side of
// that turn by adding two collinear TCPs. All existing poses stay fixed.
inline Move guardedCap(const Move& cap,const std::vector<Move>& printed,bool checkRays) {
    Move fitted=cap;fitted.targets.clear();fitted.unsupported.clear();
    const auto& v=cap.targets;const size_t n=v.size();std::vector<bool> turns(n,false);
    for(size_t i=1;i+1<n;++i){
        Point a=v[i].p-v[i-1].p,b=v[i+1].p-v[i].p;
        turns[i]=a.dot(b)<.90*a.norm()*b.norm()&&
            (v[i].role=="brace"||v[i+1].role=="brace"||v[i].role=="wall_return"||v[i+1].role=="wall_return");
    }
    std::optional<domain::RayTree> support;
    if(checkRays){
        std::vector<BeadFacet> surface;
        for(size_t j=printed.size()-1;j>0;){
            const auto& prior=printed[--j];auto roof=beadSurface(prior,true);
            surface.insert(surface.end(),roof.begin(),roof.end());if(prior.role=="lower")break;
        }
        support.emplace(surface);
    }
    std::set<size_t> missed(cap.unsupported.begin(),cap.unsupported.end());
    for(size_t i=0;i<n;++i){
        if(missed.contains(i))fitted.unsupported.push_back(fitted.targets.size());
        fitted.targets.push_back(v[i]);
        if(i+1==n)break;
        const auto& a=v[i];const auto& b=v[i+1];double length=(a.p-b.p).norm();
        const double guard=.25*std::min(a.width,b.width);
        if(length<2.5*guard)continue;
        auto insert=[&](double t){
            Target q{blend(a.p,b.p,t),blend(a.axis,b.axis,t).normalized(),(1-t)*a.height+t*b.height,
                     (1-t)*a.width+t*b.width,b.role};
            if(support&&!std::isfinite(support->distance(q.p,q.axis,1.e6)))fitted.unsupported.push_back(fitted.targets.size());
            fitted.targets.push_back(std::move(q));
        };
        if(turns[i])insert(guard/length);
        if(turns[i+1])insert(1.-guard/length);
    }
    return fitted;
}
struct ExtensionRow {
    double half;
    std::vector<std::array<double,2>> reaches;
};
inline int append(Job& paths,std::vector<Move>& moves,const nlohmann::json& g,const zTsIO::SlicerUSDInput& input,bool checkRays,
                  const Rings* drawnBodyAxes=nullptr,bool supportReturn=false,bool anchorShortest=false,const nlohmann::json* extension=nullptr,std::vector<ExtensionRow>* chartRows=nullptr,const std::vector<size_t>& junction={}){
    if(chartRows)chartRows->clear();
    if(!g.contains("centralTop"))return 0;
    if(moves.empty() || paths.size()!=moves.size()+1 || moves.back().role!="lower")
        throw std::runtime_error("Reference top requires a deposited full cap");
    const auto& data=g.at("centralTop");
    Line root=readLine(data.at("contact")),free=readLine(data.at("free"));
    const size_t n=root.size();
    const auto edge=data.at("centralEdge").get<std::array<size_t,2>>();
    const int guide=data.at("centralBraceId").get<int>();
    if(n<3||free.size()!=n||edge[0]>=n||edge[1]!=(edge[0]+1)%n||guide<1||size_t(guide)>g.at("upper").size())
        throw std::runtime_error("Missing continuous reference top boundary or supporting brace");
    auto brace=readLine(g.at("upper").at(guide-1));
    if(brace.size()!=2 || std::min((brace[0]-root[edge[0]]).norm()+(brace[1]-root[edge[1]]).norm(),
        (brace[1]-root[edge[0]]).norm()+(brace[0]-root[edge[1]]).norm())>.05)
        throw std::runtime_error("Central brace does not meet the reference top");
    size_t central=edge[0];
    auto upperGuides=drawnBodyAxes?drawnUpperGuides(*drawnBodyAxes,root,free,supportReturn):readUpperGuides(data);
    std::optional<seamCourses::BraceCurveSet> authored;
    if(extension && !extension->is_null()){
        authored=seamCourses::BraceCurveSet::read(*extension);
        upperGuides.clear();
        for(int level=authored->supportReturn?1:0;level<int(authored->levelCount());++level)
            upperGuides.push_back({level+2,{},{},level+1});
    }
    if(drawnBodyAxes && !authored){
        if(!junction.empty()){
            const auto rails=data.at("contactRailIndices").get<std::vector<size_t>>();
            UpperGuide web{3,{},{},int(upperGuides.size()+1)};
            for(size_t id:junction){
                size_t i=std::find(rails.begin(),rails.end(),id)-rails.begin();
                web.contact.push_back(root.at(i));web.free.push_back(free.at(i));
            }
            upperGuides.push_back(std::move(web));
        }
    }
    if(drawnBodyAxes){
        std::cout<<"Planar top drawn web continuations "<<upperGuides.size()<<" of "<<drawnBodyAxes->size()<<" body axes | IDs";
        for(const auto& web:upperGuides)std::cout<<" "<<web.middle;
        if(supportReturn)std::cout<<" | body return 1 continues as closing perimeter";
        std::cout<<std::endl;
    }
    const auto rails=data.at("contactRailIndices").get<std::vector<size_t>>();
    const size_t columns=g.at("columns").size();
    if(rails.size()!=n||!columns)throw std::runtime_error("Missing reference rim rail correspondence");
    // Continue the main inner-wall direction on the common boundary.
    const size_t i=(central+1)%n,j=(i+1)%n;
    const bool reversed=(rails[i]+1)%columns!=rails[j];
    if(reversed){
        if((rails[j]+1)%columns!=rails[i])throw std::runtime_error("Reference rim does not follow the wall rails");
        std::reverse(root.begin(),root.end());std::reverse(free.begin(),free.end());central=n-1-edge[1];
    }
    Rings rails3d;
    if(data.contains("meshRails")){
        for(const auto& rail:data.at("meshRails"))rails3d.push_back(readLine(rail));
        if(reversed)std::reverse(rails3d.begin(),rails3d.end());
        if(rails3d.size()!=n)throw std::runtime_error("Extension hard edge count mismatch");
        for(size_t k=0;k<n;++k){
            auto& line=rails3d[k];
            if(line.size()<2||(line.front()-root[k]).norm()>.01||(line.back()-free[k]).norm()>.01)
                throw std::runtime_error("Extension hard edge does not meet both rims");
            line.front()=root[k];line.back()=free[k];
        }
        std::cout<<"Extension QuadRemesh hard edges "<<n<<std::endl;
    }
    Plane contact(root),top(free);
    if(contact.normal.dot(top.center-contact.center)<0.)contact.normal=-contact.normal;
    if(top.normal.dot(contact.normal)<0.)top.normal=-top.normal;
    const auto& s=input.Settings;const auto& ps=input.PrintSettings;
    const double wall=zTsField::printedWidth(s.BoundaryWidth.front(),true,s.DoubleBoundary,s.OverlapWidth);
    const double rib=zTsField::printedWidth(s.BracingWidth,false,s.DoubleBoundary,s.OverlapWidth);
    const double floor=s.LayerSpacing;
    if(!(floor>0&&wall>s.OverlapWidth&&rib>s.OverlapWidth&&ps.SeamSize>=0&&ps.ResampleLength>0&&ps.InnerResampleLength>0))
        throw std::runtime_error("Invalid reference top deposition settings");
    // Intersect every reference rail with the same plane. Directly blending
    // corresponding vertices on this tapered shell produces twisted courses.
    auto cutPlane=[&](const Point& anchor,const Point& normal){
        Line rim;
        for(size_t e=0;e<n;++e){
            Point v=free[e]-root[e];double advance=normal.dot(v);
            if(!(advance>1e-6))throw std::runtime_error("Reference top rail reverses");
            const double fraction=(anchor-root[e]).dot(normal)/advance;
            if(rails3d.empty()||fraction<=0.||fraction>=1.){
                rim.push_back(root[e]+v*fraction);
                continue;
            }
            const auto& line=rails3d[e];
            for(size_t k=1;k<line.size();++k){
                const double a=(line[k-1]-anchor).dot(normal), b=(line[k]-anchor).dot(normal);
                if(b<=a)throw std::runtime_error("Folded extension hard edge");
                if(a<=0.&&b>=0.)rim.push_back(blend(line[k-1],line[k],-a/(b-a)));
                if(b>=0.)break;
            }
            if(rim.size()!=e+1)throw std::runtime_error("Missing extension plane intersection");
        }
        return rim;
    };
    size_t shortestIndex=0;
    for(size_t e=1;e<n;++e)
        if((free[e]-root[e]).squaredNorm()<(free[shortestIndex]-root[shortestIndex]).squaredNorm())shortestIndex=e;
    const double shortestRail=(free[shortestIndex]-root[shortestIndex]).norm();
    // Seat the first independent cut parallel to the body contact. Subsequent
    // cuts rotate continuously to the free plane about their rail station.
    double firstRailFraction=0.;
    auto section=[&](double t,Point& normal){
        double rotation=t;
        if(anchorShortest && firstRailFraction<1.)
            rotation=std::clamp((t-firstRailFraction)/(1.-firstRailFraction),0.,1.);
        normal=blend(contact.normal,top.normal,rotation).normalized();
        if(anchorShortest)return cutPlane(blend(root[shortestIndex],free[shortestIndex],t),normal);
        return cutPlane(blend(contact.center,top.center,t),normal);
    };
    // The original extension method insets both walls and uses the brace width
    // on a receiving span. Use the standard inset also on the chord; its physical backing is on the receiving sheet.
    std::vector<double> edgeShift(n,0.);double seamShift=0.,seamExtra=0.,fit=0.,seamRegister=0.;
    auto lanes=[&](const Line& rim){
        Plane plane(rim);
        std::array<Line,2> lines;
        for(int lane=0;lane<2;++lane){
            auto offset=[&](size_t e){return fit*edgeShift[e]+(e==central?(lane?.5*rib:1.5*rib-s.OverlapWidth):
                                                               (lane?.5*wall:1.5*wall-s.OverlapWidth));};
            for(size_t e=0;e<n;++e){
                size_t prev=(e+n-1)%n;
                Point a=plane.normal.cross(rim[e]-rim[prev]).normalized();
                Point b=plane.normal.cross(rim[(e+1)%n]-rim[e]).normalized();
                const double dot=a.dot(b);
                Point shift;
                if(1-dot*dot<1e-10){
                    if(dot<0||std::abs(offset(e)-offset(prev))>.001)throw std::runtime_error("Invalid reference top miter");
                    shift=a*offset(e);
                }else shift=offset(prev)*a+(offset(e)-dot*offset(prev))*(b-dot*a)/(1-dot*dot);
                lines[lane].push_back(rim[e]+shift);
            }
        }
        return lines;
    };
    // Each planar cut has one flattened chart. Keep its two complete
    // contours available for seam registration and for the brace router.
    std::array<Rings,2> cachedLanes;
    Line lastRim;
    auto wallSpans=[&](const Line& rim)->const std::array<Rings,2>&{
        if(anchorShortest && lastRim==rim)return cachedLanes;
        cachedLanes={};
        if(anchorShortest){
            const Point origin=rim.front(),x=(rim[1]-origin).normalized();
            const Point y=Plane(rim).normal.cross(x).normalized();
            Line uv;for(const auto& p:rim)uv.emplace_back((p-origin).dot(x),(p-origin).dot(y),0.);
            zIntArray ids(n,0);ids[central]=1;
            const auto fields=fieldWalls(uv,ids,{s.BoundaryWidth.front(),s.BracingWidth},s.OverlapWidth,s.FieldCellSize,true);
            for(int lane=0;lane<2;++lane)for(const auto& span:fields[lane].sides){
                auto& line=cachedLanes[lane].emplace_back();
                for(const auto& q:span)line.push_back(origin+q.x()*x+q.y()*y);
            }
            lastRim=rim;
        }else{
            auto pair=lanes(rim);
            for(int lane=0;lane<2;++lane)for(size_t e=0;e<n;++e)
                cachedLanes[lane].push_back({pair[lane][e],pair[lane][(e+1)%n]});
        }
        return cachedLanes;
    };
    moves.back()=guardedCap(moves.back(),moves,checkRays);
    const Move& cap=moves.back();
    Point seamHint=cap.targets.front().p;
    auto endLip=std::find_if(cap.targets.begin(),cap.targets.end(),[](const Target& t){return t.role=="wall_return";});
    if(endLip!=cap.targets.end())seamHint=.5*(seamHint+endLip->p);
    const auto contactLanes=wallSpans(root), freeLanes=wallSpans(free);
    size_t seamEdge=n;double fraction=0.,best=1.e100;
    for(size_t e=0;e<n;++e)if(e!=central){
        Point v=root[(e+1)%n]-root[e];double room=v.norm();
        for(const auto* pair:{&contactLanes,&freeLanes})for(const auto& line:*pair)
            room=std::min(room,RouteMeasure(line[e]).total());
        const double margin=(.5*ps.SeamSize+.01)/room;
        if(!(margin<.5))continue;
        double u=std::clamp((seamHint-root[e]).dot(v)/v.squaredNorm(),margin,1.-margin);
        double distance=(seamHint-root[e]-u*v).squaredNorm();
        if(distance<best){best=distance;seamEdge=e;fraction=u;}
    }
    if(seamEdge==n)throw std::runtime_error("Reference top has no exterior edge for the seam");
    // The body cap already carries one half of the stagger. Recover the
    // neutral station on each inset lane before alternating across the joint.
    const auto bodies=std::count_if(moves.begin(),moves.end(),[](const Move& m){return m.role=="lower";});
    const double halfWalk=.5*ps.SeamSize*s.SlotOffset;
    const Point seamDirection=root[(seamEdge+1)%n]-root[seamEdge];
    const double sense=seamDirection.dot(cap.targets[1].p-cap.targets[0].p)<0.?-1.:1.;
    const double capWalk=(bodies%2?1.:-1.)*sense*halfWalk;
    std::array<double,2> neutral{fraction,fraction};
    if(halfWalk!=0. && endLip!=cap.targets.end() && endLip!=cap.targets.begin()){
        for(int lane=0;lane<2;++lane){
            RouteMeasure arc(contactLanes[lane][seamEdge]);
            const Point lip=lane?cap.targets.back().p:cap.targets.front().p;
            const Point other=lane?endLip->p:(endLip-1)->p;
            neutral[lane]=(arc.nearest(.5*(lip+other))-capWalk)/arc.total();
        }
    }
    auto course=[&](const Line& rim,int row){
        const auto& pair=wallSpans(rim);Course route;
        for(int lane=0;lane<2;++lane){
            const auto& line=pair[lane];Course strokes;
            for(size_t j=0;j<=n;++j){
                size_t e=(seamEdge+j)%n;Line span=line[e];
                if(j==0||j==n){
                    RouteMeasure arc(span);const double length=arc.total();
                    const double half=std::min(.5*ps.SeamSize+fit*seamExtra,.5*length-.001);
                    if(half<.5*ps.SeamSize-1.e-6)throw std::runtime_error("Reference top seam exceeds its edge");
                    const double margin=half+.0001+std::abs(halfWalk);
                    if(length<2.*margin)throw std::runtime_error("Extension seam edge too short for slot offset");
                    const double base=std::clamp(neutral[lane]*length+fit*seamShift+seamRegister,margin,length-margin);
                    const double center=base+(row%2?-capWalk:capWalk);
                    span=j==0?arc.sub(center+half,length):arc.sub(0.,center-half);
                }
                const std::string role=e==central?"extension_brace_width":"extension_wall_width";
                for(size_t h=1;h<span.size();++h){
                    strokes.push_back({{span[h-1],span[h]},e==central?rib:wall,role+(lane?"_outer":"_inner")});
                    strokes.back().wallSide=int(e);
                }
            }
            if(lane){
                route.push_back({{route.back().points.back(),strokes.back().points.back()},wall,"wall_return"});
                std::reverse(strokes.begin(),strokes.end());
                for(auto& stroke:strokes)std::reverse(stroke.points.begin(),stroke.points.end());
            }
            route.insert(route.end(),strokes.begin(),strokes.end());
        }
        return route;
    };
    auto registeredRim=[&](const Line& rim){
        Line closed=rim;closed.push_back(rim.front());
        RouteMeasure measure(closed);
        const double seam=measure.nearest(blend(rim[seamEdge],rim[(seamEdge+1)%n],fraction));
        return std::make_pair(std::move(closed),seam);
    };
    auto layout=[&](const Line& rim,int row,const std::pair<Point,Point>* guidePlane=nullptr){
        auto guides=upperGuides;
        if(authored){
            auto [ring,seam]=registeredRim(rim);
            RouteMeasure arc(ring);
            const double t=std::clamp((rim[shortestIndex]-root[shortestIndex]).dot(free[shortestIndex]-root[shortestIndex])/(shortestRail*shortestRail),0.,1.);
            const Point normal=Plane(rim).normal;
            for(auto& g:guides)for(int side=0;side<2;++side){
                const double reach=authored->fraction(g.reachLevel-1,side,t)*.5*arc.total();
                const Point p=arc.sample(std::fmod(seam+(side?reach:-reach)+arc.total(),arc.total()));
                g.contact.push_back(p-normal);g.free.push_back(p+normal);
            }
        }
        return UpperRoute(course(rim,row),rim,guides,rib,wall,input.Settings.BracingSlot*rib,
                          (row%2?1.:-1.)*s.SlotOffset,s.OverlapWidth,guidePlane);
    };
    double least=1.e100, weighted=0.,length=0.;
    for(size_t e=0;e<n;++e){
        const size_t next=(e+1)%n;
        auto depth=[&](size_t j){return (free[j]-root[j]).dot(contact.normal);};
        least=std::min(least,depth(e));double ds=(root[next]-root[e]).norm();
        weighted+=ds*.5*(depth(e)+depth(next));length+=ds;
    }
    int count=std::max(1,int(std::min(std::round(weighted/length/1.35),std::floor(least/floor))));
    // Each rail step covers at least floor*cos(step tilt). The slice normals
    // turn monotonically, so the sum of these cosines is at least
    // count - 1 + cos(total tilt). Test the largest possible count first.
    if(anchorShortest){
        if(shortestRail<floor-1.e-7)throw std::runtime_error("Shortest extension rail is below the configured initial spacing");
        count=std::max(1,int(std::floor((shortestRail+1.e-7)/floor)));
    }else if(supportReturn){
        const double tiltCos=std::clamp(contact.normal.dot(top.normal),0.,1.);
        count=std::max(1,int(std::floor(shortestRail/floor+1.-tiltCos+1.e-8)));
    }
    // The cap is a folded surface. Audit the actual deposited bead, including
    // both sides of the central junction, instead of treating its plane as solid.
    const bool inspectContact=checkRays || !drawnBodyAxes;
    const auto capFacets=inspectContact?beadSurface(cap,true):std::vector<BeadFacet>{};
    if(inspectContact && capFacets.empty())throw std::runtime_error("Missing central brace cap footprint");
    std::optional<domain::RayTree> capTree;
    if(inspectContact)capTree.emplace(capFacets);
    int misses=0,probes=0,chordMisses=0,chordProbes=0;
    Job added;std::vector<Move> deposited;
    std::vector<std::vector<UpperCandidate>> options;
    std::vector<std::pair<Point,Point>> previousPlanes;
    // Seat the straight spans as complete wall pairs. Both lanes move by
    // the same amount and retain their widths and spacing. Transfer the small
    // adjustments to zero at the free rim. Keep the printing axes fixed.
    double firstT=anchorShortest && count>1?floor/shortestRail:1./count;
    firstRailFraction=firstT;
    double before=0.,uncovered=0.,tooClose=0.,verticalMiss=0.;
    fit=1.;
    // If a folded cap blocks the ordinary first plane, try a contact-parallel
    // course before advancing the entire tapered section. This avoids lifting
    // the already tall side of the wedge just to clear one junction.
    const double parallelHeight=1.85*floor;
    Point parallelCenter=contact.center+parallelHeight*contact.normal;
    bool parallelFirst=false;
    if(inspectContact)for(double factor:{1.,0.,1.25,1.5,1.75,2.,2.5}){
        parallelFirst=factor==0.;
        if(parallelFirst&&(count<2||std::any_of(free.begin(),free.end(),[&](const Point& q){
            return (q-parallelCenter).dot(contact.normal)<=floor;})))continue;
        // Start at the requested distance along the extension rail. Share
        // the residual over the following full intervals to land on the tip.
        firstT=anchorShortest?(count==1?1.:floor/shortestRail):std::min(1.,factor/count);
        if(anchorShortest)firstRailFraction=firstT;
        Point firstNormal;
        Line firstRim;
        if(parallelFirst){
            std::fill(edgeShift.begin(),edgeShift.end(),0.);seamShift=seamExtra=0.;
            firstNormal=contact.normal;firstRim=cutPlane(parallelCenter,firstNormal);
        }else firstRim=section(firstT,firstNormal);
        ContactFootprint material(capFacets,firstRim.front(),firstNormal,firstNormal,1.e-6,6.*floor);
        ContactFootprint gravity(capFacets,firstRim.front(),firstNormal,Point::UnitZ(),1.e-6,12.*floor);
        // On an inclined rail, the intended normal clearance can be less
        // than its arc pitch. Penalize a cap protrusion into that clearance.
        double clearance=floor+.001;
        if(anchorShortest){
            const double alignment=contact.normal.dot(firstNormal);
            for(const auto& p:firstRim)
                clearance=std::min(clearance,(p-contact.center).dot(contact.normal)/alignment-.001);
        }
        ContactFootprint obstruction(capFacets,firstRim.front(),firstNormal,firstNormal,1.e-6,clearance);
        auto measure=[&](){
            std::array<double,3> length{};
            auto contactPath=upperGuides.empty()?course(firstRim,1):layout(firstRim,1).path();
            for(const auto& stroke:contactPath){
                const Point& a=stroke.points.front();const Point& b=stroke.points.back();
                length[0]+=std::max(0.,(b-a).norm()-material.covered(a,b));
                length[1]+=obstruction.covered(a,b);
                length[2]+=std::max(0.,(b-a).norm()-gravity.covered(a,b));
            }
            return length;
        };
        auto debt=[&](){
            const auto length=measure();
            double score=length[0]+1000.*length[1]+.35*length[2];
            for(double v:edgeShift)score+=.001*v*v;
            return score+.002*(std::abs(seamShift)+seamExtra);
        };
        if(factor==1.)before=measure()[0];
        for(int sweep=0;sweep<2;++sweep){
            for(size_t u=0;u<n+2;++u){
                double& value=u<n?edgeShift[u]:u==n?seamShift:seamExtra;
                double bestValue=value,score=debt();
                double bound=u==central?.40*rib:u<n?.40*wall:.5*ps.SeamSize;
                for(int i=u==n+1?0:-8;i<=8;++i){
                    value=bound*i/8.;double e=debt();
                    if(e<score-1.e-8){score=e;bestValue=value;}
                }
                value=bestValue;
            }
        }
        const auto measured=measure();uncovered=measured[0];tooClose=measured[1];verticalMiss=measured[2];
        if(anchorShortest||tooClose<1.e-5||firstT>=1.)break;
    }
    if(tooClose>.001&&!drawnBodyAxes)throw std::runtime_error("Reference top cannot clear the deposited cap by the minimum height");
    if(parallelFirst&&!upperGuides.empty()){
        // Once the contact-parallel seat is fitted, test lower parallel planes
        // on exactly the same cap, with the same bead lanes and held seam.
        // Reject any obstruction over the full continuous paths and any
        // increase in axis or gravity misses compared with the fitted seat.
        const double allowedMiss=uncovered+.001,allowedVertical=verticalMiss+.001;
        for(int i=0;i<5;++i){
            const double height=std::lerp(std::min(1.35,parallelHeight),parallelHeight,i/5.);
            if(height<floor)continue;
            const Point center=contact.center+height*contact.normal;
            const auto rim=cutPlane(center,contact.normal);
            const auto test=layout(rim,1).path();
            const ContactFootprint material(capFacets,center,contact.normal,contact.normal,1.e-6,6.*floor),
                vertical(capFacets,center,contact.normal,Point::UnitZ(),1.e-6,12.*floor),
                tooLow(capFacets,center,contact.normal,contact.normal,1.e-6,floor+.001);
            double missed=0.,vert=0.,low=0.;
            for(const auto& seg:test){
                const auto& a=seg.points.front();const auto& b=seg.points.back();const double length=(a-b).norm();
                missed+=std::max(0.,length-material.covered(a,b));vert+=std::max(0.,length-vertical.covered(a,b));
                low+=tooLow.covered(a,b);
                if(low>.001||missed>allowedMiss||vert>allowedVertical)break;
            }
            if(low<=.001&&missed<=allowedMiss&&vert<=allowedVertical){
                parallelCenter=center;uncovered=missed;verticalMiss=vert;tooClose=low;break;
            }
        }
    }
    if(firstT>=1.)count=1;
    if(inspectContact)std::cout<<(parallelFirst?"Contact-parallel entry | ":"")<<"Planar contact uncovered length "<<before<<" -> "<<uncovered
             <<" mm | gravity uncovered "<<verticalMiss<<" mm | below-clearance length "<<tooClose<<" mm | seam shift "<<seamShift
             <<" half-gap addition "<<seamExtra<<" mm"<<std::endl;
    int lowestCount=std::max(1,count-int(std::ceil(.32*count)));
    double bestScore=std::numeric_limits<double>::infinity(),initialExcess=std::numeric_limits<double>::infinity();
    Job bestPaths;std::vector<Move> bestMoves;
    int bestCount=0,bestInserted=0,bestTriggered=0,bestFeasible=0;
    std::array<int,4> bestProbes{};
    for(;;){
        const std::array<double,3> ramps{0.,.04,-.04};
        bool hasSchedule=false;
        for(double ramp:ramps){
            std::vector<std::vector<Move>> drawnGaps,footprints;
            std::optional<UpperRoute> priorDesign;
            Line priorRim=root;
            if(anchorShortest && drawnBodyAxes && !upperGuides.empty())priorDesign.emplace(layout(root,0));
            Point prevNormal=contact.normal,prevCenter=contact.center;
            added.clear();deposited.clear();options.clear();previousPlanes.clear();double minimum=1.e100;
            for(int k=1;k<=count;++k){
                const double u=count==1?1.:double(k-1)/(count-1);
                // Bounded monotone pitch can open a complete second bay through
                // the thicker part of the wedge while preserving both end planes.
                const double progress=u+ramp*u*(1.-u);
                fit=1.-progress;
                Point normal;
                Line rim;
                if(parallelFirst){
                    normal=blend(contact.normal,top.normal,progress).normalized();
                    rim=cutPlane(blend(parallelCenter,top.center,progress),normal);
                }else rim=section(firstT+(1.-firstT)*progress,normal);
                if(supportReturn){
                    const double alignment=normal.dot(prevNormal);
                    for(const Point& p:rim)minimum=std::min(minimum,(p-prevCenter).dot(prevNormal)/alignment);
                }
                // Register both seam lips to the roof of the preceding full's
                // square-ended beads. A constant perimeter fraction on a tapered
                // rail otherwise walks the open ends into the as-yet empty seam.
                seamRegister=0.;
                if(halfWalk==0.&&!upperGuides.empty()&&!deposited.empty()){
                    const auto current=course(rim,k);const auto& prev=deposited.back().targets;
                    auto required=[&](const Point& p,const Target& end,const Target& inside,const Point& tangent){
                        const double h=(p-prevCenter).dot(prevNormal)/normal.dot(prevNormal);
                        Point t=(inside.p-end.p).normalized();
                        const double scale=(tangent-normal*(tangent.dot(prevNormal)/normal.dot(prevNormal))).dot(t);
                        if(scale<.75)throw std::runtime_error("Upper seam direction no longer matches prior layer");
                        return (.015-(p-h*normal-end.p).dot(t))/scale;
                    };
                    const auto& a=current.front().points;const auto& b=current.back().points;
                    seamRegister=std::max(0.,std::max(required(a.front(),prev.front(),prev[1],(a.back()-a.front()).normalized()),
                                required(b.back(),prev.back(),prev[prev.size()-2],(b.front()-b.back()).normalized())));
                }
                Course path;
                std::vector<UpperFieldBrace> fieldBraces;
                std::vector<UpperCandidate> bays;
                std::vector<Move> drawnPasses;
                if(upperGuides.empty())path=course(rim,k);
                else{
                    const auto design=layout(rim,k);path=design.path();
                    fieldBraces=design.fieldBraces();
                    const double alignment=prevNormal.dot(normal);
                    if(drawnBodyAxes){
                        // Nearer returns print first. The closing support is part of the rim.
                        for(size_t pass=1;pass<=design.ids.size();++pass){
                            const size_t bay=design.ids.size()+1-pass;
                            const double f=double(pass)/(1+design.ids.size());
                            Move m;
                            if(priorDesign){
                                if(pass==1)footprints.emplace_back();
                                m=interpolateUpper(priorDesign->path(bay),design.path(bay),f,prevNormal,normal,input,footprints.back().emplace_back());
                                m.upperFieldBraces=design.fieldBraces();
                                const auto lowerBraces=priorDesign->fieldBraces();
                                for(size_t g=0;g<m.upperFieldBraces.size();++g){
                                    auto& brace=m.upperFieldBraces[g];
                                    brace.trim=std::lerp(lowerBraces[g].trim,brace.trim,f);
                                    for(size_t j=0;j<brace.axis.size();++j)brace.axis[j]=blend(lowerBraces[g].axis.at(j),brace.axis[j],f);
                                }
                                for(size_t j=0;j<n;++j)m.upperFieldRim.push_back(blend(priorRim[j],rim[j],f));
                                if(reversed)std::reverse(m.upperFieldRim.begin(),m.upperFieldRim.end());
                            }else{
                                const Point pc=rim.front()-(1.-f)*normal*((rim.front()-prevCenter).dot(prevNormal)/alignment);
                                const Point pn=((1.-f)*prevNormal+f*alignment*normal).normalized();
                                auto at=layout(cutPlane(pc,pn),k);
                                m=sampleUpper(at.path(bay),pn,prevCenter,prevNormal,input);
                                m.upperFieldBraces=at.fieldBraces();
                            }
                            m.role="extension_partial";m.terminalBrace=design.ids.at(bay-1);
                            m.braceReachLevel=upperGuides.at(bay-1).reachLevel;
                            for(size_t h=1;h<m.targets.size();++h){
                                const auto& r=m.targets[h].role;
                                if(r.find("_terminal_")==std::string::npos)continue;
                                const size_t lane=r.ends_with("_inner")?0:2;
                                if(m.terminalRanges[lane]<0)m.terminalRanges[lane]=int(h-1);
                                m.terminalRanges[lane+1]=int(h);
                            }
                            if(m.terminalRanges[0]<0||m.terminalRanges[2]<0)
                                throw std::runtime_error("Incomplete drawn upper return on guide "+std::to_string(m.terminalBrace));
                            drawnPasses.push_back(std::move(m));
                        }
                        if(priorDesign){priorDesign=design;priorRim=rim;}
                    }else{
                        const Point halfPoint=rim.front()-normal*(.5*(rim.front()-prevCenter).dot(prevNormal)/alignment);
                        std::pair<Point,Point> guidePlane{halfPoint,(prevNormal+alignment*normal).normalized()};
                        const auto middle=layout(rim,k,&guidePlane);
                        for(size_t bay=1;bay<=design.ids.size();++bay){
                            try{bays.push_back({design.ids[bay-1],middle.path(bay),middle.fieldBraces()});}
                            catch(const std::runtime_error&){/* A bay can lie across the seam. */}
                        }
                    }
                }
                Move move=sampleUpper(path,normal,prevCenter,prevNormal,input);
                move.upperFieldBraces=std::move(fieldBraces);
                move.layer=int(moves.size())+k-1;
                for(const auto& t:move.targets)minimum=std::min(minimum,t.height);
                if(drawnBodyAxes)drawnGaps.push_back(std::move(drawnPasses));
                options.push_back(std::move(bays));previousPlanes.emplace_back(prevCenter,prevNormal);
                prevNormal=normal;prevCenter=rim.front();added.push_back(std::move(path));deposited.push_back(std::move(move));
            }
            if(!anchorShortest && minimum<floor-1.e-7){
                if(count==1)throw std::runtime_error("Reference top depth is below its configured minimum course height");
                if(upperGuides.empty())break;
                continue;
            }
            hasSchedule=true;
            if(drawnBodyAxes){
                const size_t partials=drawnGaps.size()*upperGuides.size();
                for(size_t i=0;i<drawnGaps.size();++i)drawnGaps[i].push_back(std::move(deposited[i]));
                footprints.resize(drawnGaps.size());
                appendDrawnUpper(paths,moves,drawnGaps,6.*floor,checkRays,footprints);
                std::cout<<"Drawn planar top: "<<count<<" full, "<<partials<<" partial | "
                         <<upperGuides.size()<<" drawn returns per gap"<<std::endl;
                if(chartRows){
                    // Display the same seam, section parameter and rim used for routing.
                    for(int k=0;k<=count;++k){
                        const double t=double(k)/count;
                        Point normal;const Line rim=section(t,normal);
                        auto [ring,seam]=registeredRim(rim);RouteMeasure arc(ring);
                        ExtensionRow row{.5*arc.total(),{}};
                        if(!upperGuides.empty())for(const auto& web:layout(rim,k).fieldBraces()){
                            std::array<double,2> reach{};
                            for(const Point& p:{web.axis.front(),web.axis.back()}){
                                const double u=std::fmod(arc.nearest(p)-seam+arc.total(),arc.total());
                                reach[u<=row.half?1:0]=std::min(u,arc.total()-u)/row.half;
                            }
                            row.reaches.push_back(reach);
                        }
                        chartRows->push_back(std::move(row));
                    }
                }
                if(anchorShortest)std::cout<<"Extension shortest rail "<<shortestRail<<" mm, "<<count
                    <<" intervals, first "<<firstT*shortestRail<<" mm, remaining "
                    <<(count>1?(1.-firstT)*shortestRail/(count-1):0.)<<" mm, minimum projected "<<minimum<<" mm"<<std::endl;
                else if(supportReturn)std::cout<<"Extension full schedule minimum "<<minimum
                    <<" mm (required "<<floor<<" mm); returning interior guide is division 2"<<std::endl;
                return count;
            }
            misses=probes=chordMisses=chordProbes=0;
            for(size_t k=0;k<deposited.size();++k){
                auto& m=deposited[k];
                if(k>0&&!checkRays&&upperGuides.empty())break;
                std::optional<domain::RayTree> prior;
                if(k>0)prior.emplace(beadSurface(deposited[k-1],true));
                const auto& tree=prior?*prior:*capTree;
                for(size_t j=0;j<m.targets.size();++j){
                    auto& t=m.targets[j];
                    const double depth=6.*floor;
                    double hit=tree.distance(t.p,t.axis,depth);
                    if(!std::isfinite(hit))m.unsupported.push_back(j);
                    else if(k==0||!upperGuides.empty())t.height=hit;
                    if(k==0&&j>0){
                        const auto& prev=m.targets[j-1];
                        int nprobe=std::max(1,int(std::ceil((t.p-prev.p).norm())));
                        const bool chord=t.role.starts_with("extension_brace");
                        for(int q=1;q<=nprobe;++q){
                            bool missing=!std::isfinite(tree.distance(blend(prev.p,t.p,(q-.5)/nprobe),t.axis,depth));
                            ++probes;misses+=missing;if(chord){++chordProbes;chordMisses+=missing;}
                        }
                    }
                }
            }
            if(upperGuides.empty())break;
            Job finalPaths;std::vector<Move> finalMoves;UpperCost score;
            int triggered=0,feasible=0,insertions=0;
            std::vector<std::vector<UpperDeposit>> choices;
            braceRuns::Table schedules(deposited.size());
            for(size_t k=0;k<deposited.size();++k){
                const auto& plane=previousPlanes[k];
                std::optional<domain::RayTree> previous;
                // Insertion updates full heights and support flags. Its roof
                // geometry is identical for every choice in the preceding row.
                if(k)previous.emplace(beadSurface(deposited[k-1],true));
                choices.push_back(upperDeposits(deposited[k],options[k],plane.first,plane.second,
                                                previous?*previous:*capTree,input,triggered,feasible));
                UpperCost bare;bare.add(deposited[k]);
                schedules[k].push_back({0,0,size_t(!choices.back().empty()),bare.error,bare.length});
                for(const auto& v:choices.back()){
                    UpperCost cost;cost.add(v.full);cost.add(v.partial);
                    size_t guide=size_t(v.partial.terminalBrace);
                    schedules[k].push_back({guide,guide,0,cost.error,cost.length});
                }
            }
            const auto selection=braceRuns::choose(schedules);
            if(selection.empty())continue;
            for(size_t k=0;k<deposited.size();++k){
                auto& m=deposited[k];
                if(selection[k]){
                    auto& route=choices[k][selection[k]-1];
                    m=std::move(route.full);auto& partial=route.partial;
                    partial.layer=int(moves.size()+finalMoves.size());score.add(partial);finalPaths.push_back(upperStrokes(partial));finalMoves.push_back(std::move(partial));++insertions;
                }
                m.layer=int(moves.size()+finalMoves.size());score.add(m);finalPaths.push_back(std::move(added[k]));finalMoves.push_back(std::move(m));
            }
            if(std::getenv("ALICE_UPPER_DIAG"))std::cout<<"Upper schedule "<<count<<" pitch "<<ramp<<" full "<<insertions<<" partial; mse "<<score.mse()<<" excess "<<score.excess/score.length<<std::endl;
            if(!bestCount)initialExcess=score.excess/score.length;
            if(score.excess/score.length<=initialExcess+1.e-6&&score.mse()<bestScore-1.e-8){
                bestScore=score.mse();bestCount=count;bestInserted=insertions;bestTriggered=triggered;bestFeasible=feasible;
                bestProbes={misses,probes,chordMisses,chordProbes};
                bestPaths=std::move(finalPaths);bestMoves=std::move(finalMoves);
            }
        }
        if(upperGuides.empty()&&hasSchedule)break;
        if(!upperGuides.empty()&&bestCount&&(count<=lowestCount||count<=2))break;
        if(count<=1)break;
        --count;
    }
    if(!upperGuides.empty()){
        for(auto& p:bestPaths)paths.push_back(std::move(p));
        for(auto& m:bestMoves)moves.push_back(std::move(m));
        std::cout<<"Braced planar top: "<<bestCount<<" full, "<<bestInserted<<" partial; "<<bestTriggered
                 <<" overheight intervals, "<<bestFeasible<<" floor-feasible whole-bay alternatives | first contact uncovered "
                 <<bestProbes[0]<<"/"<<bestProbes[1]<<"; closing chord "<<bestProbes[2]<<"/"<<bestProbes[3]<<std::endl;
        return bestCount;
    }
    std::cout<<"Reference planar top "<<count<<" courses | first contact uncovered "<<misses<<"/"<<probes
             <<" | central chord uncovered "<<chordMisses<<"/"<<chordProbes<<" probes (1 mm max pitch)"<<std::endl;

    for(auto& p:added)paths.push_back(std::move(p));
    for(auto& m:deposited)moves.push_back(std::move(m));
    return count;
}
}
