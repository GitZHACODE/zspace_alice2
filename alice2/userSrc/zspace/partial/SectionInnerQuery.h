#pragma once

// Distances to the deposited inner contour identify which physical face a
// point belongs to at a brace mouth. A slotted web contributes two longitudinal
// faces and two transverse lips. An untrimmed terminal contributes its two lanes.
struct InnerGuide {int id;Line axis;};
struct InnerTrace {
    Line points;
    int guide=0;       // -1 means a slotted body detour with its guide to match.
    bool terminal=false;
    int wallOverride=0;
    bool outer=false;
};
inline int innerBraceOwner(int id,int face){return -(4*(id-1)+1+face);}
inline std::vector<InnerTrace> innerTraces(const Move& m,int closingOwner=0){
    std::vector<InnerTrace> out;
    std::string last;
    for(size_t j=1;j<m.targets.size();++j){
        const auto& role=m.targets[j].role;
        int guide=0,wall=0;bool terminal=false;
        const bool outer=role=="outer"||role=="seam_outer"||role=="extension_wall_width_outer"||role=="extension_brace_width_outer";
        if(outer||role=="inner"||role=="seam_inner"||role=="extension_wall_width_inner"){}
        else if(role=="extension_brace_width_inner")wall=closingOwner;
        else if(role=="brace"||role=="brace_partial")guide=-1;
        else if(role.starts_with("top_guide_"))guide=std::stoi(role.substr(10));
        else{last.clear();continue;}
        if(guide!=0)for(int lane:{0,2})
            if(int(j)>m.terminalRanges[lane] && int(j)<=m.terminalRanges[lane+1]){
                guide=m.terminalBrace;terminal=true;
            }
        if(guide>0 && role.find("_terminal_")!=std::string::npos)terminal=true;
        if(last!=role||out.empty()||out.back().guide!=guide||out.back().terminal!=terminal){
            out.push_back({{m.targets[j-1].p},guide,terminal,wall,outer});
        }
        out.back().points.push_back(m.targets[j].p);
        last=role;
    }
    return out;
}

class SectionInnerQuery {
    struct Span {Point a,d;double inv;int owner;};
    std::vector<Span> contour,walls,outerContour;
    PathBounds innerBounds,outerBounds;
    static Span span(const Point& a,const Point& b,int owner){
        Point d=b-a;return {a,d,1./std::max(1.e-20,d.squaredNorm()),owner};
    }
    static double distance2(const Span& e,const Point& p){
        Point r=p-e.a;double t=std::clamp(r.dot(e.d)*e.inv,0.,1.);
        return (r-t*e.d).squaredNorm();
    }
    static constexpr int wallFace=std::numeric_limits<int>::max();
    static int nearest(const std::vector<Span>& spans,const Point& p,double* distance=nullptr,const PathBounds* bounds=nullptr){
        int id=0;double best=std::numeric_limits<double>::infinity();
        auto check=[&](size_t i){
            const auto& s=spans[i];
            const double d=distance2(s,p);
            if(d<best || (d==best && s.owner<id)){best=d;id=s.owner;}
        };
        if(bounds)bounds->scan(spans.size(),p,best,check);
        else for(size_t i=0;i<spans.size();++i)check(i);
        if(distance)*distance=best;
        return id;
    }
    static double cross(const Point& a,const Point& b){return a.x()*b.y()-a.y()*b.x();}
    struct GuideFoot {double station,side,dist2;Point tangent;};
    static GuideFoot foot(const RouteMeasure& guide,const Point& p){
        GuideFoot answer{0,0,std::numeric_limits<double>::infinity(),Point::Zero()};
        for(size_t i=1;i<guide.pts.size();++i){
            const Point a=guide.pts[i-1],dir=guide.pts[i]-a;
            const double l=guide.at[i]-guide.at[i-1];
            if(l<1.e-8)continue;
            double t=std::clamp((p-a).dot(dir)/(l*l),0.,1.);
            Point delta=p-a-t*dir;
            if(delta.squaredNorm()<answer.dist2){
                Point unit=dir/l;answer={guide.at[i-1]+t*l,cross(unit,delta),delta.squaredNorm(),unit};
            }
        }
        return answer;
    }
public:
    SectionInnerQuery(const Line& rim,const zIntArray& tags,const std::vector<InnerGuide>& axes,
                      const std::vector<InnerTrace>& traces){
        for(size_t i=0;i<rim.size();++i)walls.push_back(span(rim[i],rim[(i+1)%rim.size()],tags.at(i)));
        std::vector<RouteMeasure> guides;for(const auto& a:axes)guides.emplace_back(a.axis);
        for(const auto& t:traces){
            const Line& p=t.points;
            if(p.size()<2)continue;
            if(t.outer){
                for(size_t i=1;i<p.size();++i)outerContour.push_back(span(p[i-1],p[i],0));
                continue;
            }
            if(!t.guide){
                for(size_t i=1;i<p.size();++i)contour.push_back(span(p[i-1],p[i],t.wallOverride?t.wallOverride:wallFace));
                continue;
            }
            size_t g=guides.size();double best=std::numeric_limits<double>::infinity();
            for(size_t j=0;j<guides.size();++j){
                if(t.guide>0 && axes[j].id!=t.guide)continue;
                double cost=0.;
                for(size_t i=1;i<p.size();++i)cost+=(p[i]-p[i-1]).norm()*foot(guides[j],(p[i]+p[i-1])*.5).dist2;
                if(cost<best){best=cost;g=j;}
            }
            if(g==guides.size())throw std::runtime_error("Deposited inner brace has no matching physical guide");
            const auto& axis=guides[g];const int id=axes[g].id;
            RouteMeasure route(p);
            if(route.total()<1.e-7)continue;
            if(t.terminal){
                double side=0.;
                for(size_t i=1;i<p.size();++i)side+=(route.at[i]-route.at[i-1])*foot(axis,(p[i]+p[i-1])*.5).side;
                const int owner=innerBraceOwner(id,side<0.?0:1);
                for(size_t i=1;i<p.size();++i)contour.push_back(span(p[i-1],p[i],owner));
                continue;
            }
            // The lip joins the opposite lanes across the guide. Locate its
            // crossing and recover the full transverse span when an original
            // mapping triangle or a sampling station subdivided that face.
            size_t cap=1;double crossing=std::numeric_limits<double>::infinity();
            for(size_t i=1;i<p.size();++i){
                const double a=foot(axis,p[i-1]).side,b=foot(axis,p[i]).side;
                if((a<0.)==(b<0.) || std::abs(b-a)<1.e-8)continue;
                const double at=route.at[i-1]+(route.at[i]-route.at[i-1])*std::clamp(-a/(b-a),0.,1.);
                const double d=std::abs(at-.5*route.total());
                if(d<crossing){crossing=d;cap=i;}
            }
            if(!std::isfinite(crossing)){
                auto it=std::upper_bound(route.at.begin(),route.at.end(),.5*route.total());
                cap=std::min(p.size()-1,size_t(it-route.at.begin()));
            }
            // Partition the three printed faces by the direction of the
            // guide's longitudinal and transverse coordinates at the lip.
            const auto tip=foot(axis,(p[cap]+p[cap-1])*.5);
            auto transverse=[&](size_t i){
                const Point edge=p[i]-p[i-1];
                return std::abs(cross(tip.tangent,edge))>std::abs(tip.tangent.dot(edge));
            };
            size_t first=cap,last=cap;
            while(first>1 && transverse(first-1))--first;
            while(last+1<p.size() && transverse(last+1))++last;
            const int side=foot(axis,route.sample(.5*route.at[first-1])).side<0.?0:1;
            const int lip=foot(axis,p.front()).station<tip.station?2:3;
            for(size_t i=1;i<p.size();++i){
                const int face=i<first?side:(i>last?1-side:lip);
                contour.push_back(span(p[i-1],p[i],innerBraceOwner(id,face)));
            }
        }
        auto prepare=[](PathBounds& bounds,const std::vector<Span>& spans){
            bounds.build(spans.size(),[&](size_t i){
                const auto& s=spans[i];return std::pair<Point,Point>{s.a,s.a+s.d};
            });
        };
        prepare(innerBounds,contour);prepare(outerBounds,outerContour);
    }
    int sectionOwner(const Point& uv,const SectionFaceQuery& outer)const{
        double innerDistance,outerDistance;
        const int id=nearest(contour,uv,&innerDistance,&innerBounds);
        nearest(outerContour,uv,&outerDistance,&outerBounds);
        if(outerDistance<innerDistance)return outer.label(uv);
        return id==wallFace?nearest(walls,uv):id;
    }
    int label(const Point& uv)const{
        const int owner=nearest(contour,uv,nullptr,&innerBounds);
        return owner==wallFace?nearest(walls,uv):owner;
    }
};
