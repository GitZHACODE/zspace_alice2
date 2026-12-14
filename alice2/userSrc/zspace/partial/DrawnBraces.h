#pragma once
// A drawn frontier selects whole brace turns by the station of their
// attachment. The original full-course slot separates the opposing turns.
inline double braceStation(const Course& lower,size_t arm,const RouteMeasure& rim){
    for(const auto& s:lower)if(s.role=="brace"&&arm--==0)
        return rim.nearest(.5*(s.points.front()+s.points.back()));
    throw std::runtime_error("Missing brace attachment");
}
inline void routeJunctions(Job& job,std::vector<Move>& moves,const Job& routed,const std::vector<Move>& originals,
                          double step,double minimum,seamCourses::WallFrontierPreview* view){
    size_t k=0,turns=0,selected=0;
    if(view)view->braceStations.assign(view->chartRims.size(),{});
    for(size_t i=0;i<moves.size();++i){
        if(moves[i].role!="lower")continue;
        ++k;
        const RouteMeasure rim(view?view->chartRims.at(k-1):routed.at(k-1).back().points);
        auto& full=moves[i];
        auto arms=braceHalves::tracks(full);
        const bool drawn=view&&view->drawing.complete();
        const double row=drawn?seamCourses::FrontierDrawing::row(k,view->chartRims.size()):0.;
        struct Cut {double begin,end;std::vector<Target> path;};
        std::vector<Cut> cuts;
        for(size_t arm=0;arm<arms.size();++arm){
            // The bed has no printed brace. Project the first receiver's
            // attachment onto its bed rim for the first eligible half wall.
            double u=braceStation(routed.at(k==1?1:k-1),arm,rim);
            int side=u<=rim.total()*.5?1:0;
            double distance=side?u:rim.total()-u;
            if(view)view->braceStations[k-1].push_back(side?distance:-distance);
            if(drawn&&distance>view->drawing.reach(side,row)+1.e-7)continue;
            if(!i||moves[i-1].role!="partial")continue;
            auto& patch=moves[i-1];
            auto& pts=patch.targets;
            const auto& track=arms[arm];
            // Project the two mouths onto the corresponding inner wall walk.
            // The first arm runs outwards from the seam, the second returns.
            size_t left=0,right=pts.size()-1;
            while(left+1<pts.size()&&pts[left+1].role=="inner")++left;
            while(right>0&&pts[right].role=="inner")--right;
            if(left==0||right>=pts.size()-1)throw std::runtime_error("Missing inner return");
            auto foot=[](const Target& t)->Point{return t.p-t.height*t.axis;};
            auto armSide=[&](size_t j){return rim.nearest(foot(pts[j]))<=.5*rim.total()?1:0;};
            const bool first=armSide(left)==side;
            size_t a=first?0:right,b=first?left:pts.size()-1;
            // The terminal inner-wall sample before the return sets the
            // extent of this half wall. Measure on the same rim as the mouth.
            const double station=rim.nearest(foot(pts[first?b:a]));
            const double reach=side?station:rim.total()-station;
            if(!drawn&&distance>reach+1.e-7)continue;
            ++selected;
            Line line;for(size_t j=a;j<=b;++j)line.push_back(pts[j].p);
            RouteMeasure walk(line);
            auto index=[&](const Point& p){
                double x=walk.nearest(p);
                auto it=std::lower_bound(walk.at.begin()+1,walk.at.end(),x);
                size_t j=std::min(size_t(it-walk.at.begin()),line.size()-1);
                return double(a+j-1)+(x-walk.at[j-1])/std::max(1.e-12,walk.at[j]-walk.at[j-1]);
            };
            // Recover the original gap before wall receiver adjustment.

            std::vector<Target> turn;
            Target entry=full.targets[track.first];
            const auto& ref=originals.at(k-1).targets;
            double best=1.e100;
            for(size_t h=1;h<ref.size()&&ref[h].role=="inner";++h){
                Point v=ref[h].p-ref[h-1].p,r=entry.p-ref[h-1].p;
                double f=std::clamp(r.dot(v)/std::max(1.e-16,v.squaredNorm()),0.,1.);
                double d=(r-f*v).squaredNorm();
                if(d<best){best=d;entry.height=.5*((1-f)*ref[h-1].height+f*ref[h].height);}
            }
            // Keep the nominal full-wall floor in automatic mode.
            auto split=[&](double gap){return drawn?.5*gap:std::max(.5*gap,std::min(gap,minimum));};
            const double gap=2*entry.height;
            entry.height=split(gap);
            entry.p-=entry.axis*entry.height;
            full.targets[track.first].height=entry.height;
            entry.height=gap-entry.height;
            turn.push_back(entry);
            for(size_t j=track.first+1;j<=track.last;++j){
                auto& t=full.targets[j];double original=t.height;t.height=split(original);
                Target half=t;half.p-=half.height*half.axis;half.height=original-t.height;half.role="brace_partial";
                turn.push_back(half);
            }
            double x=index(turn.front().p),y=index(turn.back().p);
            bool reverse=x>y;
            if(std::abs(x-y)<1.e-6)
                reverse=(turn.back().p-turn.front().p).dot(line.back()-line.front())<0;
            if(reverse){std::reverse(turn.begin(),turn.end());std::swap(x,y);}
            turn.front().role="inner";turn.front().width=entry.width;
            for(size_t j=1;j<turn.size();++j){turn[j].role="brace_partial";turn[j].width=full.targets[track.last].width;}
            cuts.push_back({x,y,std::move(turn)});++turns;
        }
        if(cuts.empty())continue;
        auto& patch=moves[i-1];auto& pts=patch.targets;
        std::sort(cuts.begin(),cuts.end(),[](const Cut& a,const Cut& b){return a.begin<b.begin;});
        std::vector<Target> out;size_t cursor=0;
        auto append=[&](const Target& p){
            if(!p.p.allFinite()||!p.axis.allFinite()||!std::isfinite(p.height)||p.height<=0)
                throw std::runtime_error("Invalid junction brace target");
            if(!out.empty()&&(out.back().p-p.p).norm()<1.e-6)return;
            if(!out.empty()&&(p.role=="inner"||p.role=="brace_partial")){
                const Target a=out.back();
                int n=std::max(1,int(std::ceil((p.p-a.p).norm()/step)));
                for(int j=1;j<n;++j){
                    double u=double(j)/n;
                    out.push_back({blend(a.p,p.p,u),blend(a.axis,p.axis,u).normalized(),
                                   (1-u)*a.height+u*p.height,p.width,p.role});
                }
            }
            out.push_back(p);
        };
        for(const auto& c:cuts){
            while(cursor<pts.size()&&double(cursor)<c.begin-1.e-6)append(pts[cursor++]);
            for(const auto& t:c.path)append(t);
            while(cursor<pts.size()&&double(cursor)<=c.end+1.e-6)++cursor;
        }
        while(cursor<pts.size())append(pts[cursor++]);
        // A projected mouth can land just behind the preceding sample.
        // Remove only short local foldbacks touching the detour. Preserve
        // the two long sides and the separate returns at the slot.
        auto cross=[](const Point& u,const Point& v){return u.x()*v.y()-u.y()*v.x();};
        for(size_t i=0;i+3<out.size();){
            bool trimmed=false;
            for(size_t j=i+2;j<=i+4&&j+1<out.size();++j){
                if(out[i+1].role!="brace_partial"&&out[j+1].role!="brace_partial")continue;
                Point a=out[i+1].p-out[i].p,b=out[j+1].p-out[j].p,c=out[j].p-out[i].p;
                double det=cross(a,b);if(std::abs(det)<1.e-10)continue;
                double u=cross(c,b)/det,v=cross(c,a)/det;
                if(u<=0||u>=1||v<=0||v>=1||(c+v*b-u*a).norm()>.5)continue;
                double loop=(1-u)*a.norm()+v*b.norm();
                for(size_t h=i+1;h<j;++h)loop+=(out[h+1].p-out[h].p).norm();
                if(loop>out[i+1].width)continue;
                // Keep the mouth endpoint, discarding the redundant sample(s).
                if(out[i+1].role=="brace_partial")
                    out.erase(out.begin()+i+2,out.begin()+j+1);
                else out.erase(out.begin()+i+1,out.begin()+j);
                trimmed=true;break;
            }
            if(trimmed){if(i)--i;}else ++i;
        }
        pts.swap(out);patch.axialProfile=true;
        job.at(i)=seamCourses::sampledCourse(patch);
    }
    std::cout<<"Junction brace turns "<<turns<<" of "<<selected<<std::endl;
}
