struct RouteMeasure {
    const Line& pts;
    std::vector<double> at{0};
    explicit RouteMeasure(const Line& p):pts(p){for(size_t j=1;j<p.size();++j)at.push_back(at.back()+(p[j]-p[j-1]).norm());}
    double total()const{return at.back();}
    Point sample(double s)const{
        if(s<=0)return pts.front();if(s>=total())return pts.back();
        size_t j=std::upper_bound(at.begin(),at.end(),s)-at.begin();
        return blend(pts[j-1],pts[j],(s-at[j-1])/(at[j]-at[j-1]));
    }
    Line sub(double a,double b)const{
        if(!(b>a&&a>=0&&b<=total()+1e-6))throw std::runtime_error("Invalid trim interval "+std::to_string(a)+".."+std::to_string(b)+" on "+std::to_string(total())+" mm route");
        Line out{sample(a)};for(size_t j=1;j+1<pts.size();++j)if(at[j]>a+1e-5&&at[j]<b-1e-5)out.push_back(pts[j]);
        out.push_back(sample(b));return out;
    }
    double nearest(const Point& p)const{
        double best=1e30,s=0;
        for(size_t j=1;j<pts.size();++j){
            Point d=pts[j]-pts[j-1];double f=std::clamp((p-pts[j-1]).dot(d)/std::max(1e-15,d.squaredNorm()),0.,1.);
            double e=(p-pts[j-1]-d*f).squaredNorm();if(e<best){best=e;s=at[j-1]+f*(at[j]-at[j-1]);}
        }return s;
    }
};
Course joinLower(const Course& parts,double seam,double offset,double slot,double braceShift,double overlap,
                 std::vector<double>* fieldTrims=nullptr){
    const auto& inner=parts.front();const auto& outer=parts.back();
    if(fieldTrims)fieldTrims->assign(parts.size()-2,0.);

    RouteMeasure wall(inner.points),rim(outer.points);
    struct Turn{double a,b;Line points;double width;bool supportsTop=false;bool junction=false;};std::vector<Turn> turns;
    for(size_t i=1;i+1<parts.size();++i)for(int side=0;side<2;++side){
        auto axis=parts[i].points;if(side)std::reverse(axis.begin(),axis.end());RouteMeasure brace(axis);
        double w=parts[i].width,mid=wall.nearest(axis.front());
        // The transverse tips of the computed receiving brace meet within one bead width.
        const double opening=parts[i].closeJunctionSlot?.5*w:parts[i].receiving && parts[i].role=="chart_brace"?std::min(slot,.5*w):slot;
        Point attach=wall.sample(mid);
        const bool fixedSlot=parts[i].role=="chart_brace" && (parts[i].receiving || parts[i].drawnLevel);
        const double slotShift=fixedSlot?0.:braceShift*(2*w-overlap);
        double from=brace.nearest(attach),to=(brace.total()-opening)*.5+(side?-1:1)*slotShift;
        // Measure the slot once from the authored start. The marked
        // location is 30% back from the high junction, on the shorter arm.
        // Mirror the station for the returning walk, preserving stagger.
        if(parts[i].role=="chart_brace" && axis.size()>2){
            const double length=brace.total();
            double centre=.70*length+(parts[i].drawnLevel && !parts[i].receiving?0.:braceShift*(2*w-overlap));
            // Keep a short remnant of a bend from becoming an extra TCP.
            // Snap the slot around the bend only when a lip would crowd it.
            double best=std::min(w,.04*length);
            const RouteMeasure authored(parts[i].points);
            for(size_t h=1;h+1<authored.at.size();++h){
                const double d=std::abs(authored.at[h]-centre);
                if(d<best+opening*.5 && d>opening*.5){
                    centre=authored.at[h]+std::copysign(best+opening*.5,centre-authored.at[h]);
                }
            }
            to=(side?length-centre:centre)-opening*.5;
        }
        double opposite=brace.nearest(wall.sample(wall.nearest(axis.back())));
        double room=opposite-from-opening;
        if(room<=1e-4)throw std::runtime_error("Brace slot does not fit between inset walls");
        double run=std::min(w,room*.25);
        to=std::clamp(to,from+run,opposite-opening-run);
        // Each traversal contributes one physical lip station in authored order.
        if(fieldTrims)(*fieldTrims)[i-1]+=.5*(side?1.-to/brace.total():to/brace.total());
        if(parts[i].role=="chart_brace"){
            // Offset the authored polyline in the slice chart. Clip each leg
            // at its actual inner-wall crossing, including at concave corners.
            auto leg=[&](double delta){
                Line offset;
                auto normal=[](Point v)->Point{return Point(-v.y(),v.x(),0).normalized();};
                for(size_t j=0;j<axis.size();++j){
                    Point n0=normal(j?axis[j]-axis[j-1]:axis[1]-axis[0]);
                    Point n1=j+1<axis.size()?normal(axis[j+1]-axis[j]):n0;
                    if(n0.dot(n1)<-.95)throw std::runtime_error("Folded brace guide");
                    offset.push_back(axis[j]+delta*(n0+n1)/(1+n0.dot(n1)));
                }
                auto cross=[](const Point& a,const Point& b){return a.x()*b.y()-a.y()*b.x();};
                bool inside=false;
                if(parts[i].drawnLevel && !parts[i].receiving){
                    const Point& root=offset.front();
                    for(size_t h=1;h<wall.pts.size();++h){
                        const Point& a=wall.pts[h-1];const Point& b=wall.pts[h];
                        if((a.y()>root.y())!=(b.y()>root.y()) &&
                           root.x()<a.x()+(b.x()-a.x())*(root.y()-a.y())/(b.y()-a.y()))inside=!inside;
                    }
                }
                for(size_t j=1;j<offset.size();++j){
                    // At an oblique drawn mouth, a parallel lane may start
                    // already inside the inset wall. Extend its first tangent
                    // backwards to the nearest crossing before trimming.
                    const bool backwards=j==1 && inside;
                    Point a=offset[j-1],v=offset[j]-a;double best=backwards?-1.e100:2.,at=0;
                    for(size_t h=1;h<wall.pts.size();++h){
                        Point r=wall.pts[h-1]-a,e=wall.pts[h]-wall.pts[h-1];
                        double den=cross(v,e);if(std::abs(den)<1.e-10)continue;
                        double t=cross(r,e)/den,f=cross(r,v)/den;
                        if(f< -1.e-7||f>1+1.e-7)continue;
                        if(backwards?(t>0. || t<=best):(t<0. || t>1. || t>=best))continue;
                        best=t;at=wall.at[h-1]+f*(wall.at[h]-wall.at[h-1]);
                    }
                    if(best>1 || best<=-1.e100)continue;
                    Line l{wall.sample(at)};
                    for(size_t h=j;h<axis.size()&&brace.at[h]<to-1.e-6;++h)l.push_back(offset[h]);
                    size_t h=std::upper_bound(brace.at.begin(),brace.at.end(),to)-brace.at.begin();
                    h=std::min(h,axis.size()-1);
                    const double mouth=brace.at[j-1]+best*(brace.at[j]-brace.at[j-1]);
                    if(to<=mouth)throw std::runtime_error("Brace "+std::to_string(i)+" mouth "+std::to_string(side+1)+
                        " reaches the inner wall at "+std::to_string(mouth)+" mm beyond its trim at "+std::to_string(to)+" mm");
                    l.push_back(blend(offset[h-1],offset[h],(to-brace.at[h-1])/(brace.at[h]-brace.at[h-1])));
                    return std::make_pair(at,l);
                }
                throw std::runtime_error("Brace leg misses inner wall");
            };
            auto a=leg(-.5*(w-overlap)),b=leg(.5*(w-overlap));
            if(a.first>b.first)std::swap(a,b);
            a.second.insert(a.second.end(),b.second.rbegin(),b.second.rend());
            turns.push_back({a.first,b.first,std::move(a.second),w,parts[i].receiving,parts[i].drawnLevel==-1});
            continue;
        }

        if(parts[i].receiving && axis.size()==2){
            // Cut the two parallel passes at their intersections with the
            // inner wall. A nearest-endpoint attachment skews a diagonal rib.
            Point n=Point::Zero();
            for(size_t j=1;j<inner.points.size();++j)n+=(inner.points[j-1]-inner.points.front()).cross(inner.points[j]-inner.points.front());
            Point lateral=n.cross(axis.back()-axis.front()).normalized();
            auto crossing=[&](double offset){
                double best=1e100,param=-1.;
                for(size_t j=1;j<wall.pts.size();++j){
                    Point a=wall.pts[j-1],b=wall.pts[j];
                    double x=(a-axis.front()).dot(lateral)-offset,y=(b-axis.front()).dot(lateral)-offset;
                    if(x*y>0||std::abs(x-y)<1.e-10)continue;
                    double f=x/(x-y);Point q=blend(a,b,f);double d=(q-axis.front()).squaredNorm();
                    if(d<best){best=d;param=wall.at[j-1]+f*(wall.at[j]-wall.at[j-1]);}
                }
                if(param<0)throw std::runtime_error("Receiving brace misses inner wall");
                return param;
            };
            const double half=.5*(w-overlap);
            double a=crossing(-half),b=crossing(half);
            Point p=brace.sample(to)-half*lateral,q=brace.sample(to)+half*lateral;
            if(a>b){std::swap(a,b);std::swap(p,q);}
            turns.push_back({a,b,{wall.sample(a),p,q,wall.sample(b)},w});
            continue;
        }
        Line spine=brace.sub(from,to);
        double a=mid-w*.5,b=mid+w*.5;
        Line left{wall.sample(a)},right{wall.sample(b)};
        Point crossWall=right.front()-left.front();
        for(size_t j=1;j<spine.size();++j){
            Point tangent=(spine[j]-spine[j-1]).normalized();
            Point lateral=crossWall-tangent*crossWall.dot(tangent);
            if(lateral.norm()<1e-6)throw std::runtime_error("Degenerate brace turn");
            lateral.normalize();left.push_back(spine[j]-lateral*w*.5);right.push_back(spine[j]+lateral*w*.5);
        }
        // Cut away a wall span that lies inside the returning brace bead.
        // Walk out of the junction until each retained wall leaves the opposing
        // leg footprint. This also works where the wall changes direction at
        // a concave corner and no unique wall tangent exists.
        auto resolve=[&](double at,int sign,Line& leg){
            if(leg.size()<2)return at;
            const Point tip=leg[1],root=leg.front(),v=tip-root;
            const double len=v.norm();if(len<1e-6)return at;
            const Point dir=v/len;
            auto overlaps=[&](double dist){
                Point q=wall.sample(at+sign*dist)-root;
                double along=dir.dot(q);
                return along>0 && along<len && (q-along*dir).norm()<.5*(inner.width+w)-overlap;
            };
            // A wall proceeding away from the leg is a normal butt junction.
            Point tangent=wall.sample(at+sign*.05)-root;
            if(tangent.norm()<1e-8||tangent.normalized().dot(dir)<.8)return at;
            double avail=sign<0?at:wall.total()-at;
            double lo=0,hi=0,step=std::min(w,inner.width)/8.;
            while(hi+step<avail && overlaps(hi+step)){hi+=step;lo=hi;}
            hi=std::min(avail,hi+step);
            if(lo<=0||hi>=avail-.001)return at;
            for(int j=0;j<25;++j){double f=.5*(lo+hi);if(overlaps(f))lo=f;else hi=f;}
            // Join at the wall corner, if present, keeping the offset leg
            // straight to it. The old root would otherwise double back.
            double end=at+sign*hi,corner=end;
            for(size_t j=1;j+1<wall.at.size();++j)if((wall.at[j]-at)*sign>0 && (end-wall.at[j])*sign>=0){
                Point incoming=wall.pts[j]-wall.pts[j-1],out=wall.pts[j+1]-wall.pts[j];
                if(incoming.normalized().dot(out.normalized())<.8){corner=wall.at[j];break;}
            }
            leg.front()=wall.sample(corner);return corner;
        };
        a=resolve(a,-1,left);b=resolve(b,1,right);
        left.insert(left.end(),right.rbegin(),right.rend());turns.push_back({a,b,std::move(left),w});
    }
    std::sort(turns.begin(),turns.end(),[](auto& a,auto& b){return a.a<b.a;});
    // Two guide axes may share a face junction. Give the fallback turn
    // its own bead-width of rim beside the existing support mouth.
    for(size_t j=1;j<turns.size();++j){
        auto& prev=turns[j-1];auto& next=turns[j];
        if(prev.b<next.a || prev.junction==next.junction)continue;
        if(next.junction){
            double shift=prev.b+inner.width-overlap-next.a;
            next.a+=shift;next.b+=shift;
            next.points.front()=wall.sample(next.a);next.points.back()=wall.sample(next.b);
        }else{
            double shift=prev.b-next.a+inner.width-overlap;
            prev.a-=shift;prev.b-=shift;
            prev.points.front()=wall.sample(prev.a);prev.points.back()=wall.sample(prev.b);
        }
    }
    Course path;double cursor=offset+seam*.5;
    for(auto& turn:turns){
        path.push_back({wall.sub(cursor,turn.a),inner.width,"inner"});
        path.push_back({std::move(turn.points),turn.width,"brace",turn.supportsTop});cursor=turn.b;
    }
    // Both perimeters omit the same interval, centered offset mm beyond the reference.
    double stop=offset-seam*.5;
    auto finish=[&](const RouteMeasure& m,double begin){
        Line l=m.sub(begin,m.total());if(stop>1e-6){auto tail=m.sub(0,stop);l.insert(l.end(),tail.begin()+1,tail.end());}
        else if(stop<0)l=m.sub(begin,m.total()+stop);return l;
    };
    path.push_back({finish(wall,cursor),inner.width,"inner"});
    Line exterior=finish(rim,offset+seam*.5);std::reverse(exterior.begin(),exterior.end());
    path.push_back({{path.back().points.back(),exterior.front()},outer.width,"wall_return"});
    path.push_back({std::move(exterior),outer.width,"outer"});return path;
}
void continuousCourses(Job& job,size_t boundary,const Course& contactCourse,double seam,double offset,double slot,double overlap,const Point& anchor,bool braceFollowsWall,double slotOffset,bool authoredBraces=false,bool flipExtensionParity=false){

    const Point reference=job.at(boundary-1).back().points.front();
    // Locate the transported reference on the actual CONTACT ring, not on a free edge.
    const bool hasExtension=boundary<job.size();
    const Course empty;const auto& upper=hasExtension?job[boundary]:empty;size_t edge=0;double fraction=0,best=1e30;
    auto contact=[&](size_t j,size_t end)->Point{
        return contactCourse[j].points[end];
    };
    for(size_t j=0;j<upper.size();++j){Point a=contact(j,0),d=contact(j,1)-a;
        double f=std::clamp((reference-a).dot(d)/d.squaredNorm(),0.,1.);double dist=(reference-a-f*d).norm();
        if(dist<best){best=dist;fraction=f;edge=j;}}
    size_t lowerEdge=0;
    double lowerFraction=0;
    const bool single=job.front().size()==3 && job.front()[1].points.size()==2 &&
        std::count_if(upper.begin(),upper.end(),[](const Stroke& s){return s.role=="extension_brace_width";})==1;
    if(single || authoredBraces){
        // Preserve the seam's edge and fractional position through every
        // section, including when the authored slot lies between vertices.
        const Line& floor=job.front().back().points;
        double nearest=std::numeric_limits<double>::infinity();
        for(size_t j=0;j+1<floor.size();++j){
            Point v=floor[j+1]-floor[j];
            double u=std::clamp((anchor-floor[j]).dot(v)/v.squaredNorm(),0.,1.);
            double dist=(anchor-floor[j]-u*v).squaredNorm();
            if(dist<nearest){nearest=dist;lowerEdge=j;lowerFraction=u;}
        }
        const Line& cap=job[boundary-1].back().points;
        Point mapped=blend(cap[lowerEdge],cap[lowerEdge+1],lowerFraction);
        best=std::numeric_limits<double>::infinity();
        for(size_t j=0;j<upper.size();++j){
            Point a=contact(j,0),v=contact(j,1)-a;
            double u=std::clamp((mapped-a).dot(v)/v.squaredNorm(),0.,1.);
            double dist=(mapped-a-u*v).norm();
            if(dist<best){best=dist;edge=j;fraction=u;}
        }    }
    if(hasExtension&&best>.1)throw std::runtime_error("Reference rail misses the extension");
    for(size_t k=0;k<boundary;++k){
        auto& outer=job[k].back();
        Line rim=outer.points;
        rim.pop_back();
        outer.points=closedFrom(inset(rim,.5*outer.width),0);
        if(single || authoredBraces){
            for(Stroke* track:{&job[k].front(),&outer}){
                Line loop=track->points;loop.pop_back();
                Point center=blend(loop[lowerEdge],loop[(lowerEdge+1)%loop.size()],lowerFraction);
                std::rotate(loop.begin(),loop.begin()+(lowerEdge+1)%loop.size(),loop.end());
                if((center-loop.front()).norm()>.001)loop.insert(loop.begin(),center);
                if((loop.back()-center).norm()>.001)loop.push_back(center);
                track->points=std::move(loop);
            }
        }
        // k=1 is the first deposited course; k=0 is its support geometry.
        double parity=k%2?1.:-1.;
        double walk=offset+parity*slotOffset*seam*.5;
        for(Stroke* track:{&job[k].front(),&outer}){
            RouteMeasure loop(track->points);
            double at=std::fmod(walk,loop.total());
            if(at<0)at+=loop.total();
            if(at>.0001 && loop.total()-at>.0001){
                Line tail=loop.sub(at,loop.total()),head=loop.sub(0,at);
                tail.insert(tail.end(),head.begin()+1,head.end());
                track->points=std::move(tail);
            }
        }
        try { job[k]=joinLower(job[k],seam,0,slot,parity*slotOffset,overlap); } catch(const std::runtime_error& error){ throw std::runtime_error("Main course "+std::to_string(k)+": "+error.what()); }
    }
    for(size_t k=boundary;k<job.size();++k){
        auto spans=job[k];
        const bool hasRib=spans.back().role=="extension_internal";
        Stroke rib;
        if(hasRib){rib=spans.back();spans.pop_back();}
        Line rim;for(auto& span:spans)rim.push_back(span.points.front());
        Point normal=Point::Zero();
        for(size_t i=0;i<rim.size();++i)normal+=(rim[i]-rim.front()).cross(rim[(i+1)%rim.size()]-rim.front());
        normal.normalize();Line inner,outerLoop;
        for(size_t i=0;i<rim.size();++i){
            size_t prev=(i+rim.size()-1)%rim.size();
            Point a=normal.cross(rim[i]-rim[prev]).normalized(),b=normal.cross(rim[(i+1)%rim.size()]-rim[i]).normalized();
            double dot=a.dot(b);
            auto shift=[&](double x,double y)->Point{return x*a+(y-dot*x)*(b-dot*a)/std::max(1e-10,1-dot*dot);};
            auto outerOffset=[&](size_t j){return (!braceFollowsWall && spans[j].role=="extension_brace_width"?-.5:.5)*spans[j].width;};
            auto innerOffset=[&](size_t j){return outerOffset(j)+spans[j].width-overlap;};
            inner.push_back(rim[i]+shift(innerOffset(prev),innerOffset(i)));outerLoop.push_back(rim[i]+shift(outerOffset(prev),outerOffset(i)));
        }
        auto route=[&](const Line& loop,bool inside){
            Course ordered;
            for(size_t j=0;j<=spans.size();++j){
                size_t i=(edge+j)%spans.size();Line segment{loop[i],loop[(i+1)%loop.size()]};
                RouteMeasure m(segment);double center=fraction*m.total()+offset+((bool(k%2)!=flipExtensionParity)?1.:-1.)*slotOffset*seam*.5;
                Line cut=j==0?m.sub(center+seam*.5,m.total()):j==spans.size()?m.sub(0,center-seam*.5):segment;
                ordered.push_back({cut,spans[i].width,spans[i].role+(inside?"_inner":"_outer")});
            }
            return ordered;
        };
        Course ordered=route(inner,true),outer=route(outerLoop,false);
        if(hasRib){
            // Insert the two trimmed brace turns into the inner perimeter while
            // retaining the original wall widths on either side of each turn.
            Line path{ordered.front().points.front()};
            for(const auto& s:ordered)path.push_back(s.points.back());
            RouteMeasure wall(path);
            struct Turn{double start,end;Stroke stroke;};
            std::vector<Turn> turns;
            for(int side=0;side<2;++side){
                Point first=rib.points[side],last=rib.points[1-side];
                Point tangent=(last-first).normalized();
                double mid=wall.nearest(first),start=mid-.5*rib.width,end=mid+.5*rib.width;
                if(start<=0 || end>=wall.total())throw std::runtime_error("Extension brace overlaps seam");
                Point left=wall.sample(start),right=wall.sample(end);
                Point lateral=right-left;lateral-=tangent*tangent.dot(lateral);
                if(lateral.norm()<1e-7)throw std::runtime_error("Degenerate extension brace turn");
                lateral.normalize();
                double advance=((last-first).norm()-slot)*.5+(side?-1:1)*((bool(k%2)!=flipExtensionParity)?1:-1)*slotOffset*(2*rib.width-overlap);
                Point tip=first+advance*tangent;
                turns.push_back({start,end,{{left,tip-.5*rib.width*lateral,tip+.5*rib.width*lateral,right},rib.width,rib.role}});
            }
            std::sort(turns.begin(),turns.end(),[](const Turn& a,const Turn& b){return a.start<b.start;});
            Course joined;
            auto keepWall=[&](double from,double to){
                for(size_t j=0;j<ordered.size();++j){
                    double a=std::max(from,wall.at[j]),b=std::min(to,wall.at[j+1]);
                    if(b>a+1e-8)joined.push_back({{wall.sample(a),wall.sample(b)},ordered[j].width,ordered[j].role});
                }
            };
            double from=0;
            for(const auto& turn:turns){
                if(turn.start<from)throw std::runtime_error("Extension brace turns overlap");
                keepWall(from,turn.start);joined.push_back(turn.stroke);from=turn.end;
            }
            keepWall(from,wall.total());ordered.swap(joined);
        }
        ordered.push_back({{ordered.back().points.back(),outer.back().points.back()},spans[edge].width,"wall_return"});
        for(auto i=outer.rbegin();i!=outer.rend();++i){std::reverse(i->points.begin(),i->points.end());ordered.push_back(*i);}
        job[k]=std::move(ordered);
    }
}
