#pragma once

// Continue only the portion of a body web lying on the planar bearing face.
// Map its two rim stations to corresponding free edges. In support-return mode
// the first axis is the bearing edge, which the double perimeter already prints.
inline std::vector<UpperGuide> drawnUpperGuides(const Rings& axes,const Line& root,const Line& free,bool supportReturn){
    const Plane contact(root),top(free);
    const Point x=(root[1]-root[0]).normalized(), y=contact.normal.cross(x);
    constexpr double capTolerance=.05;
    auto flat=[&](const Point& p)->Eigen::Vector2d{
        Point q=p-root.front();return {q.dot(x),q.dot(y)};
    };
    auto cross=[](const Eigen::Vector2d& a,const Eigen::Vector2d& b){return a.x()*b.y()-a.y()*b.x();};
    auto inside=[&](const Point& p){
        const auto q=flat(p);bool interior=false;
        for(size_t j=0;j<root.size();++j){
            const auto a=flat(root[j]),b=flat(root[(j+1)%root.size()]);
            const Eigen::Vector2d e=b-a;
            const double t=std::clamp((q-a).dot(e)/e.squaredNorm(),0.,1.);
            if((q-a-t*e).norm()<1.e-6)return false;
            if((a.y()>q.y())!=(b.y()>q.y())&&q.x()<a.x()+e.x()*(q.y()-a.y())/e.y())interior=!interior;
        }
        return interior;
    };
    auto onRims=[&](const Point& p){
        const double station=rimParameter(root,p);
        size_t e=size_t(station)%root.size(),next=(e+1)%root.size();
        const double f=station-std::floor(station);
        return std::pair<Point,Point>{blend(root[e],root[next],f),blend(free[e],free[next],f)};
    };
    std::vector<UpperGuide> guides;
    for(size_t axis=supportReturn?1:0;axis<axes.size();++axis){
        std::vector<Line> pieces;
        const auto& line=axes[axis];
        for(size_t j=1;j<line.size();++j){
            const Point& a=line[j-1];const Point& b=line[j];
            if(std::abs((a-contact.center).dot(contact.normal))>capTolerance||
               std::abs((b-contact.center).dot(contact.normal))>capTolerance)continue;
            const Eigen::Vector2d origin=flat(a),direction=flat(b)-origin;
            if(direction.squaredNorm()<1.e-12)continue;
            std::vector<double> cuts{0.,1.};
            for(size_t e=0;e<root.size();++e){
                const auto c=flat(root[e]);const Eigen::Vector2d edge=flat(root[(e+1)%root.size()])-c;
                const double det=cross(direction,edge);
                if(std::abs(det)<1.e-10)continue;
                const double t=cross(c-origin,edge)/det,u=cross(c-origin,direction)/det;
                if(t>0.&&t<1.&&u>=-1.e-8&&u<=1.+1.e-8)cuts.push_back(t);
            }
            std::sort(cuts.begin(),cuts.end());
            for(size_t k=1;k<cuts.size();++k){
                Point p=blend(a,b,cuts[k-1]),q=blend(a,b,cuts[k]);
                if((p-q).norm()<1.e-5||!inside(.5*(p+q)))continue;
                if(pieces.empty()||(pieces.back().back()-p).norm()>capTolerance)pieces.push_back({p});
                pieces.back().push_back(q);
            }
        }
        for(Line& clip:pieces){
            auto start=onRims(clip.front()),end=onRims(clip.back());
            if((start.first-clip.front()).norm()>capTolerance||(end.first-clip.back()).norm()>capTolerance)
                throw std::runtime_error("Drawn upper brace cannot attach both ends to the contact rim");
            if((start.first-end.first).norm()<capTolerance)continue;
            clip.front()=start.first;clip.back()=end.first;
            // Triangle crossings on straight limbs are not designed turns.
            // Native brace trimming uses the true corners when locating a slot.
            Line corners;
            for(const Point& p:clip){
                while(corners.size()>1){
                    const Point& a=corners[corners.size()-2];const Point& b=corners.back();
                    const Point d=p-a;
                    const double t=(b-a).dot(d)/std::max(1.e-18,d.squaredNorm());
                    if(t<0.||t>1.||(a+t*d-b).norm()>1.e-4)break;
                    corners.pop_back();
                }
                corners.push_back(p);
            }
            clip.swap(corners);
            auto fractions=arc(clip);Line upper;
            for(size_t k=0;k<clip.size();++k){
                Point p=clip[k]+blend(start.second-start.first,end.second-end.first,fractions[k]);
                upper.push_back(p+(top.center-p).dot(top.normal)*top.normal);
            }
            upper.front()=start.second;upper.back()=end.second;
            const int bodyGuide=int(axis)+(supportReturn?1:2);
            const int upperReachLevel=supportReturn?1:int(axis+1);
            guides.push_back({bodyGuide,std::move(clip),std::move(upper),upperReachLevel});
        }
    }
    return guides;
}
