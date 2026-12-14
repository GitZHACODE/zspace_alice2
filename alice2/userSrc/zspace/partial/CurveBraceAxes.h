#pragma once

// The editor measures both reaches on the lifted outer bead centreline from
// the fixed seam. Walk that same rim before constructing the transverse rib.
inline Rings curveBraceAxes(const Section& sec,const seamCourses::BraceCurveSet& curves,
                           double t,double anchor,double seamOffset,double wallWidth){
    const Line chart=sec.wallLoop(1,.5*wallWidth);
    const RouteMeasure flat(chart);
    const size_t edge=size_t(anchor)%sec.rim.size();
    const double seam=sec.wallStation(1,flat,anchor)+seamOffset;
    const Line lifted=sec.mapped(chart);
    const RouteMeasure rim(lifted);
    auto wrap=[](double d,double length){return std::fmod(std::fmod(d,length)+length,length);};
    const double origin=rim.nearest(sec.lift(flat.sample(wrap(seam,flat.total()))));
    Rings axes;
    for(int level=curves.supportReturn?1:0;level<int(curves.levelCount());++level){
        Line axis;
        for(int side=0;side<2;++side){
            const double reach=.5*rim.total()*curves.fraction(level,side,t);
            const double d=wrap(origin+(side?-reach:reach),rim.total());
            axis.push_back(braceChartPoint(sec,rim.sample(d)));
        }
        // The axis crosses each outer centreline exactly at the drawn point.
        // Extend it to the actual mesh boundary for full and terminal routing.
        const Point delta=axis.back()-axis.front();
        if(delta.norm()<1.e-6)throw std::runtime_error("Coincident drawn brace mouths");
        for(int side=0;side<2;++side){
            const Point ray=(side?delta:-delta).normalized();
            double nearest=std::numeric_limits<double>::infinity();
            for(size_t j=0;j<sec.rim.size();++j){
                const Point p=sec.rim[j],v=sec.rim[(j+1)%sec.rim.size()]-p;
                const double den=Section::cross(ray,v);
                if(std::abs(den)<1.e-10)continue;
                const double dist=Section::cross(p-axis[side],v)/den;
                const double along=Section::cross(p-axis[side],ray)/den;
                if(dist>=-1.e-7 && along>=-1.e-7 && along<=1.+1.e-7)
                    nearest=std::min(nearest,std::max(0.,dist));
            }
            if(!std::isfinite(nearest))throw std::runtime_error("Drawn brace misses the mesh boundary");
            axis[side]+=nearest*ray;
        }
        axes.push_back(std::move(axis));
    }
    return axes;
}

// Locate the untrimmed support axis on the same lifted, seam-registered
// outer wall that is displayed at this row. Offsets and the seam cut may
// vary by course, so projecting a marker from the next layer is insufficient.
inline std::array<double,2> supportReach(const Section& sec,const Line& axis,const Line& displayRim,double width){
    const Line outer=sec.wallLoop(1,.5*width);
    const RouteMeasure rim(displayRim);
    std::array<double,2> reach{NAN,NAN};
    for(size_t j=1;j<axis.size();++j){
        const Point d=axis[j]-axis[j-1];
        for(size_t k=1;k<outer.size();++k){
            const Point e=outer[k]-outer[k-1],r=outer[k-1]-axis[j-1];
            const double den=Section::cross(d,e);
            if(std::abs(den)<1.e-10)continue;
            const double t=Section::cross(r,e)/den,u=Section::cross(r,d)/den;
            if(t< -1.e-8||t>1.+1.e-8||u< -1.e-8||u>1.+1.e-8)continue;
            const double station=rim.nearest(sec.lift(axis[j-1]+std::clamp(t,0.,1.)*d));
            const size_t side=station<=.5*rim.total()?1:0;
            reach[side]=side?station:rim.total()-station;
        }
    }
    return reach;
}

// The native full path detours into each rib from its two mouths. Two axes
// crossing between mouths would deposit an unintended intersection.
inline bool drawnBraceCrosses(const Line& drawn,const Line& other){
    const Point d=drawn.back()-drawn.front();
    for(size_t k=1;k<other.size();++k){
        const Point q=other[k-1]-drawn.front(),v=other[k]-other[k-1];
        const double den=Section::cross(d,v);
        if(std::abs(den)<=1.e-8*d.norm()*v.norm()){
            if(std::abs(Section::cross(q,d))>1.e-6*d.norm())continue;
            const double a=q.dot(d)/d.squaredNorm(),b=(q+v).dot(d)/d.squaredNorm();
            if(std::max(a,b)>=0. && std::min(a,b)<=1.)return true;
            continue;
        }
        const double t=Section::cross(q,v)/den,u=Section::cross(q,d)/den;
        if(t>=0. && t<=1. && u>=0. && u<=1.)return true;
    }
    return false;
}
