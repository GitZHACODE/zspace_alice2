#pragma once
// A float bead mesh can round a seam endpoint just outside the last triangle.
// Only the two physical end edges of an open bead qualify, never its long sides.
struct SeamEnds {
    std::vector<std::pair<Point,Point>> edges;
    void append(const std::vector<BeadFacet>& f){
        if(f.size()<2)return;
        edges.emplace_back(f.front()[0],f.front()[1]);
        edges.emplace_back(f.back()[1],f.back()[2]);
    }
    bool touches(const Target& t)const{
        constexpr double tolerance=.001; // mm, transverse to the TCP
        for(auto& [a,b]:edges){
            Point v=b-a,w=a-t.p,u=v-v.dot(t.axis)*t.axis;
            double f=std::clamp(-w.dot(u)/std::max(1.e-20,u.squaredNorm()),0.,1.);
            Point delta=w+f*v;double depth=-delta.dot(t.axis);
            if(depth>1.e-6 && depth<=t.height+tolerance &&
               (delta+depth*t.axis).squaredNorm()<=tolerance*tolerance)return true;
        }
        return false;
    }
};
inline bool supported(const Target& t,const domain::RayTree& tree,const SeamEnds& ends){
    return std::isfinite(tree.distance(t.p,t.axis,1.e6))||ends.touches(t);
}
// Find the shortest transverse move that puts an existing bead shoulder
// under a missed TCP. Ignore upside-down contacts and unrelated wall passes.
struct Correction {size_t segment=0;Point shift=Point::Zero();};
Correction shoulder(const Target& t,const Move& path,const std::vector<BeadFacet>& faces){
    Correction best;double limit=.5*t.width;
    for(size_t i=1;i<path.targets.size();++i){
        if(path.targets[i].role!=t.role)continue;
        const auto& a=faces[2*i-2];const auto& b=faces[2*i-1];
        auto scan=[&](const Point& x,const Point& y){
            Point v=y-x,w=x-t.p,u=v-v.dot(t.axis)*t.axis;
            double f=std::clamp(-w.dot(u)/std::max(1.e-20,u.squaredNorm()),0.,1.);
            Point r=w+f*v;double depth=-r.dot(t.axis);
            if(depth<=1.e-6||depth>2*t.height+t.width)return;
            Point shift=-r-depth*t.axis;double dist=shift.norm();
            if(dist<limit){limit=dist;best={i,shift};}
        };
        scan(a[0],b[2]);scan(a[1],a[2]);
    }
    return best;
}
// Refine the accepted paired path with the actual swept bead meshes. Keep
// both inner endpoints and every axis immutable. Reject any lost support,
// new split of a printable gap, or additional height-domain violations.
template<class Fit,class Project>
void refine(const Move& lower,Move& patch,Move& upper,const Move& original,
            double target,double innerStep,double outerStep,Fit fit,Project project){
    const Move initial=patch;
    auto base=beadSurface(lower,true);
    domain::RayTree bed(base);SeamEnds ends;ends.append(base);
    auto exceptions=[&](const Move& m){
        return std::count_if(m.targets.begin(),m.targets.end(),[&](const Target& t){
            return t.height<target-1e-7||t.height>2*target+1e-7;});
    };
    std::vector<size_t> needs;
    for(size_t j=0;j<upper.targets.size();++j)
        if(!supported(upper.targets[j],bed,ends))needs.push_back(j);
    // An intermediate outer bridge sample may have landed in the seam gap.
    // Re-seat only that sample on the previous outer lip, preserving its TCP.
    for(auto& t:patch.targets)if(t.role=="seam_outer"&&!supported(t,bed,ends)){
        Point delta=lower.targets.back().p-(t.p-t.height*t.axis);
        if(delta.norm()<.25*t.width){
            Target q=t;q.p+=delta-t.axis*delta.dot(t.axis);
            q.height=(q.p-lower.targets.back().p).dot(q.axis);
            if(q.height>=target && supported(q,bed,ends))t=q;
        }
    }
    if(!std::equal(patch.targets.begin(),patch.targets.end(),initial.targets.begin(),
                   [](const Target& a,const Target& b){return (a.p-b.p).squaredNorm()<1.e-16;})){
        Move test=original;fit(patch,test);
        bool valid=domain::simpleTrace(patch)&&exceptions(test)<=exceptions(upper);
        for(size_t i=1;i<patch.targets.size();++i){
            auto& t=patch.targets[i];double step=t.role=="outer"||t.role=="seam_outer"?outerStep:innerStep;
            if((t.p-patch.targets[i-1].p).norm()>step+1e-7)valid=false;
        }
        if(valid)upper=std::move(test);else patch=initial;
    }
    if(needs.empty())return;
    for(int iter=0;iter<4;++iter){
        auto faces=beadSurface(patch,true);if(faces.empty())return;
        domain::RayTree top(faces);SeamEnds lips;lips.append(faces);
        std::vector<size_t> missed;std::vector<Correction> corrections;
        for(auto j:needs)if(!supported(upper.targets[j],top,lips)){
            missed.push_back(j);
            auto c=shoulder(upper.targets[j],patch,faces);
            if(c.segment&&c.shift.norm()>1.e-8)corrections.push_back(c);
        }
        if(corrections.empty())break;
        auto n=patch.targets.size();std::vector<double> arc(n);
        for(size_t i=1;i<n;++i)arc[i]=arc[i-1]+(patch.targets[i].p-patch.targets[i-1].p).norm();
        size_t gain=0;Move best,bestUpper;
        // A tight bend on one wall can invalidate a simultaneous move on
        // the other. Also test independent neighbourhoods in that case.
        std::vector<size_t> centres{0};
        for(auto& c:corrections){
            bool nearby=false;
            for(size_t k:centres)if(k&&std::abs(arc[k]-arc[c.segment])<patch.targets[k].width)nearby=true;
            if(!nearby)centres.push_back(c.segment);
        }
        for(size_t centre:centres)for(double scale:{1.2,2.0}){
            std::vector<Point> shift(n,Point::Zero());
            for(auto& c:corrections){
                auto j=c.segment;double width=patch.targets[j].width;
                if(centre&&std::abs(arc[j]-arc[centre])>2*width)continue;
                for(size_t i=1;i+1<n;++i){
                    const auto& t=patch.targets[i];
                    if(t.role!=patch.targets[j].role||t.role=="seam_outer"||t.role=="wall_return")continue;
                    double dist=std::max({0.,arc[j-1]-arc[i],arc[i]-arc[j]});
                    double f=std::max(0.,1.-dist/(2*width));
                    Point v=c.shift-t.axis*c.shift.dot(t.axis);
                    if(v.norm()<1e-9)continue;
                    v*=f*std::min(.4*width,scale*v.norm()+.01*width)/v.norm();
                    if(v.squaredNorm()>shift[i].squaredNorm())shift[i]=v;
                }
            }
            Move trial=patch;
            for(size_t i=1;i+1<n;++i){
                auto& t=trial.targets[i];t.p+=shift[i];
                if(shift[i].squaredNorm()<1e-16)continue;
                if((t.p-initial.targets[i].p).norm()>.5*t.width||!supported(t,bed,ends)){
                    t=patch.targets[i];continue;
                }
                // Match against the originating design edge, even after a shift.
                const double h=project(initial.targets[i],t);
                if(h<target-1e-7||h>std::max(2*target,patch.targets[i].height)+1e-7)t=patch.targets[i];
                else t.height=h;
            }
            bool valid=true;
            for(size_t i=1;i<n;++i){
                auto& t=trial.targets[i];double step=t.role=="outer"||t.role=="seam_outer"?outerStep:innerStep;
                if((t.p-trial.targets[i-1].p).norm()>step+1e-7){valid=false;break;}
            }
            if(!valid||!domain::simpleTrace(trial))continue;
            auto mesh=beadSurface(trial,true);if(mesh.empty())continue;
            domain::RayTree ribbon(mesh);SeamEnds tips;tips.append(mesh);
            size_t recovered=0;
            for(auto j:needs){
                if(supported(upper.targets[j],ribbon,tips)){++recovered;continue;}
                if(std::find(missed.begin(),missed.end(),j)==missed.end()){valid=false;break;}
            }
            if(!valid||recovered<=needs.size()-missed.size()+gain)continue;
            Move receiver=original;fit(trial,receiver);
            if(exceptions(receiver)>exceptions(upper))continue;
            for(size_t j=0;j<receiver.targets.size();++j){
                auto& t=receiver.targets[j];double gap=original.targets[j].height;
                double minimum=gap<=2*target+1e-7?gap:target;
                if(t.height<minimum-1e-7||ribbon.distance(t.p,t.axis,minimum)<minimum-1e-7){valid=false;break;}
            }
            if(valid){gain=recovered+missed.size()-needs.size();best=std::move(trial);bestUpper=std::move(receiver);}
        }
        if(!gain)break;
        patch=std::move(best);upper=std::move(bestUpper);
    }
}
