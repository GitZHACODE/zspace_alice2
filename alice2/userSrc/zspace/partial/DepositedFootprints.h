#pragma once

struct BeadFootprintSupport {
    std::vector<BeadFacet> facets;
    domain::RayTree tree;
    std::vector<std::array<Point,2>> ends;

    explicit BeadFootprintSupport(const std::vector<BeadFacet>& bed):facets(bed),tree(facets){
        if(facets.empty())throw std::runtime_error("Missing bottom support triangles");
    }
    explicit BeadFootprintSupport(const Move& move,const std::vector<BeadFacet>* bed=nullptr,bool checkRays=true) {
        if(!checkRays)return;
        facets=move.role=="bed"&&bed?*bed:beadSurface(move,true);
        tree=domain::RayTree(facets);
        if(move.role=="bed"){
            if(!bed||bed->empty())throw std::runtime_error("Missing bottom support");
            return;
        }
        if (facets.empty() || (move.targets.front().p-move.targets.back().p).norm()<1e-5) return;
        const auto& first=facets.front();
        const auto& last=facets.back();
        if (move.targets.front().role=="inner") ends.push_back({first[0],first[1]});
        if (move.targets.back().role=="outer" || move.targets.back().role=="inner")
            ends.push_back({last[1],last[2]});
    }

    double distance(const Point& p, const Point& axis, double depth, bool* usedSeam=nullptr,
                    double projectedHeight=std::numeric_limits<double>::infinity()) const {
        if (usedSeam) *usedSeam=false;
        const double strict=tree.distance(p,axis,depth);
        if (std::isfinite(strict)) return strict;
        constexpr double transverse=0.001; // mm, only at the two deposited top end edges
        double nearest=std::numeric_limits<double>::infinity();
        for (const auto& e:ends) {
            const Point a=e[0]-p, edge=e[1]-e[0];
            const Point offset=a-axis*a.dot(axis), span=edge-axis*edge.dot(axis);
            if (span.squaredNorm()<1e-16) continue;
            const double fraction=std::clamp(-offset.dot(span)/span.squaredNorm(),0.,1.);
            if ((offset+fraction*span).squaredNorm()>transverse*transverse) continue;
            const double h=-(a+fraction*edge).dot(axis);
            if (h>1e-6 && h<=std::min(depth,projectedHeight+transverse)) nearest=std::min(nearest,h);
        }
        if (usedSeam && std::isfinite(nearest)) *usedSeam=true;
        return nearest;
    }
};

struct FootprintAudit {
    size_t tried=0, centerBlocked=0, receiverBlocked=0, seamProbes=0;
    size_t footprintSamples=0, uncovered=0;
};

struct CrossSectionProbe {
    Point edgeA, edgeB, axis;
    double depth;
};

std::vector<CrossSectionProbe> beadCrossSectionProbes(const Move& m, double step) {
    const auto roof=beadSurface(m,true);
    if (roof.empty()) return {};
    std::vector<CrossSectionProbe> probes;
    for (size_t i=1;i<m.targets.size();++i) {
        const auto& prev=m.targets[i-1];
        const auto& next=m.targets[i];
        const auto& a=roof[2*(i-1)];
        const auto& b=roof[2*(i-1)+1];
        const int count=std::max(2,int(std::ceil((next.p-prev.p).norm()/step)));
        for (int j=(i==1?0:1);j<=count;++j) {
            const double t=double(j)/count;
            const Point axis=blend(prev.axis,next.axis,t);
            if (axis.squaredNorm()<1e-12) continue;
            probes.push_back({blend(a[0],b[2],t),blend(a[1],a[2],t),axis.normalized(),
                              (1-t)*prev.height+t*next.height});
        }
    }
    return probes;
}

struct LateralSupport {
    size_t probes=0, uncovered=0, seam=0;
    bool allCentres=true;
};

LateralSupport lateralSupport(const Move& partial, const BeadFootprintSupport& below,
                              double target, double step) {
    const auto samples=beadCrossSectionProbes(partial,step);
    LateralSupport stats;
    stats.allCentres=!samples.empty();
    for (const auto& sample:samples) {
        // Coverage is along the cross section spanning the actual 4 mm
        // swept bead. A projected wall gap is not a footprint hit.
        for (double t:{0.,.25,.5,.75,1.}) {
            const Point p=blend(sample.edgeA,sample.edgeB,t);
            bool seam=false;
            const double h=below.distance(p,sample.axis,std::max(3*target,2*sample.depth),&seam,sample.depth);
            ++stats.probes;
            stats.seam+=seam;
            if (std::isfinite(h)) continue;
            ++stats.uncovered;
            if (t==.5) stats.allCentres=false;
        }
    }
    return stats;
}

// A changed receiver rides on the inserted strip. Every lateral point that
// could reach a lower bead at its old depth must reach a deposited bead at
// the planned shorter depth. Preserve the receiver's previous support at
// untouched intervals. No area-wide dilation is applied.
double receiverExposure(const Move& original, const Move& candidate,
        const BeadFootprintSupport& previous, const BeadFootprintSupport& inserted) {
    constexpr double depthTolerance=.001;
    const auto roof=beadSurface(candidate,true);
    if (roof.empty()) return 1.0;
    size_t measured=0, uncovered=0;
    for (size_t i=1;i<candidate.targets.size();++i) {
        const auto& a=candidate.targets[i-1];
        const auto& b=candidate.targets[i];
        const double h0=original.targets[i-1].height, h1=original.targets[i].height;
        if (a.height>=h0-1e-7 && b.height>=h1-1e-7) continue;
        const auto& f=roof[2*(i-1)];
        const auto& g=roof[2*(i-1)+1];
        for (double u:{0.,.5,1.}) {
            const double oldDepth=(1-u)*h0+u*h1;
            const double newDepth=(1-u)*a.height+u*b.height;
            if (newDepth>=oldDepth-1e-7) continue;
            const Point axis=blend(a.axis,b.axis,u);
            if (axis.squaredNorm()<1e-12) return 1.0;
            for (double across:{0.,.25,.5,.75,1.}) {
                const Point p=blend(blend(f[0],g[2],u),blend(f[1],f[2],u),across);
                const auto cast=[&](const BeadFootprintSupport& support,double limit){
                    return support.distance(p,axis.normalized(),limit,nullptr,newDepth);
                };
                if (cast(previous,oldDepth+depthTolerance)>oldDepth+depthTolerance) continue;
                ++measured;
                if (std::min(cast(previous,newDepth+depthTolerance),cast(inserted,newDepth+depthTolerance))
                    >newDepth+depthTolerance) ++uncovered;
            }
        }
    }
    return double(uncovered)/std::max(size_t(1),measured);
}
