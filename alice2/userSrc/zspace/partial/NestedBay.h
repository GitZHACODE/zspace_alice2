#pragma once
struct NestedDeposit {
    Move far,near,receiver;
    bool nearFirst=false;
};

// Shoot along the actual TCP axis into the union of the already deposited
// roofs. A near return can be supported by the previous full at the open trim
// of the farther brace, even where the lower partial has no roof.
inline double nestedHit(const Point& p,const Point& axis,double limit,
                        const domain::RayTree& full,const domain::RayTree* lower=nullptr){
    double hit=full.distance(p,axis,limit);
    if(lower)hit=std::min(hit,lower->distance(p,axis,limit));
    return hit;
}

inline double nestedShoulder(const Point& p,const Point& axis,const Point& tangent,double width,
        double floor,double depth,const domain::RayTree& base,const domain::RayTree* lower){
    Point side=axis.cross(tangent);
    double best=std::numeric_limits<double>::infinity();
    if(side.squaredNorm()<=1.e-9)return best;
    side.normalize();
    for(double w:{-.25,.25}){
        const double h=nestedHit(p+w*width*side,axis,depth,base,lower);
        if(h>=floor-1.e-6 && h<2.5*floor)best=std::min(best,h);
    }
    return best;
}

// Fit native deposited paths to the finite bead roofs. Spread a necessary
// normal offset over arclength at a bounded gradient, including the neighbours
// of a triangle crossing. The lateral trace and both seam stations stay fixed.
inline bool fitNestedPass(Move& m,const domain::RayTree& base,const domain::RayTree* intermediate,
        const domain::RayTree& ceiling,double floor,double depth){
    auto& ts=m.targets;
    for(int iteration=0;iteration<4;++iteration){
        std::vector<double> up(ts.size()),down(ts.size()),arc(ts.size());
        auto probe=[&](size_t a,size_t b,double u){
            const Point p=blend(ts[a].p,ts[b].p,u),axis=blend(ts[a].axis,ts[b].axis,u).normalized();
            const double h=nestedHit(p,axis,depth,base,intermediate);
            const double top=ceiling.distance(p,-axis,depth);
            const double margin=.003;
            if(h<floor-1.e-6){
                const double d=floor+margin-h;up[a]=std::max(up[a],d);up[b]=std::max(up[b],d);
            }
            if(top<floor-1.e-6){
                const double d=floor+margin-top;down[a]=std::max(down[a],d);down[b]=std::max(down[b],d);
            }
        };
        for(size_t i=0;i<ts.size();++i){
            probe(i,i,0.);
            if(!i)continue;
            const double ds=(ts[i].p-ts[i-1].p).norm();arc[i]=arc[i-1]+ds;
            int n=std::max(1,int(std::ceil(ds/std::min(1.,.25*ts[i].width))));
            for(int j=0;j<n;++j)probe(i-1,i,(j+.5)/n);
        }
        if(*std::max_element(up.begin(),up.end())==0.&&*std::max_element(down.begin(),down.end())==0.)return true;
        auto spread=[&](std::vector<double>& offset){
            for(size_t j=1;j<offset.size();++j)offset[j]=std::max(offset[j],offset[j-1]-.1*(arc[j]-arc[j-1]));
            for(size_t j=offset.size()-1;j>0;--j)offset[j-1]=std::max(offset[j-1],offset[j]-.1*(arc[j]-arc[j-1]));
        };
        spread(up);spread(down);
        for(size_t i=0;i<ts.size();++i){
            const double shift=up[i]-down[i];
            ts[i].p+=shift*ts[i].axis;ts[i].height+=shift;
        }
    }
    return false;
}

inline bool measureNestedPass(Move& pass,const domain::RayTree& base,const domain::RayTree* lower,
                              double floor,double depth,const char*& reason){
    double unsupportedLength=0.;
    pass.unsupported.clear();
    for(size_t i=0;i<pass.targets.size();++i){
        auto& end=pass.targets[i];
        const double hit=nestedHit(end.p,end.axis,depth,base,lower);
        if(std::isfinite(hit)){
            if(hit<floor-1.e-6){
                if(std::getenv("ALICE_STAGGER_DIAG"))std::cout<<"Thin stagger target "<<i<<" "<<end.role<<" "<<hit<<" mm"<<std::endl;
                reason="target floor";return false;
            }
            end.height=hit;
        }else{
            pass.unsupported.push_back(i);
            const Point chord=pass.targets[std::min(i+1,pass.targets.size()-1)].p-pass.targets[i?i-1:0].p;
            const double shoulder=nestedShoulder(end.p,end.axis,chord,end.width,floor,depth,base,lower);
            if(std::isfinite(shoulder))end.height=shoulder;
            else if(!i||i+1==pass.targets.size()){reason="unsupported seam";return false;}
            else if(end.height<floor-1.e-6){reason="unsupported target below floor";return false;}
        }
        if(!i)continue;
        const auto& start=pass.targets[i-1];
        const double length=(end.p-start.p).norm();
        const size_t taps=std::max(1,int(std::ceil(length/std::min(1.,.25*end.width))));
        for(size_t j=0;j<taps;++j){
            const double u=(j+.5)/taps;
            const double contact=nestedHit(blend(start.p,end.p,u),blend(start.axis,end.axis,u).normalized(),depth,base,lower);
            if(std::isfinite(contact)){
                if(contact<floor-1.e-6){
                    if(std::getenv("ALICE_STAGGER_DIAG"))std::cout<<"Thin stagger edge "<<i<<" "<<end.role<<" "<<contact<<" mm"<<std::endl;
                    reason="edge floor";return false;
                }
                unsupportedLength=0.;
            }else{
                const Point axis=blend(start.axis,end.axis,u).normalized();
                const Point p=blend(start.p,end.p,u),t=end.p-start.p;
                if(std::isfinite(nestedShoulder(p,axis,t,end.width,floor,depth,base,lower))){
                    unsupportedLength=0.;continue;
                }
                unsupportedLength+=length/taps;
                if(unsupportedLength>end.width+1.e-6){
                    if(std::getenv("ALICE_STAGGER_DIAG"))std::cout<<"Open stagger edge "<<i<<" "<<end.role<<" "<<unsupportedLength<<" mm, width "<<end.width<<std::endl;
                    reason="unsupported span";return false;
                }
            }
        }
    }
    return true;
}

inline NestedDeposit placeNestedPair(const Bay& far,const BaySamples& farSamples,
        const Bay& near,const BaySamples& nearSamples,const Move& full,const zTsIO::SlicerUSDInput& input,
        bool nearFirst,const Course* farBearing=nullptr,const Course* nearBearing=nullptr,bool useScheduledHeights=false){
    const double floor=input.Settings.LayerSpacing;
    NestedDeposit result;
    result.nearFirst=nearFirst;
    result.far.role=result.near.role="partial";
    result.far.layer=result.near.layer=full.layer;
    const auto nearRise=[&](const Target& t){return (nearFirst?1.:2.)*t.height/3.;};
    auto extent=depositTerminal(result.near,near,nearSamples,full,input,{},2,2,floor,nearBearing,1.,nearRise);
    const auto farRise=[&](const Target& t){
        double dist2=std::numeric_limits<double>::infinity();
        for(size_t j=1;j<extent.targets.size();++j){
            const Point& a=extent.targets[j-1].p;
            const Point d=extent.targets[j].p-a;
            const double u=std::clamp((t.p-a).dot(d)/std::max(1.e-12,d.squaredNorm()),0.,1.);
            dist2=std::min(dist2,(t.p-a-u*d).squaredNorm());
        }
        double blendWeight=std::clamp((std::sqrt(dist2)-.5*t.width)/(1.5*t.width),0.,1.);
        blendWeight*=blendWeight*(3.-2.*blendWeight);
        const double fraction=(1.+.5*blendWeight)/3.;
        return (nearFirst?1.-fraction:fraction)*t.height;
    };
    auto farExtent=depositTerminal(result.far,far,farSamples,full,input,{},1,2,floor,farBearing,1.,farRise);
    if(useScheduledHeights){
        for(size_t j=0;j<extent.targets.size();++j)
            extent.targets[j].sectionFraction=result.near.targets[j].sectionFraction;
        for(size_t j=0;j<farExtent.targets.size();++j){
            auto& ref=farExtent.targets[j];auto& t=result.far.targets[j];
            ref.sectionFraction=t.sectionFraction;
            t.height=ref.height*(t.sectionFraction-priorCourseFraction(extent,ref.p));
        }
        result.receiver=full;
        for(auto& t:result.receiver.targets)
            t.height*=1.-std::max(priorCourseFraction(extent,t.p),priorCourseFraction(farExtent,t.p));
    }
    return result;
}

// Preserve each drawn reach. Measure height in print order against actual
// deposited roofs, including the bed for the first interval. A centre ray
// miss retains its nominal height and is recorded on that move.
inline NestedDeposit prescribedPair(const Bay& far,const BaySamples& farSamples,
        const Bay& near,const BaySamples& nearSamples,const Move& full,
        const zTsIO::SlicerUSDInput& input,const domain::RayTree* prior){
    if(far.guide==near.guide || far.a<=near.a || far.b>=near.b)
        throw std::runtime_error("The two drawn return braces must enclose nested bays");
    if(full.targets.size()<2 || far.path.empty() || near.path.empty() ||
       far.path.size()!=farSamples.strokes.size() || near.path.size()!=nearSamples.strokes.size())
        throw std::runtime_error("Missing native stroke geometry for the prescribed brace returns");
    NestedDeposit pair=placeNestedPair(far,farSamples,near,nearSamples,full,input,true,nullptr,nullptr,!prior);
    pair.near.braceReachLevel=2;
    pair.far.braceReachLevel=1;
    if(!prior)return pair;
    auto measure=[](Move& pass,std::initializer_list<const domain::RayTree*> roofs){
        pass.unsupported.clear();
        for(size_t i=0;i<pass.targets.size();++i){
            auto& t=pass.targets[i];
            double hit=std::numeric_limits<double>::infinity();
            for(const auto* roof:roofs){
                if(roof->nodes.empty())continue;
                // Project the farthest corner onto the ray so no numerical
                // height limit decides whether a drawn target was supported.
                const auto& box=roof->nodes.front();
                const double depth=(t.p-.5*(box.hi+box.lo)).dot(t.axis)
                    +.5*(box.hi-box.lo).dot(t.axis.cwiseAbs())+.001;
                if(depth>0.)hit=std::min(hit,roof->distance(t.p,t.axis,std::min(depth,hit)));
            }
            if(std::isfinite(hit))t.height=hit;
            else pass.unsupported.push_back(i);
        }
    };
    measure(pair.near,{prior});
    const domain::RayTree nearRoof(beadSurface(pair.near,true));
    measure(pair.far,{&nearRoof,prior});
    const domain::RayTree farRoof(beadSurface(pair.far,true));
    pair.receiver=full;
    measure(pair.receiver,{&farRoof,&nearRoof,prior});
    return pair;
}

inline std::optional<NestedDeposit> staggeredOrder(const Bay& far,const BaySamples& farSamples,
        const Bay& near,const BaySamples& nearSamples,const Move& full,const zTsIO::SlicerUSDInput& input,
        const domain::RayTree& prior,bool nearFirst,
        const Course* farBearing=nullptr,const Course* nearBearing=nullptr){
    if(far.guide==near.guide||far.a<near.a||far.b>near.b||prior.nodes.empty())return std::nullopt;
    const double floor=input.Settings.LayerSpacing,depth=std::max(8.*floor,8.);
    auto rejected=[&](const char* part,const char* reason)->std::optional<NestedDeposit>{
        if(std::getenv("ALICE_STAGGER_DIAG"))std::cout<<"Stagger "<<full.layer<<" guides "<<far.guide<<"/"<<near.guide
            <<(nearFirst?" near-first ":" far-first ")<<part<<" "<<reason<<std::endl;
        return std::nullopt;
    };
    for(const auto* end:{&full.targets.front(),&full.targets.back()}){
        const double gap=prior.distance(end->p,end->axis,depth);
        if(std::isfinite(gap)&&gap<3.*floor-1.e-6)return rejected("seam","below three floors");
    }
    NestedDeposit result;
    try{
        result=placeNestedPair(far,farSamples,near,nearSamples,full,input,nearFirst,farBearing,nearBearing);
    }catch(const std::runtime_error& e){
        return rejected("deposition",e.what());
    }
    const char* reason="";
    const domain::RayTree ceiling(beadSurface(full,true));
    auto& first=nearFirst?result.near:result.far;
    auto& second=nearFirst?result.far:result.near;
    fitNestedPass(first,prior,nullptr,ceiling,floor,depth);
    if(!measureNestedPass(first,prior,nullptr,floor,depth,reason))return rejected("first",reason);
    const domain::RayTree firstRoof(beadSurface(first,true));
    fitNestedPass(second,prior,&firstRoof,ceiling,floor,depth);
    if(!measureNestedPass(second,prior,&firstRoof,floor,depth,reason))return rejected("second",reason);
    const domain::RayTree secondRoof(beadSurface(second,true));
    result.receiver=full;
    result.receiver.unsupported.clear();
    for(size_t j=0;j<result.receiver.targets.size();++j){
        auto& t=result.receiver.targets[j];
        const double newHit=std::min(firstRoof.distance(t.p,t.axis,depth),secondRoof.distance(t.p,t.axis,depth));
        const double oldHit=prior.distance(t.p,t.axis,depth);
        if(std::isfinite(newHit)){
            t.height=std::min(newHit,oldHit);
            if(t.height<floor-1.e-6)return rejected("receiver","target floor");
        }else if(!std::isfinite(oldHit))result.receiver.unsupported.push_back(j);
    }
    return result;
}
