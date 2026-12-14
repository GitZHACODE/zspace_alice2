#pragma once
namespace domain {
struct CourseState {
    Move m;std::vector<BeadFacet> top;RayTree tree;WallLoss loss;double length=0;bool valid=false;
    CourseState()=default;
    CourseState(Move move,double target):m(std::move(move)),top(beadSurface(m,true)),tree(top){
        valid=!top.empty();double lo=1e100,hi=0;
        for(size_t j=1;j<m.targets.size();++j){
            auto& s=m.targets[j];length+=(s.p-m.targets[j-1].p).norm();int t=s.role=="outer"?1:s.role=="inner"?0:-1;if(t<0)continue;
            double w=(s.p-m.targets[j-1].p).norm(),e=std::abs(s.height-target);
            loss.mean[t]+=w*e;loss.mass[t]+=w;loss.peak=std::max(loss.peak,e);lo=std::min(lo,s.height);hi=std::max(hi,s.height);
        }
        loss.range=hi-lo;valid=valid&&loss.mass[0]>0&&loss.mass[1]>0;
    }
};
double coverage(const CourseState& cur,const CourseState& prior){
    if(!cur.valid||!prior.valid)return -1;double length=0,covered=0;
    for(size_t j=1;j<cur.m.targets.size();++j){
        auto& a=cur.m.targets[j-1];auto& b=cur.m.targets[j];double w=(b.p-a.p).norm();double limit=a.height+b.height;
        Point axis=(a.axis+b.axis).normalized();auto& f=cur.top[2*j-2];auto& g=cur.top[2*j-1];
        Point left=(f[0]+g[2])*.5,right=(f[1]+f[2])*.5;
        for(Point p:{left,blend(left,right,.5),right}){
            Point q=p-axis*(limit+.001);bool ok=prior.tree.hit(0,p,axis,p.cwiseMin(q)-Point::Constant(.001),p.cwiseMax(q)+Point::Constant(.001),limit);
            if(ok)covered+=w;length+=w;
        }
    }return covered/std::max(1e-12,length);
}
// Pick a sequence of original and proposed sections. Each support test sees
// three section choices because the preceding bead's TCP depends on its own
// predecessor. An unchanged sequence is always available.
bool stitch(Job& outG,Job& outP,std::vector<Move>& outM,const Job& g,const Job& path,const std::vector<Move>& base,
            const Job& proposal,const Job& paths,size_t n,double target,double wall,double inner,
            const std::vector<CourseState>& reference,const std::vector<double>& baseCover,double medianRange){
    using Ptr=std::shared_ptr<CourseState>;
    using Choices=std::array<Ptr,4>;std::vector<Choices> layers(n);
    auto sectionAt=[&](size_t k,int bit)->const Course&{return bit?proposal[k]:g[k];};
    struct Edge {bool ok=false;double h=0,support=0,range=0;};
    std::vector<std::array<Edge,8>> edges(n);double refMass=0,refHits=0,refPeak=0,refRange=0,minCover=1,avgLength=0;
    for(size_t k=1;k<n;++k){refPeak=std::max(refPeak,reference[k].loss.peak);refRange=std::max(refRange,reference[k].loss.range);
        if(k>1){refMass+=reference[k].length;refHits+=reference[k].length*baseCover[k];minCover=std::min(minCover,baseCover[k]);}}
    if(refMass<=0)return false;
    const double minMean=refHits/refMass;avgLength=refMass/(n-2);
    for(size_t k=1;k<n;++k){
        auto& states=layers[k];
        for(int b=0;b<4;++b){int prev=b>>1,cur=b&1;
            if((k<=2&&prev)||(k==1&&cur)||(k>=n-2&&cur))continue;
            if(b && !ordered(sectionAt(k-1,prev),sectionAt(k,cur),g[k-1],g[k]))continue;
            const CourseState* st=&reference[k];
            if(b){
                auto m=sampled(cur?paths[k]:path[k],sectionAt(k,cur),sectionAt(k-1,prev),wall,inner);
                states[b]=std::make_shared<CourseState>(std::move(m),target);st=states[b].get();
            }
            if(!st->valid)continue;auto& loss=st->loss;auto& old=reference[k].loss;
            if(b && (loss.peak>refPeak+1e-6 ||loss.range>refRange+1e-6))continue;
            for(int a=0;a<4;++a){
                if((a&1)!=prev)continue;
                double delta=0;
                if(k>=2&&(a||b)){
                    const auto* below=a?layers[k-1][a].get():&reference[k-1];if(!below)continue;
                    double c=coverage(*st,*below);if(c+1e-7<minCover)continue;
                    delta=(st->length*(c-minMean)-reference[k].length*(baseCover[k]-minMean))/avgLength;
                }
                edges[k][a*2+cur]={true,loss.cost()-old.cost(),delta,loss.range};
            }
        }
        if(k>1)layers[k-1]={};
    }
    // Search both with and without a per-layer median-range guard. Retain only
    // complete schedules meeting the baseline aggregate support and median.
    std::vector<int> bits;double best=0;
    for(bool guard:{true,false})for(double lambda:{0.,target,4*target,16*target,64*target,256*target}){
        std::array<double,4> cost{0,1e100,1e100,1e100};std::vector<std::array<int,4>> parents(n);
        for(size_t k=1;k<n;++k){std::array<double,4> next;next.fill(1e100);
            for(int a=0;a<4;++a)if(cost[a]<1e99)for(int cur=0;cur<2;++cur){
                auto& e=edges[k][2*a+cur];int b=(a&1)*2+cur;
                if(!e.ok || (guard&&e.range>std::max(reference[k].loss.range,medianRange)+1e-6))continue;
                double v=cost[a]+e.h-lambda*e.support;
                if(v<next[b]-1e-9){next[b]=v;parents[k][b]=a;}
            }cost=next;
        }
        if(cost[0]>=1e99)continue;std::vector<int> choice(n);std::vector<double> r;double h=0,support=0;int b=0;
        for(size_t k=n-1;k>0;--k){int a=parents[k][b];choice[k]=b&1;auto& e=edges[k][2*a+choice[k]];
            support+=e.support;h+=e.h;r.push_back(e.range);b=a;}
        std::sort(r.begin(),r.end());double median=.5*(r[(r.size()-1)/2]+r[r.size()/2]);
        if(support>=-1e-8 && median<=medianRange+1e-6 && h<best-1e-6){bits=std::move(choice);best=h;}
    }
    if(bits.empty())return false;
    outG=g;outP=path;outM=base;
    for(size_t k=1;k<n;++k){if(bits[k]){outG[k]=proposal[k];outP[k]=paths[k];}
        if(bits[k]||bits[k-1]){outM[k-1]=sampled(outP[k],outG[k],outG[k-1],wall,inner);outM[k-1].layer=int(k-1);}
    }
    return true;
}
template<class Router>
int optimizeComplete(Job& g,Job& routes,std::vector<Move>& moves,size_t n,double target,double wall,double inner,double insetWidth,Router route){
    if(n<6 || g.front().size()<3)return 0;
    auto baseline=observed(moves,n,target),quality=baseline;
    std::vector<CourseState> reference(1);std::vector<double> cover(n),ranges;
    for(size_t k=1;k<n;++k){reference.emplace_back(moves[k-1],target);if(!reference.back().valid)return 0;
        if(k>1)cover[k]=coverage(reference[k],reference[k-1]);ranges.push_back(reference[k].loss.range);}
    std::sort(ranges.begin(),ranges.end());double median=(ranges[(ranges.size()-1)/2]+ranges[ranges.size()/2])*.5;
    Job bestG,bestP;std::vector<Move> bestM;int selected=0;
    for(int method=1;method<=5;++method){
        try{
            Job candidate=method>=3?equalize(g,n,insetWidth,std::ldexp(1.,3-method)):redistribute(g,n,target,wall,insetWidth,method==2);
            Job paths=candidate;route(paths);Job trialG,trialP;std::vector<Move> trialM;
            if(!stitch(trialG,trialP,trialM,g,routes,moves,candidate,paths,n,target,wall,inner,reference,cover,median))continue;
            auto loss=observed(trialM,n,target);if(!better(loss,baseline)||loss.cost()>=quality.cost()-1e-6)continue;
            quality=loss;selected=method;bestG=std::move(trialG);bestP=std::move(trialP);bestM=std::move(trialM);
        }catch(const std::runtime_error& e){std::cout<<"Rejected spacing trial: "<<e.what()<<std::endl;}
    }
    std::cout<<"Registered spacing: selected="<<selected<<", wall MAE "<<baseline.mean[0]/baseline.mass[0]<<"/"<<baseline.mean[1]/baseline.mass[1]
             <<" -> "<<quality.mean[0]/quality.mass[0]<<"/"<<quality.mean[1]/quality.mass[1]<<", max spread "<<baseline.range<<" -> "<<quality.range<<std::endl;
    if(selected){g=std::move(bestG);routes=std::move(bestP);moves=std::move(bestM);}return selected;
}
}
