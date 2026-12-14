#pragma once
// Fit the first extension bead to deposited material along its existing TCP.
void fitExtensionInterface(Move& m,const Move& last,bool follow=false,double target=0.,double step=1.){
    auto faces=beadSurface(last,true);domain::RayTree tree(faces);
    double radius=0.;Point origin=m.targets.front().p;
    for(auto& v:last.targets)radius=std::max(radius,(v.p-origin).norm()+v.width);
    for(size_t j=0;j<m.targets.size();++j){auto& t=m.targets[j];
        double h=tree.distance(t.p,t.axis,radius+(t.p-origin).norm()+1.);
        if(std::isfinite(h))t.height=h;else m.unsupported.push_back(j);}
    if(!follow||m.targets.size()<3)return;
    // Lower along the existing TCP only. Feather the correction to zero at
    // unsupported spans and seam lips, and retain a full target of clearance.
    Move old=m;std::vector<double> dz;
    for(auto& t:m.targets)dz.push_back(t.role=="wall_return"?0.:std::max(0.,t.height-target));
    dz.front()=dz.back()=0.;for(auto j:m.unsupported)dz[j]=0.;
    auto cap=[&](size_t i,size_t j){dz[i]=std::min(dz[i],dz[j]+.5*(m.targets[i].p-m.targets[j].p).norm());};
    for(size_t j=1;j<dz.size();++j)cap(j,j-1);for(size_t j=dz.size()-1;j;--j)cap(j-1,j);
    for(size_t j=0;j<dz.size();++j){auto& t=m.targets[j];t.p-=dz[j]*t.axis;t.height-=dz[j];}
    std::vector<Target> dense{m.targets.front()};for(size_t j=1;j<m.targets.size();++j){
        auto a=m.targets[j-1],b=m.targets[j];int n=std::max(1,int(std::ceil((a.p-b.p).norm()/step-1.e-7)));
        for(int k=1;k<n;++k){double u=double(k)/n;dense.push_back({blend(a.p,b.p,u),blend(a.axis,b.axis,u).normalized(),(1-u)*a.height+u*b.height,b.width,b.role});}dense.push_back(b);}
    m.targets.swap(dense);m.unsupported.clear();fitExtensionInterface(m,last);

}
// Use homologous inner/outer spans of the independently routed extension.
// Every emitted patch is its own inner-first local path; there is no
// deposition segment linking its entry to the original full-course seam.
std::vector<Move> extensionPartials(const Course& path,const Course& now,const Course& prev,
    const Move& deposited,Move& receiver,double target,double step,bool contact=false,bool braced=false,const std::vector<BeadFacet>* existing=nullptr){
    size_t n=0;while(n<path.size()&&path[n].role.ends_with("_inner"))++n;
    if(n==0||path.size()!=2*n+1||path[n].role!="wall_return")return {};
    struct Pair{Target a,b;};std::vector<Pair> pairs;
    auto make=[&](const Stroke& s,double u){Point p=blend(s.points.front(),s.points.back(),u);
        Point v=layerAdvance(p,now,prev,s.role,false);double h=v.norm();
        return Target{p,v.normalized(),h,s.width,s.role};};
    for(size_t j=0;j<n;++j){auto& a=path[j];auto& b=path[2*n-j];
        if(!b.role.ends_with("_outer")||a.points.size()!=2||b.points.size()!=2)return {};
        double l=std::max((a.points[1]-a.points[0]).norm(),(b.points[1]-b.points[0]).norm());
        int count=std::max(1,int(std::ceil(l/step)));
        for(int i=j?1:0;i<=count;++i){double u=double(i)/count;pairs.push_back({make(a,u),make(b,1-u)});}
    }
    std::vector<Move> passes;auto below=existing?*existing:beadSurface(deposited,true);
    // Validate nominal heights against the preceding extension footprint.
    // A guide can overstate the clearance at a corner or shoulder.
    domain::RayTree originalSupport(below);
    for(auto& v:pairs)for(auto* t:{&v.a,&v.b}){
        double h=originalSupport.distance(t->p,t->axis,2*t->height+target);
        if(!std::isfinite(h)||h<=1e-5)t->height=0.;
        else t->height=(contact||braced)?h:std::min(h,t->height);
    }
    for(int lev=1;!below.empty();++lev){domain::RayTree support(below);std::vector<BeadFacet> next;
        std::vector<Pair> run;double limit=braced?target*2.*lev*(lev+1.)/(2.*lev+1.):target*(lev+1.);
        auto fit=[&](Target& t){double h=support.distance(t.p,t.axis,2*t.height+target);
            if(!std::isfinite(h)||h<=1e-5)return false;t.height=h;return true;};
        auto flush=[&](){
            if(run.size()<2){run.clear();return;}
            double len=0;for(size_t j=1;j<run.size();++j)len+=(run[j].a.p-run[j-1].a.p).norm();
            if(len<run.front().a.width){run.clear();return;}
            // Compare turns at both ends, including the effect of the
            // swept return bead on the next full course. A clearance check
            // at the centre of the turn alone misses shoulder intersections.
            Move best,bestReceiver;std::vector<BeadFacet> bestFaces;double bestCost=1e100;
            for(int dir=0;dir<2;++dir){if(dir)std::reverse(run.begin(),run.end());
                for(size_t end=run.size();end>=2;--end){
                    if((run[end-1].a.p-run.front().a.p).norm()<run.front().a.width)continue;
                    auto a=run[end-1].a,b=run[end-1].b;
                    int cap=std::max(2,int(std::ceil((a.p-b.p).norm()/step)));
                    for(double liftFrac:{0.,.5,1.}){
                        Move pass{{},"extension_partial",0};for(size_t j=0;j<end;++j)pass.targets.push_back(run[j].a);
                        bool ok=true;
                        for(int j=1;j<cap;++j){double u=double(j)/cap;double want=(1-u)*a.height+u*b.height;
                            Target t{blend(a.p,b.p,u),blend(a.axis,b.axis,u).normalized(),want,u<.5?a.width:b.width,"wall_return"};
                            if(!fit(t)){ok=false;break;}t.p+=liftFrac*std::max(0.,want-t.height)*t.axis;
                            if(!fit(t)){ok=false;break;}pass.targets.push_back(t);}
                        if(!ok)continue;
                        for(size_t j=end;j;--j)pass.targets.push_back(run[j-1].b);
                        if(!domain::simpleTrace(pass))continue;
                        if(braced){
                            for(size_t k=1;k<pass.targets.size()&&ok;++k){
                                const auto& u=pass.targets[k-1];const auto& v=pass.targets[k];
                                int count=std::max(1,int(std::ceil((v.p-u.p).norm()/.4)));
                                for(int j=1;j<count&&ok;++j){double f=double(j)/count;Point pos=blend(u.p,v.p,f),axis=blend(u.axis,v.axis,f).normalized();
                                    ok=std::isfinite(support.distance(pos,axis,6*target));
                                }
                            }
                            if(!ok)continue;
                        }
                        auto faces=beadSurface(pass,true);if(faces.empty())continue;
                        Move test=receiver;measureHits(test,domain::RayTree(faces));
                        double gain=0,minHeight=target;
                        for(auto& t:pass.targets)minHeight=std::min(minHeight,t.height);
                        for(size_t j=1;j<test.targets.size();++j){auto& t=test.targets[j];
                            if(t.height<receiver.targets[j].height-1e-5)minHeight=std::min(minHeight,t.height);
                            gain+=(t.p-test.targets[j-1].p).norm()*(std::abs(receiver.targets[j].height-target)-std::abs(t.height-target));}
                        if(gain<=1e-6||minHeight<(braced?.4*target:target)-1e-6||(!braced&&test.targets.front().height<target-1e-6))continue;
                        double baselineLo=target,peak=0.; for(auto& t:receiver.targets)baselineLo=std::min(baselineLo,t.height); for(auto& t:test.targets)peak=std::max(peak,t.height); for(auto& t:pass.targets)peak=std::max(peak,t.height); double cost=peak+intervalRms({test,pass},target)+8.*std::max(0.,std::min(baselineLo,2.*target/3.)-minHeight);
                        if(cost<bestCost){bestCost=cost;best=std::move(pass);bestReceiver=std::move(test);bestFaces=std::move(faces);}
                    }
                }
            }
            run.clear();if(best.targets.empty())return;
            receiver=std::move(bestReceiver);next.insert(next.end(),bestFaces.begin(),bestFaces.end());passes.push_back(std::move(best));
        };
        for(auto v:pairs){if(std::min(v.a.height,v.b.height)<=limit){flush();continue;}
            for(auto* t:{&v.a,&v.b}){double z=lev*t->height/(lev+1.);t->p-=(t->height-z)*t->axis;t->height=z;}
            if(fit(v.a)&&fit(v.b))run.push_back(v);else flush();}
        flush();below=std::move(next);
    }return passes;
}
