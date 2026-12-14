// Match a TCP to the nearest exposed upper facet in its normal plane.
// Return a point just inside that facet; do not tilt the tool toward it.
bool supportFoot(const Target& t,const std::vector<BeadFacet>& faces,const domain::RayTree& tree,double limit,Point& foot){
    double h=tree.distance(t.p,t.axis,limit);
    if(std::isfinite(h)){foot=t.p-h*t.axis;return true;}
    double best=t.width*t.width;
    for(const auto& f:faces){
        if(((t.p-f[0]).norm()>limit+2*t.width+(f[1]-f[0]).norm()+(f[2]-f[0]).norm()))continue;
        for(int j=0;j<3;++j){
            Point a=f[j],b=f[(j+1)%3],u=b-a,d=t.p-a;
            u-=t.axis*t.axis.dot(u);d-=t.axis*t.axis.dot(d);
            double k=std::clamp(d.dot(u)/std::max(1e-15,u.squaredNorm()),0.,1.);
            Point p=blend(a,b,k);Point c=(f[0]+f[1]+f[2])/3.;
            double n=(c-p).norm();if(n>1e-6)p+=std::min(.20,.25/n)*(c-p);
            double depth=(t.p-p).dot(t.axis);
            if(depth<=1.e-4||depth>limit)continue;
            double dist=(t.p-p-depth*t.axis).squaredNorm();
            if(dist<best){best=dist;foot=p;}
        }
    }
    return best<t.width*t.width;
}
Target betweenTargets(const Target& a,const Target& b,double u){
    return {blend(a.p,b.p,u),blend(a.axis,b.axis,u).normalized(),(1-u)*a.height+u*b.height,u<=0?a.width:b.width,u<=0?a.role:b.role};
}
Move denseTrace(const Move& m,double step){
    Move out=m;out.targets={m.targets.front()};out.unsupported.clear();
    for(size_t i=1;i<m.targets.size();++i){
        const auto& a=m.targets[i-1];const auto& b=m.targets[i];int n=std::max(1,int(std::ceil((b.p-a.p).norm()/step)));
        for(int j=1;j<n;++j)out.targets.push_back(betweenTargets(a,b,double(j)/n));out.targets.push_back(b);
    }return out;
}
using Faces=std::vector<BeadFacet>;
void appendSurface(Faces& all,const Move& m){auto f=beadSurface(m,true);all.insert(all.end(),f.begin(),f.end());}
std::vector<Move> receivingPatches(Move& ext,const Move& last,const Faces& earlier,double target,double step){
    Faces support=beadSurface(last,true);std::vector<Move> patches;
    auto dense=denseTrace(ext,std::min(step*.05,target/24.));double limit=target*6;
    auto& v=dense.targets;const size_t n=v.size();
    // Re-evaluate the union after each deposit. The patch bottom must hit
    // printed material, and its top must receive new points on the fixed route.
    bool retryCorners=false;
    for(int round=0;round<20;++round){
        Faces backing=support;backing.insert(backing.end(),earlier.begin(),earlier.end());domain::RayTree base(backing);
        domain::RayTree tree(support);std::vector<char> missing(n);size_t misses=0;
        for(size_t i=0;i<n;++i){missing[i]=tree.distance(v[i].p,v[i].axis,limit)>2*target+.001;misses+=missing[i];}
        if(!misses)break;
        bool progress=false;
        for(size_t i=0;i<n;){if(!missing[i]||tree.distance(v[i].p,v[i].axis,limit)<=2*target+.001){++i;continue;}
            size_t lo=i;while(i<n&&missing[i]&&tree.distance(v[i].p,v[i].axis,limit)>2*target+.001)++i;size_t hi=i-1;
            size_t a=lo,b=hi;double pre=0,post=0;
            while(a&&pre<v[lo].width){pre+=(v[a].p-v[a-1].p).norm();--a;}
            while(b+1<n&&post<v[hi].width){post+=(v[b].p-v[b+1].p).norm();++b;}
            Move pass{{},"extension_contact_partial",0};
            for(size_t k=a;k<=b;++k){
                auto t=v[k];Point foot;
                if(!supportFoot(t,backing,base,limit,foot)){pass.targets.clear();break;}
                double depth=(t.p-foot).dot(t.axis);
                // Stay inside a directly supported footprint. Keep enough
                // space above the short landing for the fixed receiving TCP.
                t.p=foot+t.axis*(depth/std::max(2.,std::round(depth/target)));
                double h=base.distance(t.p,t.axis,limit);if(!std::isfinite(h)||h<=1e-5){pass.targets.clear();break;}
                t.height=h;if(pass.targets.empty()||(t.p-pass.targets.back().p).norm()>1e-4)pass.targets.push_back(t);
            }
            // Score only material that actually receives the previously missed
            // rays or splits an excessive clearance. Validate the underside
            // against already deposited material before accepting the pass.
            auto assess=[&](Move& trial){
                if(trial.targets.size()<2)return 0.;
                for(const auto& t:denseTrace(trial,.8).targets){
                    double h=base.distance(t.p,t.axis,limit);
                    if(!std::isfinite(h)||h<.65*target||h>2*target)return 0.;
                }
                auto fs=beadSurface(trial,true);domain::RayTree added(fs);double gain=0.;
                for(size_t k=lo;k<=hi;++k){
                    double old=tree.distance(v[k].p,v[k].axis,limit),h=added.distance(v[k].p,v[k].axis,limit);
                    if(std::isfinite(h)&&h<old-.05&&h>.05)gain+=std::min(limit,old)-h;
                }
                if(gain<=0.)return 0.;
                Point boxlo=trial.targets.front().p,boxhi=boxlo;double w=0;
                for(const auto& u:trial.targets){boxlo=boxlo.cwiseMin(u.p);boxhi=boxhi.cwiseMax(u.p);w=std::max(w,u.width);}
                boxlo.array()-=w;boxhi.array()+=w;
                for(const auto& u:v){
                    double reserve=(retryCorners?.10:.25)*target;Point q=u.p-u.axis*reserve;
                    if((u.p.cwiseMin(q).array()>boxhi.array()).any()||(u.p.cwiseMax(q).array()<boxlo.array()).any())continue;
                    double h=added.distance(u.p,u.axis,reserve);
                    if(std::isfinite(h)&&h+.001<tree.distance(u.p,u.axis,limit))return 0.;
                }
                double loss=0.;for(const auto& u:trial.targets)loss+=std::abs(u.height-target)/target;
                return gain/(1.+.4*loss/trial.targets.size());
            };
            while(pass.targets.size()>2 && pass.targets.front().height<.25*target)pass.targets.erase(pass.targets.begin());
            while(pass.targets.size()>2 && pass.targets.back().height<.25*target)pass.targets.pop_back();
            double gain=assess(pass);
            if(!gain){
                // At a corner a path parallel to the receiver can cross a
                // break in the backing. Build a short landing along the
                // available bead instead. Sample the entire landing, including
                // both ends. Its width is the unchanged receiver bead width.
                Move best;
                for(size_t seed: {lo,(lo+hi)/2,hi}){
                    const auto& t=v[seed];Point foot;if(!supportFoot(t,backing,base,limit,foot))continue;
                    Point x=t.axis.unitOrthogonal(),y=t.axis.cross(x);Point delta=t.p-foot;
                    Point side=delta-t.axis*t.axis.dot(delta);if(side.norm()>1e-6){x=side.normalized();y=t.axis.cross(x);}
                    double depth=delta.dot(t.axis);double rise=depth/std::max(2.,std::round(depth/target));
                    for(double inset:{0.,.15,.30})for(int j=0;j<12;++j){
                        double phi=std::acos(-1.)*j/12.;Point dir=x*std::cos(phi)+y*std::sin(phi);
                        for(double span:{1.,.75,.5})for(double off:{0.,-.4,.4}){
                            Move trial{{},"extension_contact_partial",0};Point mid=foot+rise*t.axis-inset*t.width*x+off*t.width*dir;
                            for(int n=-6;n<=6;++n){Target u=t;u.p=mid+(n/12.)*span*t.width*dir;
                                u.height=base.distance(u.p,u.axis,limit);
                                if(!std::isfinite(u.height)||u.height<.05||u.height>2.*target){trial.targets.clear();break;}
                                trial.targets.push_back(u);}
                            if(trial.targets.empty())continue;
                            double low=limit;for(auto& u:trial.targets)low=std::min(low,u.height);
                            for(double mix:{0.,1.}){
                                auto fit=trial;
                                for(auto& u:fit.targets){
                                    double lift=mix*(target-u.height)+(1.-mix)*std::max(0.,.75*target-low);
                                    u.p+=lift*u.axis;u.height=base.distance(u.p,u.axis,limit);
                                }
                                double score=assess(fit);if(score>gain){gain=score;best=std::move(fit);}
                            }
                        }
                    }
                }
                pass=std::move(best);
            }
            if(!gain)continue;auto top=beadSurface(pass,true);
            patches.push_back(std::move(pass));support.insert(support.end(),top.begin(),top.end());progress=true;
            tree=domain::RayTree(support);backing.insert(backing.end(),top.begin(),top.end());base=domain::RayTree(backing);
        }
        if(!progress){if(retryCorners)break;retryCorners=true;}
    }
    domain::RayTree tree(support);ext.unsupported.clear();
    for(size_t i=0;i<ext.targets.size();++i){auto& t=ext.targets[i];double h=tree.distance(t.p,t.axis,limit);
        if(std::isfinite(h))t.height=h;else ext.unsupported.push_back(i);}
    int left=0;for(auto& t:v)left+=!std::isfinite(tree.distance(t.p,t.axis,limit));
    std::cout<<"Braced interface patches "<<patches.size()<<" unsupported "<<ext.unsupported.size()<<" dense "<<left<<"/"<<n<<std::endl;
    return patches;
}
// Use a clearance envelope sampled along every segment. Looking from above
// also detects a TCP inside a previously printed bead. Spread required lifts
// onto neighbouring targets, with zero displacement at both seam endpoints.
void balanceReceiver(Move& m,const Faces& material,double target,bool first,double remaining){
    domain::RayTree floor(material);
    size_t n=m.targets.size();std::vector<double> z(n,-target),cap(n,2.5*target),s(n);
    for(size_t i=1;i<n;++i){
        auto& a=m.targets[i-1];auto& b=m.targets[i];
        double len=(b.p-a.p).norm();s[i]=s[i-1]+len;
        int steps=std::max(1,int(std::ceil(len/(target*.05))));
        for(int k=0;k<=steps;++k){
            Target t=betweenTargets(a,b,double(k)/steps);
            double h=floor.distance(t.p+3*target*t.axis,t.axis,9*target)-3*target;
            if(!std::isfinite(h))continue;
            double lift=std::max(-.6*target,target-h);
            double top=1.85*target-h;cap[i-1]=std::min(cap[i-1],top);cap[i]=std::min(cap[i],top);
            z[i-1]=std::max(z[i-1],lift);z[i]=std::max(z[i],lift);
        }
    }
    for(size_t i=1;i<n;++i)z[i]=std::max(z[i],z[i-1]-.70*(s[i]-s[i-1]));
    for(size_t i=n-1;i;--i)z[i-1]=std::max(z[i-1],z[i]-.70*(s[i]-s[i-1]));
    for(size_t i=0;i<n;++i){
        double shift=z[i];
        // A ray crossing the edge of a supporting bead can change backing
        // abruptly. Share that interval error across its two ends instead of
        // lifting the whole span to suit its shallowest sample.
        if(shift>cap[i])shift-=std::min(.35*target,.55*(shift-cap[i]));
        double ramp=.55*std::min(s[i],s.back()-s[i]);
        double dz=std::clamp(shift,-std::min(.6*target,ramp),std::min(ramp,1.65*target*remaining));
        m.targets[i].p+=dz*m.targets[i].axis;
        double h=floor.distance(m.targets[i].p,m.targets[i].axis,6*target);
        if(std::isfinite(h))m.targets[i].height=h;
    }
}
// Where balancing leaves an over-height run, split its measured clearance
// along the existing receiver axes. Keep a landing only when its underside
// is supported and its footprint improves the receiver without grazing a
// neighbouring pass. Do not bridge across a gap in the backing.
std::vector<Move> splitTallContacts(const Move& m,Faces& material,double target){
    Move probes=denseTrace(m,.1*target);auto& v=probes.targets;std::vector<Move> accepted;
    domain::RayTree base(material);const double limit=6.*target;size_t i=0;
    auto height=[&](const Target& t){return base.distance(t.p,t.axis,limit);};
    while(i<v.size()){
        double h=height(v[i]);if(!std::isfinite(h)||h<=2.*target){++i;continue;}
        size_t lo=i,hi=i;
        while(lo>0){double z=height(v[lo-1]);if(!std::isfinite(z)||z<1.75*target)break;--lo;}
        while(hi+1<v.size()){double z=height(v[hi+1]);if(!std::isfinite(z)||z<1.75*target)break;++hi;}
        i=hi+1;Move pass{{},"extension_contact_partial",0};double len=0;
        for(size_t j=lo;j<=hi;++j){Target u=v[j];double d=height(u);
            if(!std::isfinite(d)){pass.targets.clear();break;}
            u.p-=.5*d*u.axis;u.height=base.distance(u.p,u.axis,limit);
            if(!std::isfinite(u.height)||u.height<.75*target||u.height>2.*target){pass.targets.clear();break;}
            if(!pass.targets.empty())len+=(u.p-pass.targets.back().p).norm();
            pass.targets.push_back(u);
        }
        if(pass.targets.size()<2||len<.5*pass.targets[0].width)continue;
        bool ok=true;for(const auto& u:denseTrace(pass,.05*target).targets){
            double d=height(u);if(!std::isfinite(d)||d<.75*target||d>2*target){ok=false;break;}
        }if(!ok)continue;
        auto top=beadSurface(pass,true);domain::RayTree added(top);double gain=0;
        for(const auto& u:v){double d=added.distance(u.p,u.axis,limit);
            if(!std::isfinite(d))continue;double old=height(u);
            if(d>=old)continue;
            if(d<.7*target){ok=false;break;}gain+=std::abs(old-target)-std::abs(d-target);
        }
        if(ok&&gain>0){accepted.push_back(std::move(pass));material.insert(material.end(),top.begin(),top.end());base=domain::RayTree(material);}
    }
    return accepted;
}
// The internal brace splits the inner wall into several pieces. Match each
// remaining wall span to its parallel outside span, keeping brace openings.
std::vector<Move> bracedWallPartials(const Course& path,const Course& now,const Course& prev,const Move& prior,Move& receiver,double target,double step,const Faces& initial){
    std::vector<Move> all;Faces deposited=initial;
    for(const auto& a:path){if(!a.role.ends_with("_inner")||a.points.size()!=2)continue;
        Point dir=a.points[1]-a.points[0];if(dir.norm()<a.width)continue;dir.normalize();
        double best=1e100;Stroke outer;
        for(const auto& b:path){
            if(!b.role.ends_with("_outer")||b.points.size()!=2)continue;
            Point v=b.points[1]-b.points[0];double len=v.norm();if(len<1e-6||dir.dot(v/len)>-.95)continue;
            auto mapped=[&](Point p)->Point{return b.points[0]+v*std::clamp((p-b.points[0]).dot(v)/(len*len),0.,1.);};
            Point x=mapped(a.points[0]),y=mapped(a.points[1]);
            if((x-y).norm()<a.width)continue;double d=std::max((x-a.points[0]).norm(),(y-a.points[1]).norm());
            if(d<best&&d<2.5*a.width){best=d;outer={{y,x},b.width,b.role};}
        }
        if(outer.points.empty())continue;
        Course pair{a,{{a.points.back(),outer.points.front()},a.width,"wall_return"},outer};
        auto ms=extensionPartials(pair,now,prev,prior,receiver,target,step,false,true,&deposited);
        for(auto& m:ms)appendSurface(deposited,m);
        all.insert(all.end(),ms.begin(),ms.end());
    }return all;
}
// At nonplanar mitres two real supporting bead footprints may leave a
// narrow slit between already-supported TCP samples. Search a small, smooth
// detour between the fixed ends of that segment. The seam and all original
// poses stay pinned. Reject any change that adds misses or reverses travel.
void seatBetweenTargets(Move& m,const Faces& material,double target){
    domain::RayTree tree(material);std::vector<Target> routed{m.targets.front()};double maxShift=0;
    for(size_t i=1;i<m.targets.size();++i){const auto& a=m.targets[i-1];const auto& b=m.targets[i];
        int n=std::max(1,int(std::ceil((a.p-b.p).norm()/.075)));
        std::vector<Target> ref;int missing=0;
        for(int j=0;j<=n;++j){auto t=betweenTargets(a,b,double(j)/n);ref.push_back(t);
            missing+=!std::isfinite(tree.distance(t.p,t.axis,6*target));}
        if(missing&&n>1){Point x=b.axis.unitOrthogonal(),y=b.axis.cross(x);std::vector<Target> best;
            for(double scale:{.0125,.025,.05,.075,.10,.15}){
                for(int k=0;k<16;++k){auto test=ref;int bad=0;double phi=k*std::acos(-1.)/8.;
                    Point d=x*std::cos(phi)+y*std::sin(phi);
                    for(int j=1;j<n;++j){auto& t=test[j];double u=double(j)/n;
                        t.p+=scale*b.width*std::sin(std::acos(-1.)*u)*(d-t.axis*d.dot(t.axis));
                        double h=tree.distance(t.p,t.axis,6*target);
                        bool clear=std::isfinite(h)&&h>.05; if(clear){ for(Point e:std::array<Point,4>{x,-x,y,-y})clear &= std::isfinite(tree.distance(t.p+.12*std::sin(std::acos(-1.)*u)*e,t.axis,6*target)); } if(!clear||(t.p-test[j-1].p).dot(b.p-a.p)<=0){++bad;break;}
                    }
                    if(!bad){best.swap(test);maxShift=std::max(maxShift,scale*b.width);break;}
                }
                if(!best.empty())break;
            }
            if(!best.empty())routed.insert(routed.end(),best.begin()+1,best.end()-1);
        }
        routed.push_back(b);
    }
    m.targets.swap(routed);std::cout<<"Between-target seating maximum lateral bound "<<maxShift<<" mm"<<std::endl;
}
void fitContactProfile(Move& m,const Faces& faces,double target){
    domain::RayTree tree(faces);const double maxDepth=6*target;
    auto fitted=[&](Target t){double h=tree.distance(t.p,t.axis,maxDepth);if(std::isfinite(h))t.height=h;return t;};
    std::vector<Target> pts{fitted(m.targets.front())};
    auto split=[&](auto&& self,const Target& a,const Target& b,int depth)->void{
        double len=(b.p-a.p).norm();
        if(len>0.05&&depth<12){
            bool cut=len>target/3.;
            for(double f:{.25,.5,.75}){auto mid=betweenTargets(a,b,f);auto z=fitted(mid);cut|=std::abs(z.height-mid.height)>.15;}
            if(cut){auto u=fitted(betweenTargets(a,b,.5));self(self,a,u,depth+1);self(self,u,b,depth+1);return;}
        }
        pts.push_back(b);
    };
    for(size_t i=1;i<m.targets.size();++i){Target a=pts.back(),b=fitted(m.targets[i]);split(split,a,b,0);}
    m.targets.swap(pts);m.unsupported.clear();
    for(size_t i=0;i<m.targets.size();++i)if(!std::isfinite(tree.distance(m.targets[i].p,m.targets[i].axis,maxDepth)))m.unsupported.push_back(i);
}
// A missing forward ray can also mean the nozzle is already below the
// support top. Probe from above, and reserve space for the following course.
bool clearInterfaceCrown(Move& m,const Move& main,const Move& next,double target){
    auto fs=beadSurface(main,true);domain::RayTree surface(fs);domain::RayTree ceiling(beadSurface(next,true));
    const size_t n=m.targets.size();std::vector<double> dz(n),cap(n);
    for(size_t i=0;i<n;++i){
        const auto& t=m.targets[i];double room=ceiling.distance(t.p,-t.axis,3*target);
        cap[i]=std::isfinite(room)?std::min(.65*target,.45*room):.25*target;
    }
    for(size_t i=1;i<n;++i){auto a=m.targets[i-1],b=m.targets[i];int count=std::max(1,int(std::ceil((a.p-b.p).norm())));
        for(int j=0;j<=count;++j){auto u=betweenTargets(a,b,double(j)/count);
            double h=surface.distance(u.p+target*u.axis,u.axis,5*target)-target;
            if(!std::isfinite(h))continue;
            double need=std::max(0.,.5*target-h);dz[i-1]=std::max(dz[i-1],need);dz[i]=std::max(dz[i],need);}
    }
    auto spread=[&](size_t i,size_t j){dz[i]=std::max(dz[i],dz[j]-.35*(m.targets[i].p-m.targets[j].p).norm());};
    for(size_t i=1;i<n;++i)spread(i,i-1);for(size_t i=n-1;i;--i)spread(i-1,i);
    dz.front()=dz.back()=0;double maximum=0;for(size_t i=0;i<n;++i){double z=std::min(dz[i],cap[i]);maximum=std::max(maximum,z);
        m.targets[i].p+=z*m.targets[i].axis;}
    std::cout<<"Interface axial crown correction "<<maximum<<" mm"<<std::endl;return maximum>1e-8;
}
void bracedExtension(Job& job,std::vector<Move>& moves,const Job& guides,size_t boundary,const Course& contact,double target,double step,bool partials){
    auto it=std::find_if(moves.begin(),moves.end(),[](const Move& m){return m.role=="extension";});
    if(it==moves.end()||it==moves.begin())return;
    size_t first=it-moves.begin();Job raw(job.begin(),job.begin()+first+1);std::vector<Move> result(moves.begin(),it);Move prior=result.back();
    for(size_t i=first;i<moves.size();++i){auto m=moves[i];std::vector<Move> added;
        Faces material=beadSurface(prior,true);
        if(i==first){
            if(i+1<moves.size())clearInterfaceCrown(m,prior,moves[i+1],target);
            Faces earlier;int full=0;
            for(size_t j=first-1;j>0&&full<3;){--j;appendSurface(earlier,moves[j]);full+=(moves[j].role=="lower");}
            added=receivingPatches(m,prior,earlier,target,step);
            for(auto& p:added)appendSurface(material,p);
        }
        if(i==first+1){domain::RayTree below(material);for(auto& u:m.targets){double h=below.distance(u.p,u.axis,6*target);if(std::isfinite(h))u.height=h;}}
        if(partials){
            auto extra=bracedWallPartials(job[i+1],guides.at(boundary+i-first),i==first?contact:guides.at(boundary+i-first-1),prior,m,target,step,material);
            for(auto& e:extra)appendSurface(material,e);
            added.insert(added.end(),extra.begin(),extra.end());
        }
        if(i+1<moves.size()){
            if(i==first)m=denseTrace(m,step/4.);balanceReceiver(m,material,target,i==first,double(moves.size()-1-i)/std::max<size_t>(1,moves.size()-1-first));
        }
        if(i==first){auto late=splitTallContacts(m,material,target);
            added.insert(added.end(),late.begin(),late.end());seatBetweenTargets(m,material,target);fitContactProfile(m,material,target);}
        else {
            // The final cap is fixed. Report its actual clearance after all
            // preceding changes, and identify samples without a direct hit.
            domain::RayTree below(material);m.unsupported.clear();
            for(size_t k=0;k<m.targets.size();++k){auto& u=m.targets[k];
                double h=below.distance(u.p,u.axis,6*target);
                if(std::isfinite(h))u.height=h;else m.unsupported.push_back(k);}
        }
        for(auto& p:added){p.axialProfile=true;p.layer=int(result.size());raw.push_back(sampledCourse(p));result.push_back(std::move(p));}
        m.axialProfile=true;prior=m;m.layer=int(result.size());raw.push_back(sampledCourse(m));result.push_back(std::move(m));
    }job.swap(raw);moves.swap(result);
}
