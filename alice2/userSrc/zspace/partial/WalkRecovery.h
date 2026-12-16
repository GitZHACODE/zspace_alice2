#pragma once
// Recheck a short depression as a transaction spanning two full intervals.
// The intervening wall can borrow height from the interval above. Neither
// the opening nor the top of the part is a degree of freedom.
void recoverWalks(const std::vector<seamCourses::WalkDip>& dips,Job& job,std::vector<Move>& moves,
                  const std::vector<Move>& full,const std::vector<Walls>& walls,const Job& guides,
                  const Move& bed,const std::vector<BeadFacet>& floor,double target,double innerStep,double outerStep,seamCourses::WallFrontierPreview& preview,bool checkRays){
    std::vector<size_t> index{0};
    for(size_t i=0;i<moves.size();++i)if(moves[i].role=="lower")index.push_back(i);
    size_t accepted=0,last=0;
    for(const auto& dip:dips){
        size_t k=dip.interval;
        if(k+1>=index.size()||(last&&k<=last+1))continue;
        size_t end=index[k],begin=k==1?0:index[k-1]+1,top=index[k+1];
        // Only replay a single paired insertion. A stack of partials
        // requires a simultaneous solve for every intermediate clearance.
        if(end!=begin+1||top>end+2)continue;
        const auto& lower=k==1?bed:moves[begin-1];
        const auto& raw=job[begin];
        auto faces=k==1?floor:beadSurface(lower,true);
        Line out=raw.back().points;if(!dip.reverse)std::reverse(out.begin(),out.end());
        RouteMeasure rail(out);
        auto reach=[&](const Move& patch,bool opposite){
            double value=0;
            for(auto& t:patch.targets)if(t.role=="wall_return"){
                double u=rail.nearest(t.p-t.height*t.axis);
                if((u>rail.total()*.5)==opposite)value=std::max(value,std::min(u,rail.total()-u));
            }
            return value;
        };
        double oldReach=reach(moves[begin],false),other=reach(moves[begin],true);
        double w=raw.back().width;
        for(double margin:{.005,.025}){
            Move receiver=full[k-1];Walls raised=walls[k];
            double rise=std::min(.10*target,(2+margin)*target-dip.minimum);
            bool ok=true;
            // Smooth compact displacement on both walls. Rebuild the actual
            // piecewise-linear guide from the displaced samples, including
            // shared corners, so the second walk sees the real geometry.
            for(size_t i=0;i<receiver.targets.size();++i){
                auto& t=receiver.targets[i];
                double f=std::clamp(2.-(t.p-dip.centre).norm()/(2*w),0.,1.);
                if(f<=0)continue;
                if(i==0||i+1==receiver.targets.size()||t.role=="wall_return"){ok=false;break;}
                Point p=t.p;t.p+=rise*f*f*(3-2*f)*t.axis;
                int side=Walls::track(t.role);
                for(size_t id=0;id<raised.edges[side].size();++id){
                    auto& edge=raised.edges[side][id];
                    bool found=false;
                    for(auto& q:edge)if((p-q).norm()<1.e-6){q=t.p;found=true;}
                    if(found)continue;
                    const auto& source=walls[k].edges[side][id];
                    if((Walls::closest(source,p)-p).norm()>1.e-6)continue;
                    RouteMeasure curve(edge);double u=curve.nearest(p);
                    auto pos=std::upper_bound(curve.at.begin(),curve.at.end(),u);
                    edge.insert(edge.begin()+(pos-curve.at.begin()),t.p);
                }
                Point q=walls[k].match(walls[k-1],p,t.role);
                t.height=std::abs((t.p-q).dot(t.axis));
            }
            for(size_t i=1;i<receiver.targets.size();++i){
                auto& t=receiver.targets[i];double step=t.role=="inner"?innerStep:outerStep;
                if((t.p-receiver.targets[i-1].p).norm()>step+1e-7)ok=false;
            }
            if(!ok||!domain::simpleTrace(receiver))continue;
            raised.prepare(0);raised.prepare(1);
            Job trialJob{raw,seamCourses::sampledCourse(receiver)},g{guides[k-1],guides[k]};
            g.front().front().advanceToNext=[&](const Point& p,const std::string& role)->Point{
                Point n=guides[k-1].front().advanceToNext(p,role).normalized();
                return n.dot(walls[k-1].match(raised,p,role)-p)*n;
            };
            auto fit=[&](const Move& patch,Move& r){
                walls[k-1].receive(r.role=="partial"?walls[k-1]:raised,patch,r);
            };
            // Replay only the blocked arm up to the recovered point. Keep
            // the opposite turn and cap the deviation from the global plan.
            const auto& plan=preview.levels.front().planned.at(k);
            if(!plan[0]||!plan[1])continue;
            const auto ra=seamCourses::eligibleReach(raw,g[0],g[1],dip.reverse,innerStep,target,1);
            if(ra<dip.recovery)continue;
            double range=std::min(ra,dip.recovery+.25*w);
            seamCourses::WallReach ends=dip.reverse?seamCourses::WallReach{other,range}:seamCourses::WallReach{range,other};
            seamCourses::BeadFootprintSupport base(lower,&floor,checkRays);
            seamCourses::FootprintAudit audit;
            auto option=seamCourses::fitWallReturn(raw,g[0],g[1],lower,lower,receiver,base,base,audit,
                                                      ends,target,outerStep,innerStep,1,fit,true,0.,true,nullptr,{},checkRays);
            if(!option)continue;
            const auto& previous=preview.levels.front().accepted.at(k);
            for(int arm=0;arm<2;++arm)if(!previous[arm] ||
                (option->tips[arm]-*plan[arm]).norm()>std::max(w,(*previous[arm]-*plan[arm]).norm()))ok=false;
            if(!ok)continue;
            std::vector<Move> trial{std::move(option->path),std::move(option->receiver)};
            double extended=reach(trial[0],false);
            if(extended<dip.recovery-1e-5||extended<=oldReach+1e-5||reach(trial[0],true)<other-1e-5)continue;
            for(size_t j:{size_t(0),size_t(1)}){
                auto& a=j?trial[0].targets.back():trial[0].targets.front();
                auto& b=j?moves[begin].targets.back():moves[begin].targets.front();
                if((a.p-b.p).norm()>1e-6||(a.axis-b.axis).norm()>1e-6)ok=false;
            }
            // Charge the donor interval for the lift. Where an unchanged
            // partial intervenes, retain its measured upper clearance.
            for(size_t i=end+1;i<=top;++i){
                auto& next=trial.emplace_back(moves[i]);
                for(auto& t:next.targets){
                    if(t.role=="seam_outer")continue;
                    Point foot=t.p-t.height*t.axis;
                    int side=Walls::track(t.role);
                    size_t owner=next.role=="lower"?walls[k+1].owner(side,t.p):walls[k].owner(side,foot);
                    Point q=Walls::closest(raised.edges[side][owner],t.p);
                    Point base=Walls::closest(walls[k].edges[side][owner],t.p);
                    if((base-q).norm()<1e-8)continue;
                    double h=(t.p-q).dot(t.axis);
                    if(next.role=="partial")h=t.height-(q-base).dot(t.axis);
                    t.height=std::min(h,t.height);
                }
            }
            int excess=0;double peak=0,priorPeak=0;
            auto support=faces;SeamEnds lips;if(k>1)lips.append(faces);
            auto originalSupport=support;auto oldLips=lips;
            for(size_t i=0;i<trial.size()&&ok;++i){
                auto& m=trial[i];auto& old=moves[begin+i];domain::RayTree tree;
                if(checkRays)tree=domain::RayTree(support);
                for(auto& t:old.targets){excess-=t.height>2*target+1e-7;priorPeak=std::max(priorPeak,t.height);}
                domain::RayTree before;
                if(checkRays)before=domain::RayTree(originalSupport);
                for(size_t j=0;j<m.targets.size();++j){
                    auto& t=m.targets[j];excess+=t.height>2*target+1e-7;peak=std::max(peak,t.height);
                    if(!std::isfinite(t.height)||t.height<target-1e-7||
                        (checkRays&&!supported(t,tree,lips)&&(!i||supported(old.targets[j],before,oldLips)))){ok=false;break;}
                }
                if(!checkRays)continue;
                if(m.role=="lower"){
                    support.clear();lips.edges.clear();originalSupport.clear();oldLips.edges.clear();
                }
                auto oldFaces=beadSurface(old,true);
                oldLips.append(oldFaces);originalSupport.insert(originalSupport.end(),oldFaces.begin(),oldFaces.end());
                auto f=beadSurface(m,true);if(f.empty()){ok=false;break;}
                lips.append(f);support.insert(support.end(),f.begin(),f.end());
            }
            if(!ok||excess>0||peak>priorPeak+1.e-7)continue;
            // Compare the same indexed receiver and donor targets against
            // both the scheduled and pre-repair paths. No aggregate trade.
            for(size_t i=1;i<trial.size()&&ok;++i){
                auto& old=moves[begin+i];auto& m=trial[i];
                if(m.targets.size()!=old.targets.size()){ok=false;break;}
                for(size_t j=0;j<m.targets.size();++j){
                    const auto& a=old.targets[j];const auto& b=m.targets[j];
                    if(a.height<=2*target+1.e-7 && b.height>2*target+1.e-7)ok=false;
                    if(m.role=="lower"){
                        const auto& orig=full.at(i==1?k-1:k).targets.at(j);
                        if(orig.height<=2*target+1.e-7 && std::abs(b.height-orig.height)>1.e-7)ok=false;
                    }
                    if(m.role=="partial" && b.height>2*target+1.e-7)ok=false;
                }
            }
            if(!ok)continue;
            for(int arm=0;arm<2;++arm)preview.levels.front().accepted[k][arm]=option->tips[arm];
            for(size_t i=0;i<trial.size();++i){
                trial[i].layer=moves[begin+i].layer;moves[begin+i]=std::move(trial[i]);
                if(i<2)job[begin+i+1]=seamCourses::sampledCourse(moves[begin+i]);
            }
            ++accepted;last=k;
            std::cout<<"Walk recovery "<<k<<" reach "<<oldReach<<" -> "<<extended<<" lift "<<rise<<std::endl;
            break;
        }
    }
    std::cout<<"Local walk recoveries "<<accepted<<" / "<<dips.size()<<std::endl;
}
