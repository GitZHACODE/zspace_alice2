#pragma once
namespace seamCourses {
// Score each parent interval separately. A localized high or low sample
// cannot disappear into a length-weighted average over the whole block.
double intervalCost(const std::vector<Move>& ms,double target){
    double loss=0,len=0,peak=0;
    for(auto& m:ms)for(size_t i=0;i<m.targets.size();++i){
        const auto& t=m.targets[i];double e=std::abs(t.height-target);peak=std::max(peak,e);
        if(i){double w=(t.p-m.targets[i-1].p).norm();len+=w;loss+=w*e;}
    }return peak+2*(len>0?loss/len:0.);
}
double intervalRms(const std::vector<Move>& ms,double target){
    double loss=0,len=0;
    for(auto& m:ms)for(size_t i=1;i<m.targets.size();++i){
        double w=(m.targets[i].p-m.targets[i-1].p).norm(),e=m.targets[i].height-target;loss+=w*e*e;len+=w;}
    return std::sqrt(loss/std::max(1e-20,len));
}
void measureHits(Move& top,const domain::RayTree& tree){
    for(auto& t:top.targets){double h=tree.distance(t.p,t.axis,t.height);if(std::isfinite(h)&&h>1e-5)t.height=std::min(t.height,h);}
}
// Subdivide the remaining physical gap along the unmodified successor TCPs.
// The offset envelope is continuous through the change from partial to full
// support. Limit its slope by the local path length at each sampled edge.
bool divideGap(const Move& next,const Move& previous,const std::vector<Move>& partials,int pieces,
               double target,double innerStep,double outerStep,std::vector<Move>& ms){
    if(next.targets.size()<3||pieces<2)return false;
    auto fs=beadSurface(previous,true);
    for(auto& p:partials){auto f=beadSurface(p,true);fs.insert(fs.end(),f.begin(),f.end());}
    domain::RayTree below(fs);Move reference=next;measureHits(reference,below);
    std::vector<double> h;for(auto& t:reference.targets)h.push_back(t.height);
    auto clampSlope=[&](size_t i,size_t j){double span=(next.targets[i].p-next.targets[j].p).norm();h[i]=std::min(h[i],h[j]+span*.5);};
    for(size_t i=1;i<h.size();++i)clampSlope(i,i-1);
    for(size_t i=h.size()-1;i;--i)clampSlope(i-1,i);
    ms=partials;
    for(int k=1;k<pieces;++k){
        double f=double(pieces-k)/pieces;Move pass{{},"wall_refinement",0};
        for(size_t i=0;i<h.size();++i){
            Target t=next.targets[i];t.p-=t.axis*(h[i]*f);
            // The first new bead reaches down to the previously measured
            // support. Subsequent subdivisions have a complete predecessor.
            t.height=k==1?reference.targets[i].height-h[i]*f:h[i]/pieces;
            if(!(t.height>1e-5)||!t.p.allFinite())return false;
            if(i){const Target prev=pass.targets.back();double l=(t.p-prev.p).norm();
                if(l<=1e-6)return false;
                int n=std::max(1,int(std::ceil(l/((t.role=="outer"||t.role=="extension_outer")?outerStep:innerStep))));
                for(int j=1;j<n;++j){double a=double(j)/n;Point axis=blend(prev.axis,t.axis,a);
                    if(axis.norm()<1e-6)return false;
                    pass.targets.push_back({blend(prev.p,t.p,a),axis.normalized(),(1-a)*prev.height+a*t.height,t.width,t.role});}}
            pass.targets.push_back(t);
        }
        if(!domain::simpleTrace(pass))return false;
        if(k>1)measureHits(pass,below);
        auto top=beadSurface(pass,true);if(top.empty())return false;
        below=domain::RayTree(top);ms.push_back(std::move(pass));
    }
    // Only shorten an existing bead height when a ray actually intersects
    // the inserted bead. Positions and orientations of the successor stay fixed.
    Move fitted=next;measureHits(fitted,below);ms.push_back(std::move(fitted));
    return true;
}
// The printable interval is inclusive. Beyond it, fit as many
// equal deposits as the measured gap can accommodate at nominal height.
int wallPieces(double gap,double target,double allowance=0.){
    if(!std::isfinite(gap))return 1;
    if(gap<=2.*target+1e-7)return allowance>0 && gap>=2.*(target-allowance)?2:1;
    return std::max(2,int(std::floor(gap/target)));
}
#include "ReceivingWallPair.h"
// Both tracks must allow this level, continuously from the seam.
struct WalkDip {size_t interval;bool reverse;double at,recovery,minimum;Point centre;};
double eligibleReach(const Course& source,const Course& g,const Course& dest,bool reverse,double step,double target,int j,std::vector<WalkDip>* dips=nullptr,size_t interval=0,double allowance=0.){
    Course inside(source.begin(),source.end()-2);if(reverse)inside=domain::reversed(inside);
    Line out=source.back().points;if(!reverse)std::reverse(out.begin(),out.end());RouteMeasure rail(out);
    double last=0,limit=(rail.total()-source.back().width)*.5;

    for(auto& s:inside)for(size_t z=1;z<s.points.size();++z){Point a=s.points[z-1],b=s.points[z];
        int n=std::max(1,int(std::ceil((a-b).norm()/step)));
        for(int v=0;v<=n;++v){Point x=blend(a,b,double(v)/n);double u=rail.nearest(x);
            auto feasible=[&](const Point& sample,double at){
                return at>=last-1e-5 && at<=limit &&
                       wallPieces(layerAdvance(sample,g,dest,"inner",true).norm(),target,j==1?allowance:0.)>j &&
                       wallPieces(layerAdvance(rail.sample(at),g,dest,"outer",true).norm(),target,j==1?allowance:0.)>j;
            };
            if(!feasible(x,u)){
            auto gap=[&](const Point& p,double distance){
                return std::min(layerAdvance(p,g,dest,"inner",true).norm(),
                                layerAdvance(rail.sample(distance),g,dest,"outer",true).norm());
            };
            double h=gap(x,u);
            if(wallPieces(h,target)<=j){
                double w=source.back().width;
                if(dips&&g.front().advanceToNext&&j==1&&inside.size()==1&&w>0&&u>=2*w&&h>=1.9*target){
                    RouteMeasure inner(s.points);double low=h,prev=inner.nearest(x);
                    // Probe only. Keep the actual 5/10 mm target sampling.
                    for(int i=1;i<=12;++i){
                        double du=i*w*.25;if(u+du>limit)break;
                        Point q=rail.sample(u+du);double v=inner.nearest(q);
                        if(v<prev-1.e-5)break;
                        prev=v;double g2=gap(inner.sample(v),u+du);
                        if(g2<1.9*target)break;
                        low=std::min(low,g2);
                        if(g2>2*target+1.e-7){
                            if(du<=2*w)dips->push_back({interval,reverse,u,u+du,low,blend(x,rail.sample(u),.5)});
                            break;
                        }
                    }
                }

            }
                if(!g.front().advanceToNext || !v || u<=last)return last;
                // Locate the last eligible point within the current segment.
                Point lo=blend(a,b,double(v-1)/n),hi=x;
                for(int it=0;it<16;++it){
                    Point mid=.5*(lo+hi);double s=rail.nearest(mid);
                    if(feasible(mid,s))lo=mid;else hi=mid;
                }
                return std::max(last,rail.nearest(lo));
            }
            last=u;
        }}
    return last;
}
#include "WallFrontiers.h"
#include "ExtensionPartials.h"
#include "BracedExtension.h"
#include "DepositedFootprints.h"
// Keep the original 1-2 mm protection except close to a first return.
bool besideTurn(const Move& patch,const Point& p,double w){
    for(const auto& t:patch.targets)if(t.role=="wall_return" && (t.p-p).squaredNorm()<=4*w*w)return true;
    return false;
}
double clearanceAt(const Move& patch,const Target& t,double nominal,double slack){
    if(slack>0 && t.height>=2*(nominal-slack) && besideTurn(patch,t.p,t.width))
        return nominal-slack;
    return t.height<=2*nominal+1e-7?t.height:nominal;
}
std::optional<WallReturnCandidate> fitWallReturn(const Course& lower, const Course& g,
        const Course& hi, const Move& previous, const Move& supportingMove,
        const Move& upper, const BeadFootprintSupport& below,
        const BeadFootprintSupport& fullSupport, FootprintAudit& audit,
        WallReach reach, double target, double outerStep, double innerStep, int level,
        const std::function<void(const Move&,Move&)>& receive,bool exact,double slack=0.,bool scoreFootprint=true,size_t* builds=nullptr,WallReach trim={},bool checkRays=true) {
    const RouteMeasure rim(lower.back().points);
    const double width = lower.back().width;
    while (std::min(reach[0], reach[1]) > 2 * width) {
        if(builds)++*builds;
        auto partial = receivingPair(lower, g, hi, previous, below.tree, target, innerStep, outerStep,
                                     reach[0] + 1e-7, reach[1] + 1e-7, level,exact,slack,trim);
        if (partial.targets.empty()) {
            if(exact)return {};
            for (double& arm : reach) arm -= innerStep;
            continue;
        }
        if (level > 1) {
            if (receive) {
                receive(supportingMove,partial);
            } else {
                for (auto& t : partial.targets) {
                    const double h = below.distance(t.p, t.axis, 2 * t.height + target);
                    if (!std::isfinite(h) || h < target - 1e-7) return {};
                    t.height = h;
                }
            }
        }
        if (g.front().advanceToNext &&
            std::any_of(partial.targets.begin(), partial.targets.end(), [&](const Target& t) {
                return !std::isfinite(t.height) || !t.p.allFinite() || !t.axis.allFinite() || t.height < target-slack-1e-7 || (t.height<target-1e-7 && !besideTurn(partial,t.p,width)) || t.height > 2*target+1e-7;
            })) return {};
        if(checkRays && (previous.role=="bed" || level>1))
            for(const auto& t:partial.targets)
                if(!std::isfinite(below.distance(t.p,t.axis,2*t.height+target,nullptr,t.height)))return {};
        const BeadFootprintSupport inserted(partial,nullptr,checkRays);
        if (checkRays && inserted.facets.empty()) return {};
        Move receiver = upper;
        if (receive) receive(partial,receiver);
        else measureHits(receiver, inserted.tree);
        bool blocked = false, helps = false;
        WallReach shorter = reach;
        size_t unknownIndex=0;
        for (size_t j = 0; j < receiver.targets.size(); ++j) {
            const bool unmeasured = unknownIndex < upper.unsupported.size() && upper.unsupported[unknownIndex] == j;
            if (unmeasured) ++unknownIndex;
            const auto& t = receiver.targets[j];
            const double gap = upper.targets[j].height;
            if(!std::isfinite(t.height)||!std::isfinite(gap))return {};
            const double clearance=clearanceAt(partial,upper.targets[j],target,slack);
            const bool overlap=checkRays && receive && inserted.tree.distance(t.p,t.axis,clearance)<clearance-1e-7;
            if (!overlap && t.height >= gap - 1e-7) continue;
            if (!overlap && !unmeasured && gap>clearance+1e-7 && t.height>=clearance-1e-7) {
                helps |= gap>2*target+1.e-7;
                continue;
            }
            const double u = rim.nearest(t.p);
            double& arm = shorter[u < rim.total() * .5 ? 1 : 0];
            arm = std::min(arm, std::min(u, rim.total() - u) - .5 * width);
            blocked = true;
        }
        if (blocked) {
            if(exact && (shorter==reach || std::max(reach[0]-shorter[0],reach[1]-shorter[1])<1e-4))return {};
            if (shorter == reach) for (double& arm : shorter) arm -= innerStep;
            reach = shorter;
            continue;
        }
        if (!helps) return {};
        double uncoveredFraction=0.;
        if (checkRays && scoreFootprint && g.front().advanceToNext) {
            ++audit.tried;
            const auto footprint=lateralSupport(partial,below,target,std::min(outerStep,innerStep));
            audit.footprintSamples+=footprint.probes;
            audit.uncovered+=footprint.uncovered;
            audit.seamProbes+=footprint.seam;
            // A short projected height and a supported nozzle footprint
            // are separate objectives. Keep incomplete support visible in
            // the preview, and prefer options with fewer unsupported lanes.
            if (!footprint.allCentres) ++audit.centerBlocked;
            const double receiverGap=receiverExposure(upper,receiver,fullSupport,inserted);
            if (receiverGap>0) ++audit.receiverBlocked;
            uncoveredFraction=double(footprint.uncovered)/std::max(size_t(1),footprint.probes)+receiverGap;
            partial.localReview="TCP-centre support checked | uncovered lateral probes: "+
                                std::to_string(footprint.uncovered)+" / "+std::to_string(footprint.probes);
        }
        const auto tips = wallReturnTips(partial, rim);
        const WallReach stations{1.0 - rim.nearest(tips[0]) / rim.total(),
                                rim.nearest(tips[1]) / rim.total()};
        const double excess = receiverExcess(receiver, 2 * target);
        return WallReturnCandidate{std::move(partial), std::move(receiver), stations, tips, excess, uncoveredFraction};
    }
    return {};
}

void improvePeaks(Job& job, std::vector<Move>& moves, const Job& activeGuides, size_t boundary,
                  double target, double outerStep, double innerStep, bool localExtension=false,
                  const Course* extContact=nullptr, bool followContact=false,
                  WallFrontierPreview* preview=nullptr, bool global=true,
                  const std::function<void(size_t,const Move&,Move&)>& receive={},
                  const Move* bed=nullptr,const std::vector<BeadFacet>* floor=nullptr,std::vector<WalkDip>* dips=nullptr,bool checkRays=true,const std::vector<std::array<double,2>>* braceCaps=nullptr,bool fieldOnly=false) {
    // Keep the full routes and their TCPs fixed during the plan.
    Job fullRaw{job.front()};
    std::vector<Move> full;
    size_t i = 0;
    for (; i < moves.size() && full.size() + 1 < boundary; ++i) {
        if (moves[i].role != "lower") continue;
        fullRaw.push_back(job[i + 1]);
        full.push_back(moves[i]);
    }
    if (full.size() + 1 != boundary) throw std::runtime_error("Peak review missing full course");
    for (size_t k = 2; k < boundary; ++k) {
        if (activeGuides[k].front().previousGap) continue;
        for (auto& t : full[k - 1].targets)
            t.height = layerAdvance(t.p, activeGuides[k], activeGuides[k - 1], t.role, true).norm();
    }

    if (preview) {
        sampleWallGaps(activeGuides, boundary, outerStep, *preview);
        if(preview->chartRims.size()>=boundary){
            preview->chartRims.resize(boundary-1);
            preview->lipOffsets.resize(boundary-1);
            for(size_t k=0;k<boundary-1;++k){
                RouteMeasure rim(preview->chartRims[k]);
                const auto& open=fullRaw[k].back().points;
                preview->lipOffsets[k]={-std::remainder(rim.nearest(open.back()),rim.total()),
                                        std::remainder(rim.nearest(open.front()),rim.total())};
            }
        }
        traceWallDemand(target, *preview);
        std::cout<<"Wall field rows "<<preview->height.size()<<std::endl;
    }
    if(fieldOnly)return;
    const double width = fullRaw.front().back().width;
    const double perimeter = RouteMeasure(fullRaw[boundary / 2].back().points).total();
    std::vector<std::vector<Move>> partials(boundary);
    const size_t first=bed&&floor?1:2;
    std::vector<WallReach> limits(boundary);
    for (size_t k = first; k < boundary; ++k) {
        const double length = RouteMeasure(fullRaw[k - 1].back().points).total();
        limits[k] = braceCaps?braceCaps->at(k):WallReach{length,length};
    }


    auto predecessor=[&](size_t k)->const Move& {return k==1?*bed:full.at(k-2);};
    int newPairs = 0;
    FootprintAudit footprintAudit;
    if(global && preview && receive && preview->drawing.complete()){
        // A drawn pair describes one half course. Heights and support are
        // measured afterwards, never used to shift its outer endpoints.
        WallFrontier trace;
        trace.planned.resize(boundary);trace.accepted.resize(boundary);
        preview->skipped.clear();
        double maxError=0.;
        for(size_t k=first;k<boundary;++k){
            const auto& lower=fullRaw[k-1];
            const auto& g=activeGuides[k-1];
            const auto& hi=activeGuides[k];
            const RouteMeasure chart(preview->chartRims.at(k-1));
            Arm arms[2];
            for(int a=0;a<2;++a){
                double mm=preview->drawing.reach(a,FrontierDrawing::row(k,boundary-1));
                if(mm>chart.total()*.5 || mm<=0.)continue;
                Point desired=wallFrontierPoint(chart,mm,a);
                trace.planned[k][a]=desired;
                double distance=mm-preview->lipOffsets.at(k-1)[a];
                if(distance<=0.)continue;
                // Near folds, a projected inner end can cross its return.
                // Retry only the inner connector. The drawn outer point is fixed.
                for(double trim:{0.,.125,-.125,.25,-.25,.5,-.5,1.,-1.}){
                    arms[a]=arm(lower,g,hi,bool(a),0.,innerStep,outerStep,{},false,distance,true,distance,true,trim*width);
                    if(!arms[a].move.targets.empty())break;
                }
            }
            auto pair=[&]()->Move{
                if(!trace.planned[k][0]||!trace.planned[k][1]||
                   arms[0].move.targets.empty()||arms[1].move.targets.empty())return {};
                return wallPair(arms[0],arms[1],g,hi,innerStep,outerStep);
            }();
            // Verify the two actual turn TCPs back-projected to their
            // source rim, including the reversed second arm.
            if(!pair.targets.empty()){
                double error[2]={1e100,1e100};
                for(size_t j=1;j<pair.targets.size();++j){
                    const auto& p=pair.targets[j-1];const auto& q=pair.targets[j];
                    if(!((p.role=="wall_return" && q.role=="outer") ||
                         (p.role=="outer" && q.role=="wall_return")))continue;
                    Point foot=p.p-p.height*p.axis;
                    for(int a=0;a<2;++a)error[a]=std::min(error[a],(foot-*trace.planned[k][a]).norm());
                }
                const double e=std::max(error[0],error[1]);
                if(!std::isfinite(e)||e>1e-5)pair.targets.clear();
                else maxError=std::max(maxError,e);
            }
            if(pair.targets.empty()){preview->skipped.push_back(k);continue;}
            receive(k,pair,full[k-1]);
            trace.accepted[k]=trace.planned[k];
            partials[k].push_back(std::move(pair));++newPairs;
        }
        preview->levels.push_back(std::move(trace));
        std::cout<<"Exact drawn pairs "<<newPairs<<" skipped "<<preview->skipped.size()
                 <<" max station error mm "<<maxError<<std::endl;
    }else for (int level = 1;; ++level) {
        const double slack=(level==1&&preview&&global&&receive)?preview->allowance:0.;
        std::vector<WallReach> strict=limits;
        bool hasReach = false;
        for (size_t k = first; k < boundary; ++k) {
            if (level > 1 && partials[k].size() != size_t(level - 1)) {
                limits[k] = {0, 0};
                continue;
            }
            const auto& lower = fullRaw[k - 1];
            const auto& g = activeGuides[k - 1];
            const auto& hi = activeGuides[k];
            if (level > 1) {
                const auto& inner = lower.front().points;
                const double left = layerAdvance(inner.front(), g, hi, "inner", true).norm();
                const double right = layerAdvance(inner.back(), g, hi, "inner", true).norm();
                if (level > wallPieces(.5 * std::min(left, right), target)) {
                    limits[k] = {0, 0};
                    continue;
                }
            }
            for(int arm=0;arm<2;++arm){
                const double original=eligibleReach(lower,g,hi,arm!=0,innerStep,target,level,dips,k);
                strict[k][arm]=std::min(limits[k][arm],original);
                // Allow a short transition at the end only. A shallow dip
                // cannot open a long disconnected part of a wall.
                const double extended=slack>0?eligibleReach(lower,g,hi,arm!=0,innerStep,target,level,nullptr,k,slack):original;
                limits[k][arm]=std::min({limits[k][arm],std::max(original,extended),original+1.5*width});
            }
            hasReach |= std::min(limits[k][0], limits[k][1]) > 2 * width;
        }

        const bool continuous=global && receive && preview && !preview->height.empty();
        auto frontier = continuous ? WallFrontier{}
                                   : localWallFrontier(fullRaw,limits,boundary,target,width,level);
        if (!hasReach) {
            if (preview && level == 1) preview->levels.push_back(std::move(frontier));
            break;
        }
        std::vector<std::vector<WallReturnCandidate>> options(boundary);
        bool seeding=false;
        size_t calls=0, failed=0, direct=0, builds=0;
        const auto tryReach = [&](size_t k, WallReach reach, const BeadFootprintSupport& below,
                                  const BeadFootprintSupport& fullSupport,bool exact=false) {
            const auto& support=partials[k].empty() ? predecessor(k) : partials[k].back();
            std::function<void(const Move&,Move&)> measured;
            if (receive) measured=[&](const Move& patch,Move& receiver){receive(k,patch,receiver);};
            ++calls;
            auto fit = fitWallReturn(fullRaw[k-1],activeGuides[k-1],activeGuides[k],predecessor(k),
                                     support,full[k-1],below,fullSupport,footprintAudit,
                                     reach,target,outerStep,innerStep,level,measured,exact,seeding?0.:slack,!continuous,&builds,{},checkRays);
            if (!fit) return;
            for (const auto& candidate : options[k])
                if (fit->stations == candidate.stations) return;
            options[k].push_back(std::move(*fit));
        };
        // Intersect each connected two-track reach with the receiver's
        // protected region before constructing any partial paths. Leave
        // half a bead between a protected centre and the swept return.
        auto caps=limits;
        if(continuous){
            for(size_t k=first;k<boundary;++k){
                if(std::min(caps[k][0],caps[k][1])<=2*width)continue;
                const RouteMeasure rim(fullRaw[k-1].back().points);
                for(const auto& t:full[k-1].targets){
                    if(t.role!="inner" && t.role!="outer")continue;
                    if(std::isfinite(t.height) && t.height>2*target+1.e-7)continue;
                    const double u=rim.nearest(t.p);
                    int side=u>rim.total()*.5?0:1;
                    const double at=side?u:rim.total()-u;
                    double margin=slack>0 && t.height>=2*(target-slack)?-width:width*.55;
                    caps[k][side]=std::min(caps[k][side],std::max(0.,at-margin));
                }
                // Probe the outer pass at its native vertices as well. Inner
                // sample stations alone can skip entire corner segments.
                for(size_t j=0;j<rim.at.size();++j){
                    double u=rim.at[j];int side=u>rim.total()*.5?0:1;
                    double at=side?u:rim.total()-u;
                    if(at>caps[k][side]+width)continue;
                    double h=layerAdvance(rim.pts[j],activeGuides[k-1],activeGuides[k],"outer",true).norm();
                    if(wallPieces(h,target,slack)<=level)
                        caps[k][side]=std::min(caps[k][side],std::max(0.,at-.25*width));
                }
                for(auto& v:caps[k])v=std::max(0.,v-.001*target);
            }
            // Nearest-point transfer from an inner corner can jump over
            // an open interval on the outer rim. Resolve those inequalities
            // in station space without making a path or sweeping a bead.
            for(int iter=0;iter<5;++iter){
                frontier=solveFrontier(fullRaw,caps,*preview,target,width,level);
                bool changed=false;
                for(size_t k=first;k<boundary;++k){
                    if(!frontier.planned[k][0])continue;
                    auto& path=fullRaw[k-1];
                    const RouteMeasure rim(path.back().points);
                    const auto& line=path.front().points;
                    for(int side=0;side<2;++side){
                        const double request=frontier.preferred[k][side];
                        auto station=[&](const Point& p){
                            double u=rim.nearest(p);return side?u:rim.total()-u;
                        };
                        for(size_t i=1;i<line.size();++i){
                            Point lo=line[side?line.size()-i:i-1],hi=line[side?line.size()-i-1:i];
                            if(station(hi)<request)continue;
                            for(int j=0;j<22;++j){
                                Point mid=.5*(lo+hi);
                                if(station(mid)<=request)lo=mid;else hi=mid;
                            }
                            double stop=station(lo);
                            if(request-stop<=2*width && (wallFrontierPoint(rim,request,side)-lo).norm()<=1.5*width)continue;
                            if(stop>2*width && stop<request-.01*target && iter<4){
                                caps[k][side]=stop-.01*target;changed=true;
                            }
                            break;
                        }
                    }
                }
                if(!changed)break;
            }
        }
        for(size_t k=first;k<boundary;++k){
            if(std::min(limits[k][0],limits[k][1])<=2*width)continue;
            const auto& support=partials[k].empty()?predecessor(k):partials[k].back();
            const BeadFootprintSupport below(support,floor,checkRays);
            std::optional<BeadFootprintSupport> base;
            if(!partials[k].empty())base.emplace(predecessor(k),floor,checkRays);
            const auto& fullSupport=base?*base:below;
            if(!continuous){tryReach(k,strict[k],below,fullSupport);continue;}
            auto request=frontier.preferred[k];
            auto& row=options[k];
            seeding=false;
            if(frontier.planned[k][0] && frontier.planned[k][1])
                tryReach(k,request,below,fullSupport,true);
            if(!row.empty()){++direct;continue;}
            ++failed;
            // Retry near the planned point before falling back to strict reach.
            if(frontier.planned[k][0] && frontier.planned[k][1]){
                for(double retreat:{.25*width,width,2*width}){
                    auto safe=request;
                    for(auto& v:safe)v-=retreat;
                    tryReach(k,safe,below,fullSupport,true);
                    if(!row.empty())break;
                }
                if(!row.empty())continue;
            }
            // Failed intervals alone may retreat. Keep both seam anchors
            // fixed and preserve the successful arm wherever possible.
            seeding=true;
            auto fallback=strict[k];
            for(auto& v:fallback)v-=.001*target;
            tryReach(k,fallback,below,fullSupport,true);
            if(row.empty())tryReach(k,strict[k],below,fullSupport);
            if(row.empty())for(double step:{.5*width,width,innerStep,2*innerStep}){
                for(int side=0;side<3 && row.empty();++side){
                    auto trial=strict[k];
                    for(int j=0;j<2;++j)if(j==side||side==2)trial[j]-=step;
                    tryReach(k,trial,below,fullSupport,true);
                }
                if(!row.empty())break;
            }
            if(row.empty())for(int side=0;side<2 && row.empty();++side){
                auto trial=strict[k];trial[side]-=innerStep;
                tryReach(k,trial,below,fullSupport);
            }
        }
        seeding=false;
        if(continuous){
            // A return may pass height checks but stop before the requested
            // location at a crease. Feed these obstructions back into the
            // feasible region. Rebuild only paths outside the revised band.
            auto foot=[](const WallReturnCandidate& c,int arm)->Point{
                const auto& tip=c.tips[arm];
                const auto& pts=c.path.targets;
                auto t=std::min_element(pts.begin(),pts.end(),[&](const Target& a,const Target& b){
                    return (a.p-tip).squaredNorm()<(b.p-tip).squaredNorm();});
                return tip-t->height*t->axis;
            };
            size_t repaired=0;
            for(int pass=0;pass<3;++pass){
                bool tightened=false;
                for(size_t k=first;k<boundary;++k){
                    auto& row=options[k];
                    if(row.empty()){
                        if(caps[k][0]>0){caps[k]={0.,0.};tightened=true;}
                        continue;
                    }
                    const RouteMeasure rim(fullRaw[k-1].back().points);
                    for(int arm=0;arm<2;++arm){
                        double u=rim.nearest(foot(row.front(),arm));
                        double hit=arm?u:rim.total()-u;
                        if(hit>2*width && hit<frontier.preferred[k][arm]-.10*target && hit<caps[k][arm]){
                            caps[k][arm]=hit;tightened=true;
                        }
                    }
                }
                if(!tightened)break;
                frontier=solveFrontier(fullRaw,caps,*preview,target,width,level);
                for(size_t k=first;k<boundary;++k){
                    auto& row=options[k];if(row.empty()||!frontier.planned[k][0])continue;
                    double err=0.;
                    for(int arm=0;arm<2;++arm)
                        err=std::max(err,(foot(row.front(),arm)-*frontier.planned[k][arm]).norm());
                    if(err<.06*target)continue;
                    const auto& support=partials[k].empty()?predecessor(k):partials[k].back();
                    const BeadFootprintSupport below(support,floor,checkRays);
                    std::optional<BeadFootprintSupport> base;
                    if(!partials[k].empty())base.emplace(predecessor(k),floor,checkRays);
                    auto request=frontier.preferred[k];
                    for(double retreat:{0.,.125*width,.5*width,width}){
                        auto trial=request;for(auto& v:trial)v-=retreat;
                        tryReach(k,trial,below,base?*base:below,true);
                        if(row.size()>1){row.front()=std::move(row.back());row.pop_back();++repaired;break;}
                    }
                }
            }
            // Only a failed contact at a turn triggers this local repair.
            // Try moving the inner end along its mapped wall first, keeping
            // the outer design curve fixed. Never use ray depth as height.
            size_t shortTurns=0, corrected=0;
            for(size_t k=first;k<boundary;++k){
                if(!checkRays || options[k].empty() || !receive)continue;
                auto& chosen=options[k].front();
                const auto& support=partials[k].empty()?predecessor(k):partials[k].back();
                const BeadFootprintSupport below(support,floor,checkRays);
                const RouteMeasure rim(fullRaw[k-1].back().points);
                auto depths=[&](const Move& path){
                    WallReach minDepth{target,target};
                    for(size_t j=1;j+1<path.targets.size();++j){
                        const auto& t=path.targets[j];
                        if(t.role!="wall_return" && path.targets[j+1].role!="wall_return")continue;
                        const double h=below.distance(t.p,t.axis,2*t.height+target,nullptr,t.height);
                        int arm=rim.nearest(t.p)>rim.total()*.5?0:1;
                        minDepth[arm]=std::min(minDepth[arm],std::isfinite(h)?h:0.);
                    }
                    return minDepth;
                };
                const double minimum=target-slack;
                auto depth=depths(chosen.path);
                if(std::min(depth[0],depth[1])>=minimum-1.e-6)continue;
                ++shortTurns;
                std::optional<BeadFootprintSupport> base;
                if(!partials[k].empty())base.emplace(predecessor(k),floor,checkRays);
                WallReach station{},trim{};
                for(int arm=0;arm<2;++arm){
                    double u=rim.nearest(foot(chosen,arm));
                    station[arm]=arm?u:rim.total()-u;
                }
                auto measure=[&](const Move& patch,Move& upper){receive(k,patch,upper);};
                for(int side=0;side<2;++side){
                    if(depth[side]>=minimum-1.e-6)continue;
                    for(double scale:{-.125,.125,-.25,.25,-.5,.5,-.75,.75,1.125,-1.125,1.25,-1.25,1.5,-1.5}){
                        auto test=station,offset=trim;
                        if(std::abs(scale)<1.)offset[side]=scale*width;
                        else {test[side]+=std::copysign(std::abs(scale)-1.,scale)*width;offset[side]=0.;}
                        if(test[side]>limits[k][side] || test[side]-offset[side]>limits[k][side])continue;
                        ++calls;
                        auto fit=fitWallReturn(fullRaw[k-1],activeGuides[k-1],activeGuides[k],
                            predecessor(k),support,full[k-1],below,base?*base:below,footprintAudit,
                            test,target,outerStep,innerStep,level,measure,true,slack,false,&builds,offset);
                        if(!fit || (fit->tips[side]-chosen.tips[side]).norm()>.55*width ||
                           (fit->tips[1-side]-chosen.tips[1-side]).norm()>.01*target)continue;
                        auto next=depths(fit->path);
                        if(next[side]<=depth[side]+1.e-6 || next[1-side]<depth[1-side]-1.e-6)continue;
                        chosen=std::move(*fit);depth=next;trim=offset;
                        if(depth[side]>=minimum-1.e-6)break;
                    }
                }
                if(std::min(depth[0],depth[1])>=minimum-1.e-6)++corrected;
            }
            if(checkRays)std::cout<<"Short turns corrected "<<corrected<<" / "<<shortTurns<<std::endl;
            std::cout<<"Repaired "<<repaired<<std::endl;
            std::cout<<"Feasible region direct "<<direct<<" failed "<<failed<<" fit calls "<<calls<<" pair builds "<<builds<<std::endl;
        } else if (global) {
            // At a blocking short gap, use nearby feasible returns as
            // candidates too. This makes the optimizer see both sides of a
            // jump before it commits the sequence of paths.
            const int radius = std::min(int(boundary), std::max(1, int(std::ceil(width / target))));
            std::vector<std::optional<WallReach>> local(boundary);
            for (size_t k = first; k < boundary; ++k)
                if (!options[k].empty()) local[k] = options[k].front().stations;
            for (size_t k = first; k < boundary; ++k) {
                if (std::min(limits[k][0], limits[k][1]) <= 2 * width) continue;
                const auto& support = partials[k].empty() ? predecessor(k) : partials[k].back();
                const BeadFootprintSupport below(support,floor,checkRays);
                const BeadFootprintSupport fullSupport(predecessor(k),floor,checkRays);
                const double length = RouteMeasure(fullRaw[k - 1].back().points).total();
                WallReach preferred = frontier.preferred[k];
                WallReach shared = limits[k];
                bool largeJump = false;
                for (int arm = 0; arm < 2; ++arm) {
                    if (local[k]) preferred[arm] = std::min(preferred[arm], (*local[k])[arm] * length + innerStep);
                    for (int direction : {-1, 1}) {
                        for (int step = 1; step <= radius; ++step) {
                            const int neighbourIndex = int(k) + direction * step;
                            if (neighbourIndex < 2 || size_t(neighbourIndex) >= boundary || !local[neighbourIndex]) break;
                            // Cap the two arms independently. They may meet
                            // different obstructions in the same layer.
                            const double neighbour = (*local[neighbourIndex])[arm] * length;
                            if (shared[arm] - neighbour > 2 * width)
                                shared[arm] = neighbour;
                        }
                    }
                    largeJump |= local[k] && (*local[k])[arm] * length - shared[arm] > 2 * width;
                }
                if (preferred != limits[k]) tryReach(k, preferred, below, fullSupport);
                tryReach(k, {preferred[0] - width, preferred[1]}, below, fullSupport);
                tryReach(k, {preferred[0], preferred[1] - width}, below, fullSupport);
                if (largeJump) {
                    tryReach(k, shared, below, fullSupport);
                    tryReach(k, {shared[0], preferred[1]}, below, fullSupport);
                    tryReach(k, {preferred[0], shared[1]}, below, fullSupport);
                }
            }
        }

        const auto selected = selectWallReturns(options, target, width, perimeter);
        int accepted = 0;
        for (size_t k = first; k < boundary; ++k) {
            if (options[k].empty()) continue;
            auto& picked = options[k][selected[k]];
            if(checkRays && continuous){
                const BeadFootprintSupport below(partials[k].empty()?predecessor(k):partials[k].back(),floor);
                const BeadFootprintSupport inserted(picked.path);
                const auto fp=lateralSupport(picked.path,below,target,std::min(outerStep,innerStep));
                ++footprintAudit.tried;
                footprintAudit.footprintSamples+=fp.probes;
                footprintAudit.uncovered+=fp.uncovered;
                footprintAudit.seamProbes+=fp.seam;
                if(!fp.allCentres)++footprintAudit.centerBlocked;
                const auto& prev=predecessor(k);
                std::optional<BeadFootprintSupport> base; if(!partials[k].empty())base.emplace(prev,floor);
                if(receiverExposure(full[k-1],picked.receiver,base?*base:below,inserted)>0)
                    ++footprintAudit.receiverBlocked;
            }
            const double length = RouteMeasure(fullRaw[k - 1].back().points).total();
            for (int arm = 0; arm < 2; ++arm) {
                frontier.accepted[k][arm] = picked.tips[arm];
                limits[k][arm] = std::min(limits[k][arm], picked.stations[arm] * length);
            }
            partials[k].push_back(std::move(picked.path));
            full[k - 1] = std::move(picked.receiver);
            ++accepted;
        }
        if (preview) preview->levels.push_back(std::move(frontier));
        std::cout << "Wall frontier level " << level << ": " << accepted << " paired partials" << std::endl;
        newPairs += accepted;
        if (accepted == 0) break;
    }

    Job result{job.front()};
    std::vector<Move> printed;
    for (size_t k = 1; k < boundary; ++k) {
        for (auto& p : partials[k]) {
            p.layer = int(printed.size());
            result.push_back(sampledCourse(p));
            printed.push_back(std::move(p));
        }
        auto& upper = full[k - 1];
        upper.layer = int(printed.size());
        result.push_back(std::move(fullRaw[k]));
        printed.push_back(std::move(upper));
    }
    size_t guide=boundary;int patches=0;Move prevExtension;
    for(;i<moves.size();++i,++guide){auto m=moves[i];
        if(localExtension&&i>0&&m.role=="extension"&&(guide>boundary||extContact)){
            if(guide==boundary){fitExtensionInterface(m,moves[i-1],followContact,target,std::min(outerStep,innerStep));
                std::cout<<"First extension centre rays without main contact "<<m.unsupported.size()<<" / "<<m.targets.size()<<std::endl;}
            if(followContact&&guide==boundary+1)fitExtensionInterface(m,prevExtension);
            auto added=extensionPartials(job[i+1],activeGuides.at(guide),guide==boundary?*extContact:activeGuides.at(guide-1),
                guide==boundary?moves[i-1]:prevExtension,m,target,std::min(outerStep,innerStep),guide==boundary||(followContact&&guide==boundary+1));
            for(auto& p:added){p.layer=int(printed.size());result.push_back(sampledCourse(p));printed.push_back(std::move(p));++patches;}
        }
        result.push_back(followContact&&guide==boundary?sampledCourse(m):job[i+1]);m.layer=int(printed.size());prevExtension=m;printed.push_back(std::move(m));}
    std::cout<<"Local extension partials: "<<patches<<std::endl;
    if (footprintAudit.tried) {
        std::cout << "Bead support: " << footprintAudit.tried << " candidates, "
                  << footprintAudit.centerBlocked << " with partial centre misses, "
                  << footprintAudit.receiverBlocked << " with receiver footprint misses, "
                  << footprintAudit.seamProbes << " seam hits, "
                  << footprintAudit.uncovered << "/" << footprintAudit.footprintSamples
                  << " uncovered lateral probes" << std::endl;
    }
    job.swap(result);
    moves.swap(printed);
    std::cout << "Peak review: " << newPairs << " paired partials" << std::endl;
}
}
