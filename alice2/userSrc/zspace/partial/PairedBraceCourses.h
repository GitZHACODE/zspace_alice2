#include "BraceFootprint.h"
// Pair an intermediate course with a one-sided closure of the preceding slot.
// All route and guide indices in this file refer to the original full courses.
struct BraceCoursePair {
    Course support,partial;
    Move supportMove,partialMove,following;
    double gain=0;
};

Point nearestOnLine(const Point& p,const Point& a,const Point& b){
    Point d=b-a;
    return a+d*std::clamp((p-a).dot(d)/std::max(1e-24,d.squaredNorm()),0.,1.);
}

struct BeadHit { Point p=Point::Zero(),axis=Point::Zero(); double width=0,d2=std::numeric_limits<double>::infinity(); };
BeadHit closestBead(const Point& p,const Move& move,const std::string& role){
    BeadHit hit;
    for(size_t j=1;j<move.targets.size();++j){
        const auto& a=move.targets[j-1];const auto& b=move.targets[j];
        if(b.role!=role)continue;
        Point q=nearestOnLine(p,a.p,b.p);double ds=(q-p).squaredNorm();
        if(ds<hit.d2){
            double f=(q-a.p).norm()/std::max(1e-12,(b.p-a.p).norm());
            hit={q,blend(a.axis,b.axis,f).normalized(),b.width,ds};
        }
    }
    return hit;
}

// Evaluate a whole arc before constructing bead meshes. A partial course
// cannot leave an unsupported end at a height threshold in the middle of a wall.
bool improvesWallArc(const Course& low,const Course& high,const Stroke& outer,double target,double step){
    RouteMeasure arc(outer.points);
    double before=0,after=0;
    int samples=std::max(1,int(std::ceil(arc.total()/step)));
    for(int j=0;j<=samples;++j){
        Point p=arc.sample(arc.total()*j/samples);
        double h=layerAdvance(p,low,high,"outer",true).norm();
        before+=std::abs(h-target); after+=std::abs(.5*h-target);
    }
    return after+1e-6<before;
}

BraceCoursePair chooseBracePair(const Job& guides,const Job& routed,const std::vector<Move>& moves,
                                std::array<size_t,5>& stats,size_t k,double target,double wallStep,double innerStep){
    BraceCoursePair best;
    const Course& base=routed[k-1];const auto& low=guides[k-1];const auto& high=guides[k];
    if(base.empty() || base.back().role!="outer")return best;
    const Move& prior=moves[k-2];const Move& full=moves[k-1];
    std::vector<std::vector<size_t>> turns(low.size());
    for(size_t s=0;s<base.size();++s)if(base[s].role=="brace" && base[s].points.size()>=4 && base[s].points.size()%2==0){
        const Line& p=base[s].points;
        size_t owner=0;double ds=std::numeric_limits<double>::infinity();
        for(size_t b=1;b+1<low.size();++b){
            const Line& axis=low[b].points;
            Point tip=(p[p.size()/2-1]+p[p.size()/2])*.5;
            double d=std::numeric_limits<double>::infinity();
            for(size_t j=1;j<axis.size();++j)d=std::min(d,(tip-nearestOnLine(tip,axis[j-1],axis[j])).squaredNorm());
            if(d<ds){ds=d;owner=b;}
        }
        if(owner)turns[owner].push_back(s);
    }
    RouteMeasure exterior(base.back().points);
    for(const auto& pair:turns){
        if(pair.size()!=2)continue;
        ++stats[0];
        {
            const size_t a=pair.front(),b=pair.back();
            // Follow the far attachment to the original seam and around the outer wall.
            // A second traversal of this same brace would duplicate the new return.
            const Line& left=base[a].points;const Line& right=base[b].points;
            double stop=exterior.nearest(right.back());if(stop<=1e-6)continue;
            Stroke endWall{exterior.sub(0,stop),base.back().width,"outer"};
            if(!improvesWallArc(low,high,endWall,target,wallStep))continue;
            // Close only the rail leading to the exit of the far turn. Keep
            // the opposite tips separated. Neither transverse tip is retraced.
            ++stats[1];
            const size_t lm=left.size()/2,rm=right.size()/2;
            const bool forward=(left[lm-1]-right[rm]).squaredNorm()<(left[lm]-right[rm]).squaredNorm();
            const size_t tipIndex=forward?lm-1:lm;
            for(double slotPosition:{.5,0.,1.}){
            Point joint=blend(left[tipIndex],right[rm],slotPosition);
            Course support=base;support[a].points[tipIndex]=joint;support[b].points[rm]=joint;
            // New material at the slot must itself have a brace bead below.
            bool supported=true;
            for(const Point& old:{left[tipIndex],right[rm]}){
                int count=std::max(2,int(std::ceil((joint-old).norm()/(base[a].width*.25))));
                for(int j=0;j<=count;++j){
                    Point q=blend(old,joint,double(j)/count);
                    Point down=layerAdvance(q,low,guides[k-2],"brace",true);
                    BeadHit hit=closestBead(q-down,moves[k-3],"brace");
                    if(hit.d2>hit.width*hit.width*.25 || hit.width+1e-6<base[a].width)supported=false;
                }
            }
            if(!supported)continue;
            ++stats[2];
            Line rail;
            if(forward)rail.assign(left.begin(),left.begin()+lm-1);
            else rail.assign(left.rbegin(),left.rbegin()+lm-1);
            rail.push_back(joint);rail.insert(rail.end(),right.begin()+rm+1,right.end());
            Course trace{{rail,base[a].width,"brace"}};
            trace.insert(trace.end(),base.begin()+b+1,base.end()-1);trace.push_back(endWall);
            // Require an inner-wall lead-in on the support course. Continue
            // along the deposited rail, then retain the original seam bridge.

            const Stroke& lead=base[forward?a-1:a+1];if(lead.role!="inner")continue;
            Line leadPoints=lead.points;if(!forward)std::reverse(leadPoints.begin(),leadPoints.end());
            RouteMeasure leadArc(leadPoints);
            double leadLength=std::min(lead.width,leadArc.total());
            trace.insert(trace.begin(),{leadArc.sub(leadArc.total()-leadLength,leadArc.total()),lead.width,"inner"});
            Job pairGuides{guides[k-2],low};
            Move supportMove=sampleJob(Job{routed[k-2],support},pairGuides,{},2,wallStep,innerStep).front();
            supportMove.layer=prior.layer;
            Move partial{{},"partial",full.layer};Course partialPath;
            double priorH=0,childH=0,worstBefore=0,worstAfter=0;
            bool valid=true;
            for(size_t si=0;si<trace.size();++si){
                const auto& stroke=trace[si];
                double intendedWidth=stroke.width;
                if(stroke.role=="brace"){
                    // The return belongs to a. Subsequent brace turns retain
                    // the width of their own authored guide on the next course.
                    const size_t routedIndex=si==1?a:b+si-1;
                    for(size_t g=1;g+1<turns.size();++g)
                        if(std::find(turns[g].begin(),turns[g].end(),routedIndex)!=turns[g].end())
                            intendedWidth=std::min(intendedWidth,high[g].width);
                }
                if(stroke.role=="inner")intendedWidth=std::min(intendedWidth,high.front().width);
                if(stroke.role=="outer" || stroke.role=="wall_return")intendedWidth=std::min(intendedWidth,high.back().width);
                Line newLine;
                for(size_t j=1;j<stroke.points.size();++j){
                    const Point start=stroke.points[j-1],end=stroke.points[j];
                    const int count=std::max(1,int(std::ceil((end-start).norm()/(stroke.role=="outer"?wallStep:innerStep))));
                    for(int u=j==1?0:1;u<=count;++u){
                        Point foot=blend(start,end,double(u)/count);
                        Point delta=-layerAdvance(foot,low,high,stroke.role,true);
                        double h=delta.norm();if(!(h>1e-6)){valid=false;break;}
                        Point p=foot+delta*.5;
                        // At role transitions use the preceding shared target.
                        if(u==0 && !partial.targets.empty())p=partial.targets.back().p;
                        newLine.push_back(p);
                        if(u==0 && !partial.targets.empty())continue;
                        partial.targets.push_back({p,delta/h,.5*h,intendedWidth,stroke.role});
                        if(u>0){
                            double w=(end-start).norm()/count;
                            priorH+=w*std::abs(h-target);childH+=w*std::abs(.5*h-target);
                            worstBefore=std::max(worstBefore,std::abs(h-target));worstAfter=std::max(worstAfter,std::abs(.5*h-target));
                        }
                    }
                }
                if(!valid)break;
                partialPath.push_back({std::move(newLine),intendedWidth,stroke.role});
            }
            if(!valid || childH>=priorH || worstAfter>worstBefore+1e-6)continue;
            Move following=full;
            auto editedTop=beadSurface(supportMove,true);
            if(!footprintCovered(partial,editedTop))continue;
            const auto halfTop=beadSurface(partial,true),oldTop=beadSurface(prior,true);
            if(halfTop.empty() || oldTop.empty())continue;
            // Keep every existing TCP axis. Use the first physical surface
            // along that axis, including support across a role transition.
            ++stats[3];
            double gain=0;
            for(size_t i=0;i<following.targets.size();++i){
                Target& t=following.targets[i];
                const double h=firstBeadContact(t.p,t.axis,halfTop,t.height);
                if(!std::isfinite(h)){
                    // Moving a trim must not take existing contact away from
                    // the next full course at a sampled TCP.
                    if(std::isfinite(firstBeadContact(t.p,t.axis,oldTop,t.height)) &&
                       !std::isfinite(firstBeadContact(t.p,t.axis,editedTop,t.height))){valid=false;break;}
                    continue;
                }
                if(h>=t.height)continue;
                double err=std::abs(h-target);
                if(err>worstBefore+1e-6){valid=false;break;}
                double w=i?(t.p-following.targets[i-1].p).norm():0;
                gain+=w*(std::abs(t.height-target)-err);t.height=h;
            }
            if(valid && gain>best.gain+1e-6){
                // Only new material on the edited support needs a fresh support check.
                auto under=beadSurface(moves[k-3],true),original=beadSurface(prior,false);
                if(under.empty() || original.empty())continue;
                under.insert(under.end(),original.begin(),original.end());
                if(!footprintCovered(supportMove,under))continue;
                ++stats[4];
                supportMove.trimReview=prior.trimReview;
                best={std::move(support),std::move(partialPath),std::move(supportMove),std::move(partial),std::move(following),gain};
            }
            }
        }
    }
    return best;
}

// Schedule non-overlapping triples so an accepted edit cannot invalidate
// the preceding support or successor used to score another edit.
size_t optimizeBraceCourses(Job& routed,std::vector<Move>& moves,const Job& guides,size_t boundary,
                             double target,double wallStep,double innerStep){
    std::vector<std::pair<size_t,BraceCoursePair>> chosen;std::array<size_t,5> stats{};
    for(size_t k=3;k<boundary;++k){
        auto plan=chooseBracePair(guides,routed,moves,stats,k,target,wallStep,innerStep);
        if(plan.gain<=0)continue;
        chosen.emplace_back(k,std::move(plan));k+=2;
    }
    for(auto it=chosen.rbegin();it!=chosen.rend();++it){
        size_t k=it->first;auto& plan=it->second;
        routed[k-1]=std::move(plan.support);routed.insert(routed.begin()+k,std::move(plan.partial));
        plan.supportMove.localReview="Brace trim shifted to one rail for next partial course";
        plan.partialMove.localReview="Partial course on continuous brace return";
        plan.following.localReview="TCP updated against partial course";
        moves[k-2]=std::move(plan.supportMove);moves[k-1]=std::move(plan.following);
        moves.insert(moves.begin()+k-1,std::move(plan.partialMove));
    }
    for(size_t i=0;i<moves.size();++i)moves[i].layer=int(i);
    std::cout<<"Brace optimizer: paired turns="<<stats[0]<<", wall arcs improved="<<stats[1]
             <<", trim positions supported at centerline="<<stats[2]<<", supported partial routes="<<stats[3]
             <<", supported improving plans="<<stats[4]<<", inserted="<<chosen.size()<<std::endl;
    return chosen.size();
}
