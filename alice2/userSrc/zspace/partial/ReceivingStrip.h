#pragma once
// Included after CentralTop.h. Work on the final registered stations, before
// PairWalker interpolates partials. Never pair unrelated faces by proximity.
namespace receivingStrip {
using frontierUSD::targetInterpolation::Plan;
struct Arm {
    size_t start,lip,end; // mouth -> lip, cross slot, lip -> mouth
    size_t count(int side)const{return side?end-lip-1:lip-start;}
    size_t index(int side,size_t i)const{return side?end-i:start+i;}
};
struct Row {Move* full;std::array<Arm,2> arms;};
inline bool identify(const Plan& plan,Row& row){
    const auto& ts=plan.move->targets;
    auto left=plan.boundary.find({1,0}),right=plan.boundary.find({1,1});
    if(left==plan.boundary.end() || right==plan.boundary.end() ||
       right->second<=left->second+1 || right->second>plan.blocks.size())return false;
    row.full=plan.move;
    for(int side=0;side<2;++side){
        const auto& block=plan.blocks[side?right->second-1:left->second];
        if(block.track!=1 || block.runs.size()!=3)return false;
        const auto& runs=block.runs;
        if(runs[1].b!=runs[1].a+1 || runs[0].owner.second>=0 || runs[2].owner.second>=0)return false;
        row.arms[side]={runs.front().a,runs[1].a,runs.back().b};
        if(row.arms[side].end>=ts.size())return false;
    }
    return true;
}

struct Fit {
    std::vector<Row> rows;
    size_t first=0;
    double width=0;
    std::vector<double> depth;

    bool prepare(const std::vector<Plan>& plans,const nlohmann::json& top,double overlap){
        const Line rim=readLine(top.at("contact"));
        const auto edge=top.at("centralEdge").get<std::array<size_t,2>>();
        const Point origin=rim.at(edge[0]),along=(rim.at(edge[1])-origin).normalized();
        const centralTop::Plane plane(rim);
        // Polygon orientation supplies the inward conormal, even for a
        // reversed or concave contact polygon.
        const Point inward=plane.normal.cross(along).normalized();
        for(const auto& plan:plans)if(plan.move->role=="lower"){
            Row row;
            if(!identify(plan,row))return false;
            rows.push_back(row);
        }
        if(rows.size()<4)return false;
        const size_t last=rows.size()-1;
        for(size_t i=1;i<rows.size();++i){
            const auto* m=rows[i].full;
            if(m-rows[i-1].full!=2 || m[-1].role!="partial" || m[-1].braceReachLevel!=1)return false;
        }
        const auto& cap=rows.back();
        const auto& lip=cap.full->targets[cap.arms[0].lip];
        const Point normal=plane.normal.dot(lip.axis)>0?plane.normal:-plane.normal;
        width=lip.width;
        if(!(width>overlap && width>0))return false;
        // Only blend the receiving zone. Measure depth along the actual
        // moving lip rather than by global Z, layer number or mesh resolution.
        depth.resize(rows.size());
        first=last;
        while(first>0 && depth[first]<10*width){
            size_t i=first--;
            double step=0;
            for(int a=0;a<2;++a){
                auto center=[&](const Row& r)->Point{
                    const auto j=r.arms[a].lip;
                    return .5*(r.full->targets[j].p+r.full->targets[j+1].p);
                };
                step+=.5*(center(rows[i])-center(rows[first])).norm();
            }
            if(!(step>1.e-6))return false;
            depth[first]=depth[i]+step;
        }
        if(last-first<3)return false;
        const double pitch=depth[first]/(last-first);
        const int iterations=int(std::clamp(std::round(2.*std::pow(2.*width/pitch,2)),2.,48.));
        const double range=depth[first];
        auto weight=[&](size_t i){
            const double t=std::clamp(2.*(1.-depth[i]/range),0.,1.);
            return t*t*(3.-2.*t);
        };
        // Stage every change. Reject unsupported correspondence, folds or
        // excessive movement without leaving a partly modified brace.
        struct Edit {Target* target;Point p,n;};
        std::vector<Edit> edits;
        double displacement=0;size_t reduced=0,repaired=0;
        for(int a=0;a<2;++a){
            const auto& arm=cap.arms[a];
            for(size_t i=first;i<=last;++i)for(int s=0;s<2;++s)
                if(rows[i].arms[a].count(s)!=arm.count(s))return false;
            auto target=[&](size_t i,int s,size_t j)->Target&{
                return rows[i].full->targets.at(rows[i].arms[a].index(s,j));
            };
            const auto distance=[&](const Point& p){return (p-origin).dot(inward);};
            const bool outerFirst=distance(target(last,0,arm.count(0)).p)<distance(target(last,1,arm.count(1)).p);
            std::array<Rings,2> lanes;
            for(int s=0;s<2;++s){
                auto& lane=lanes[s];lane.resize(last-first+1);
                const double inset=.5*width+((s==0)==outerFirst?0.:width-overlap);
                for(size_t j=0;j<=arm.count(s);++j){
                    Line path;
                    for(size_t i=first;i<=last;++i)path.push_back(target(i,s,j).p);
                    const auto& end=target(last,s,j);
                    // The mouth can be shared with a wider perimeter bead.
                    const double offset=std::max(inset,.5*end.width);
                    if(std::abs((end.p-origin).dot(normal))>.05*width)return false;
                    path.back()=origin+along.dot(end.p-origin)*along+offset*inward;
                    // Discrete diffusion with fixed endpoints preserves a
                    // linear stack exactly and damps alternating facet noise.
                    Line next=path;
                    bool limited=false;
                    for(int pass=0;pass<iterations;++pass){
                        for(size_t k=1;k+1<path.size();++k){
                            next[k]=.25*(path[k-1]+2.*path[k]+path[k+1]);
                            // Project just this station into its allowed displacement
                            // ball. A noisy station must not stop diffusion on its rail.
                            const Point& original=target(first+k,s,j).p;
                            const Point change=next[k]-original;
                            const double shift=change.norm()*weight(first+k);
                            if(shift>.25*width){
                                next[k]=original+change*(.25*width/shift);
                                limited=true;
                            }
                        }
                        path.swap(next);
                    }
                    reduced+=limited;
                    for(size_t k=0;k<path.size();++k)
                        lane[k].push_back(blend(target(k+first,s,j).p,path[k],weight(k+first)));
                }
            }
            for(size_t i=first+1;i<=last;++i){
                // Compare like positions along both arms even if their
                // per-face sample budgets differ.
                auto sample=[&](int s,double f)->Point{
                    const double u=f*arm.count(s);
                    const size_t j=std::min(size_t(u),arm.count(s)-1);
                    const Line& l=lanes[s][i-first];
                    return blend(l[j],l[j+1],u-j);
                };
                auto center=[&](double f)->Point{return .5*(sample(0,f)+sample(1,f));};
                const double du=1./std::max(arm.count(0),arm.count(1));
                for(int s=0;s<2;++s)for(size_t j=0;j<=arm.count(s);++j){
                    auto& t=target(i,s,j);
                    const double f=double(j)/arm.count(s);
                    const Point tangent=center(std::min(1.,f+du))-center(std::max(0.,f-du));
                    const Point across=sample(1,f)-sample(0,f);
                    Point n=tangent.cross(across);
                    if(n.norm()<1.e-8)return false;
                    n.normalize();if(n.dot(t.axis)<0.)n=-n;
                    if(i==last)n=normal;
                    if(n.dot(t.axis)<.5){
                        // Accept an isolated TCP outlier only if the geometric
                        // normal agrees with BOTH adjacent rows on the same
                        // registered lane. Never infer across a slot or fold.
                        if(i==last || j==0 || j==arm.count(s))return false;
                        const Point& prev=target(i-1,s,j).axis;
                        const Point& next=target(i+1,s,j).axis;
                        constexpr double cos30=.8660254037844386;
                        if(n.dot(prev)<cos30 || n.dot(next)<cos30 ||
                           prev.dot(next)<cos30*2.*cos30-1.)return false;
                        ++repaired;
                    }
                    const auto& p=lanes[s][i-first][j];
                    displacement=std::max(displacement,(p-t.p).norm());
                    if(!p.allFinite() || !n.allFinite() || displacement>.25*width+1.e-9)return false;
                    edits.push_back({&t,p,blend(t.axis,n,weight(i)).normalized()});
                }
            }
        }
        for(auto& e:edits){e.target->p=e.p;e.target->axis=e.n;e.target->pairedHeight=true;}
        std::cout<<"[strip] layers="<<last-first<<" stations="<<edits.size()<<" passes="<<iterations
                 <<" repaired_normals="<<repaired<<" limited_tracks="<<reduced<<" max_shift_mm="<<displacement<<std::endl;
        return true;
    }


};
}
