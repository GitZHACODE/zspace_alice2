#pragma once
// Each flat triangle and its spatial counterpart share vertex IDs. Offsets,
// seam cutting and arclength happen in the solver chart, before lifting.
#include "FieldWallContours.h"
namespace surfaceWall {
struct OutsideChart : std::runtime_error { using std::runtime_error::runtime_error; };
struct Section {
    double nativeFraction=0.; // Station between the two authored brace guides.
    Line xyz,uv;
    using UVTable=std::map<std::array<double,3>,Point>;
    std::shared_ptr<const UVTable> wallUV;
    static std::array<double,3> key(const Point& p){return {p.x(),p.y(),p.z()};}
    size_t chartSpans=0,correctedSpans=0;
    double maxPitchError=0.;
    std::shared_ptr<FieldWallPair> fieldLanes;
    Line wallLoop(int lane,double offset)const{
        return fieldLanes?fieldLanes->at(lane).loop:closedFrom(inset(rim,offset),0);
    }
    double wallStation(int lane,const RouteMeasure& loop,double anchor)const{
        if(fieldLanes)return fieldLanes->at(lane).station(anchor);
        size_t j=size_t(anchor)%rim.size();
        return std::lerp(loop.at[j],loop.at[j+1],anchor-std::floor(anchor));
    }
    std::vector<std::array<int,3>> faces;
    std::vector<BeadFacet> facets;
    Line rim;
    struct Bounds {Point lo,hi;};
    std::vector<Bounds> facetBounds;
    // The chart and world mesh share triangle IDs. One hierarchy can
    // reject whole groups for both types of queries. Never use tree
    // traversal order to break ties on a crease.
    struct Index {
        struct Node {Bounds flat,world; size_t begin,end,left=0,right=0;};
        std::vector<Node> nodes;
        std::vector<size_t> ids;
        explicit Index(const Section& sec){
            std::vector<Bounds> flat;
            for(auto [a,b,c]:sec.faces){
                const auto& u=sec.uv;
                Point pad=Point::Constant(1e-8+3e-6*((u[b]-u[a]).norm()+(u[c]-u[a]).norm()));
                flat.push_back({u[a].cwiseMin(u[b]).cwiseMin(u[c])-pad,u[a].cwiseMax(u[b]).cwiseMax(u[c])+pad});
                ids.push_back(ids.size());
            }
            auto build=[&](auto&& self,size_t first,size_t end)->size_t{
                const size_t id=nodes.size();
                Node n{flat[ids[first]],sec.facetBounds[ids[first]],first,end};
                auto include=[](Bounds& box,const Bounds& b){
                    box.lo=box.lo.cwiseMin(b.lo);box.hi=box.hi.cwiseMax(b.hi);
                };
                for(size_t j=first+1;j<end;++j){
                    include(n.flat,flat[ids[j]]);include(n.world,sec.facetBounds[ids[j]]);
                }
                nodes.push_back(n);
                if(end-first>8){
                    size_t mid=(first+end)/2;
                    Eigen::Index axis;
                    (n.flat.hi-n.flat.lo).maxCoeff(&axis);
                    auto center=[&](size_t j){return flat[j].lo[axis]+flat[j].hi[axis];};
                    std::nth_element(ids.begin()+first,ids.begin()+mid,ids.begin()+end,
                        [&](size_t a,size_t b){return center(a)<center(b);});
                    const auto l=self(self,first,mid),r=self(self,mid,end);
                    nodes[id].left=l;nodes[id].right=r;
                }
                return id;
            };
            build(build,0,ids.size());
        }
        template<class Test,class Visit>
        void walk(size_t id,const Test& test,const Visit& visit)const{
            const auto& n=nodes[id];
            if(!test(n))return;
            if(n.left){walk(n.left,test,visit);walk(n.right,test,visit);}
            else for(size_t j=n.begin;j<n.end;++j)visit(ids[j]);
        }
        // Get a tight distance bound from nearby facets before visiting
        // the other child. Keep the original padded rejection test and ties.
        template<class Visit>
        void nearby(size_t id,const Point& p,const double& best,const Visit& visit)const{
            const auto& n=nodes[id];
            const auto& box=n.world;
            if((p.array()<box.lo.array()-best).any() || (p.array()>box.hi.array()+best).any())return;
            if(!n.left){
                for(size_t j=n.begin;j<n.end;++j)visit(ids[j]);
                return;
            }
            auto distance=[&](size_t child){
                const auto& b=nodes[child].world;
                return (p-b.hi).cwiseMax(b.lo-p).cwiseMax(0.).squaredNorm();
            };
            size_t a=n.left,b=n.right;
            if(distance(b)<distance(a))std::swap(a,b);
            nearby(a,p,best,visit);nearby(b,p,best,visit);
        }
    };
    std::shared_ptr<const Index> index;
    template<class Test,class Visit>
    void candidates(const Test& test,const Visit& visit)const{
        if(index)index->walk(0,test,visit);
        else for(size_t i=0;i<faces.size();++i)visit(i);
    }
    template<class Visit>
    void chartCandidates(const Point& a,const Point& b,const Visit& visit)const{
        const Point pad=Point::Constant(1.e-8*(1.+(b-a).norm()));
        const Point lo=a.cwiseMin(b)-pad,hi=a.cwiseMax(b)+pad;
        candidates([&](const Index::Node& n){
            return !(lo.array()>n.flat.hi.array()).any() && !(hi.array()<n.flat.lo.array()).any();
        },visit);
    }
    std::vector<int> loopIds;
    std::vector<double> loopArc,featureArc;

    void sampleRim(const std::vector<size_t>& anchors,size_t n,Line& world,const Eigen::Matrix3d& axes,const Point& origin){
        const double length=loopArc.back();
        auto mod=[&](double t){return t-length*std::floor(t/length);};
        double travel=0; size_t m=anchors.size();
        for(size_t j=0;j<m;j++)travel+=mod(featureArc[(j+1)%m]-featureArc[j]);
        int sign=travel<1.5*length?1:-1;
        if(std::abs((sign>0?travel:m*length-travel)-length)>1.e-4)throw std::runtime_error("Feature order switched");
        rim.clear();
        for(size_t j=0;j<m;j++){
            auto span=mod(sign*(featureArc[(j+1)%m]-featureArc[j]));
            size_t samples=(j+1<m?anchors[j+1]:n)-anchors[j];
            if(span<1.e-5)throw std::runtime_error("Feature collapse");
            for(size_t k=0;k<samples;k++){
                double t=mod(featureArc[j]+sign*span*double(k)/samples);
                size_t b=std::min(loopArc.size()-1,size_t(std::upper_bound(loopArc.begin(),loopArc.end(),t)-loopArc.begin()));
                int u=loopIds[b-1],v=loopIds[b];
                double f=(t-loopArc[b-1])/(loopArc[b]-loopArc[b-1]);
                world.push_back(axes*blend(xyz[u],xyz[v],f)+origin);
                rim.push_back(blend(uv[u],uv[v],f));
            }
        }
    }
    Section(zObjMesh& mesh, const zObjMesh& flat, const Rings& columns,bool ordered=false) {
        zPointArray p,q;zIntArray ids,counts;
        zFnMesh fn(mesh);fn.getVertexPositions(p);fn.getPolygonData(ids,counts);
        zFnMesh(const_cast<zObjMesh&>(flat)).getVertexPositions(q);
        if(p.empty()||p.size()!=q.size())throw std::runtime_error("Unmatched section chart");
        for(auto v:p)xyz.emplace_back(v.x,v.y,v.z);
        for(auto v:q)uv.emplace_back(v.x,v.y,0.);
        size_t off=0;
        std::map<std::pair<int,int>,int> edges;
        for(int n:counts){
            for(int j=0;j<n;++j)++edges[std::minmax(ids[off+j],ids[off+(j+1)%n])];
            for(int j=1;j+1<n;++j){
                int a=ids[off],b=ids[off+j],c=ids[off+j+1];
                if(std::abs(cross(uv[b]-uv[a],uv[c]-uv[a]))<1e-10)continue;
                faces.push_back({a,b,c});facets.push_back({xyz[a],xyz[b],xyz[c]});
            }off+=n;
        }
        if(facets.empty())throw std::runtime_error("No section triangles");
        // Preserve the original face order and tie breaking at creases.
        // Expand boxes for the barycentric tolerance of the normal query.
        for(const auto& f:facets){
            Point pad=Point::Constant(1e-9+2e-7*((f[1]-f[0]).norm()+(f[2]-f[0]).norm()));
            facetBounds.push_back({f[0].cwiseMin(f[1]).cwiseMin(f[2])-pad,
                                   f[0].cwiseMax(f[1]).cwiseMax(f[2])+pad});
        }
        if(faces.size()>64)index=std::make_shared<Index>(*this);
        // Intersect the piecewise rail with boundary segments in world
        // space. A QuadRemesh sample need not land on a design rail.
        // Enumerate the boundary once. Skip disjoint edge/rail boxes
        // without changing the original tie order for equal minima.
        struct BoundaryEdge {int a,b;Point lo,hi;};
        std::vector<BoundaryEdge> boundary;
        for(const auto& [e,uses]:edges)if(uses==1){
            const auto [a,b]=e;
            boundary.push_back({a,b,xyz[a].cwiseMin(xyz[b]),xyz[a].cwiseMax(xyz[b])});
        }
        std::map<std::pair<int,int>,std::pair<double,double>> param;
        if(ordered){
            std::map<int,std::vector<int>> adj;
            for(const auto& e:boundary){adj[e.a].push_back(e.b);adj[e.b].push_back(e.a);}
            if(adj.empty())throw std::runtime_error("No section boundary");
            int prev=-1,cur=adj.begin()->first;
            loopArc.push_back(0.);loopIds.push_back(cur);
            do{
                const auto& list=adj.at(cur);
                if(list.size()!=2||loopIds.size()>boundary.size())throw std::runtime_error("Invalid section degree");
                int next=list[0]==prev?list[1]:list[0];
                double t=loopArc.back(),u=t+(xyz[next]-xyz[cur]).norm();
                if(!(u>t))throw std::runtime_error("Collapsed section edge");
                param[{cur,next}]={t,u};param[{next,cur}]={u,t};
                loopArc.push_back(u);loopIds.push_back(next);prev=cur;cur=next;
            }while(cur!=loopIds.front());
            if(loopIds.size()!=boundary.size()+1)throw std::runtime_error("Multiple section boundaries");
        }
        for(const auto& col:columns){
            double hit=0;
            double best=std::numeric_limits<double>::infinity();
            Point station=Point::Zero();
            Point low=col.front(),high=low;
            for(const auto& v:col){low=low.cwiseMin(v);high=high.cwiseMax(v);}
            auto beyond=[&](const Point& x,const Point& y,const BoundaryEdge& e){
                return (x-e.hi).cwiseMax(e.lo-y).cwiseMax(0.).squaredNorm()>best+1.e-12;
            };
            for(const auto& edge:boundary){
                if(beyond(low,high,edge))continue;
                const int a=edge.a,b=edge.b;
                const Point d=xyz[b]-xyz[a];
                const double dd=d.squaredNorm();
                if(dd<1e-18)continue;
                for(size_t i=1;i<col.size();++i){
                    if(beyond(col[i].cwiseMin(col[i-1]),col[i].cwiseMax(col[i-1]),edge))continue;
                    const Point v=col[i]-col[i-1],r=xyz[a]-col[i-1];
                    const double vv=v.squaredNorm();
                    if(vv<1e-18)continue;
                    auto consider=[&](double t){
                        t=std::clamp(t,0.,1.);
                        const Point q=r+t*d;
                        const double d2=(q-v*std::clamp(v.dot(q)/vv,0.,1.)).squaredNorm();
                        if(d2<best){
                            best=d2;station=blend(uv[a],uv[b],t);
                            if(ordered){auto limits=param.at({a,b});hit=std::lerp(limits.first,limits.second,t);}
                        }
                    };
                    consider(-r.dot(d)/dd);
                    consider((v-r).dot(d)/dd);
                    const Point perp=d-v*(v.dot(d)/vv);
                    if(perp.squaredNorm()>1e-18)consider(-r.dot(perp)/perp.squaredNorm());
                }
            }
            double span=std::numeric_limits<double>::infinity();
            for(const auto& other:columns)if(&other!=&col)
                span=std::min({span,(col.front()-other.front()).norm(),(col.back()-other.back()).norm()});
            if(std::sqrt(best)>0.1*span)throw std::runtime_error("Missing section rail, deviation "+std::to_string(std::sqrt(best)));
            if(ordered)featureArc.push_back(hit);
            rim.push_back(station);
        }
    }
    static double cross(const Point& a,const Point& b){return a.x()*b.y()-a.y()*b.x();}
    Point lift(const Point& p,double rimTolerance=1.e-4)const{
        size_t hit=faces.size();
        Point lifted=Point::Zero();
        chartCandidates(p,p,[&](size_t i){
            if(i>=hit)return;
            const auto [a,b,c]=faces[i];
            Point u=uv[b]-uv[a],v=uv[c]-uv[a],r=p-uv[a];double den=cross(u,v);
            double x=cross(r,v)/den,y=cross(u,r)/den;
            if(x>=-1e-6&&y>=-1e-6&&x+y<=1.000001){
                hit=i;lifted=xyz[a]+x*(xyz[b]-xyz[a])+y*(xyz[c]-xyz[a]);
            }
        });
        if(hit<faces.size())return lifted;
        double best=std::numeric_limits<double>::infinity();
        Point nearest=Point::Zero();
        for(auto f:faces)for(int k=0;k<3;++k){
            const int a=f[k],b=f[(k+1)%3];
            const Point d=uv[b]-uv[a];
            const double t=std::clamp((p-uv[a]).dot(d)/d.squaredNorm(),0.,1.);
            double d2=(p-uv[a]-t*d).squaredNorm();
            if(d2<best){best=d2;nearest=blend(xyz[a],xyz[b],t);}
        }
        if(best<=rimTolerance*rimTolerance)return nearest;
        throw OutsideChart("Wall offset outside slice chart by "+std::to_string(std::sqrt(best)));
    }
    // Subdivision and clipping retain each straight inset edge's authored side.
    Line mapped(const Line& path,const Line* insetRim=nullptr,std::vector<int>* sides=nullptr,Line* chart=nullptr)const{
        Line out{lift(path.front())};
        if(chart)chart->assign(1,path.front());
        for(size_t j=1;j<path.size();++j){
            Point a=path[j-1],d=path[j]-a;std::vector<double> cuts{1.};
            int side=-1;
            if(insetRim && sides && d.squaredNorm()>0.){
                const auto& loop=*insetRim;
                const Point mid=a+.5*d;
                double best=std::numeric_limits<double>::infinity();
                for(size_t k=0;k<loop.size();++k){
                    const Point e=loop[(k+1)%loop.size()]-loop[k];
                    if(e.squaredNorm()<1.e-18)continue;
                    const double u=std::clamp((mid-loop[k]).dot(e)/e.squaredNorm(),0.,1.);
                    const double error=(mid-loop[k]-u*e).squaredNorm();
                    if(error<best){best=error;side=int(k);}
                }
            }
            chartCandidates(a,path[j],[&](size_t i){
              const auto& f=faces[i];
              for(int z=0;z<3;++z){
                Point b=uv[f[z]],e=uv[f[(z+1)%3]]-b;double den=cross(d,e);
                if(std::abs(den)<1e-10)continue;
                double t=cross(b-a,e)/den,s=cross(b-a,d)/den;
                if(t>0&&t<1&&s>=-1.e-8&&s<=1.00000001)cuts.push_back(t);
              }
            });
            std::sort(cuts.begin(),cuts.end());
            for(double t:cuts){
                const Point q=a+t*d,x=lift(q);
                if((x-out.back()).norm()<=1.e-6)continue;
                out.push_back(x);
                if(sides)sides->push_back(side);
                if(chart)chart->push_back(q);
            }
        }return out;
    }
    // Closest triangle to a surface sample. At a fold the incident face
    // selected here supplies a one-sided normal, never a ring average.
    Point normal(const Point& p,Point* nearest=nullptr)const{
        double best=1e100;Point normal=Point::Zero();
        size_t hit=facets.size();
        auto visit=[&](size_t i){
            const auto& box=facetBounds[i];
            if(p.x()<box.lo.x()-best || p.x()>box.hi.x()+best ||
               p.y()<box.lo.y()-best || p.y()>box.hi.y()+best ||
               p.z()<box.lo.z()-best || p.z()>box.hi.z()+best)return;
            const auto& f=facets[i];
            Point u=f[1]-f[0],v=f[2]-f[0],r=p-f[0],n=u.cross(v);
            double sq=n.squaredNorm();if(sq<1e-18)return;
            double x=r.cross(v).dot(n)/sq,y=u.cross(r).dot(n)/sq;
            Point q=f[0]+x*u+y*v;double dist=(q-p).norm();
            if(x < -1e-7||y < -1e-7||x+y>1.0000001){
                dist=1e100;
                for(int j=0;j<3;++j){Point e=f[(j+1)%3]-f[j],a=p-f[j];
                    Point candidate=f[j]+e*std::clamp(a.dot(e)/e.squaredNorm(),0.,1.);
                    if((candidate-p).norm()<dist){q=candidate;dist=(q-p).norm();}}
            }
            if(dist<best||(dist==best&&i<hit)){hit=i;best=dist;normal=n.normalized();if(nearest)*nearest=q;}
        };
        if(index)index->nearby(0,p,best,visit);
        else for(size_t i=0;i<facets.size();++i)visit(i);
        if(!normal.allFinite()||normal.squaredNorm()<.99)throw std::runtime_error("Missing local slice normal");
        if(!nearest&&best>1e-3)throw std::runtime_error("Sample left its slice surface");
        return normal;
    }
};
// One polyline per authored edge per wall. Chart triangle splits and seam
// staggering change sample indices, but never the rail pair that owns an edge.
struct Walls {
    std::array<Rings,2> edges;
    static int track(const std::string& role){return role=="inner"?0:1;}
    std::array<std::vector<PathBounds>,2> spans;
    void prepare(int side){
        spans[side].clear();
        for(const auto& l:edges[side]){
            spans[side].emplace_back().build(l.size()-1,[&](size_t i){return std::pair{l[i],l[i+1]};});
        }
    }
    static Point closest(const Line& l,const Point& p,const PathBounds* bounds=nullptr){
        Point q=l.front();double best=(q-p).squaredNorm();
        auto visit=[&](size_t i){
            const size_t j=i+1;
            Point v=l[j]-l[j-1];
            double f=std::clamp((p-l[j-1]).dot(v)/std::max(v.squaredNorm(),1e-18),0.,1.);
            Point x=l[j-1]+f*v;double dist=(x-p).squaredNorm();
            if(dist<best){best=dist;q=x;}
        };
        if(bounds)bounds->scan(l.size()-1,p,best,visit);
        else for(size_t i=0;i+1<l.size();++i)visit(i);
        return q;
    }
    size_t owner(int side,const Point& p)const{
        double best=1e100;size_t id=0;
        for(size_t i=0;i<edges[side].size();++i){
            double e=(closest(edges[side][i],p,&spans[side][i])-p).squaredNorm();
            if(e<best){best=e;id=i;}
        }
        return id;
    }
    Point match(const Walls& other,const Point& p,const std::string& role)const{
        int side=track(role);
        const auto id=owner(side,p);
        return closest(other.edges[side].at(id),p,&other.spans[side].at(id));
    }
    // Work on lifted, triangle-split tracks. A fold within an otherwise
    // straight XY edge is a feature too. Never match across panels or passes.
    struct Peak {Point from,to;size_t edge;};
    using Peaks=std::array<std::vector<Peak>,2>;
    Peaks peaksTo(const Walls& next,double angle,double width)const{
        Peaks result;
        const double cutoff=-std::cos(std::clamp(angle,0.,180.)*std::acos(-1.)/180.);
        auto sharp=[&](const Point& a,const Point& b,const Point& c){
            Point u=b-a,v=c-b;
            if(u.norm()<1.e-6 || v.norm()<1.e-6)return false;
            // A shallow spatial apex can be below the configured bend angle.
            const bool extremum=u.z()*v.z()<0. && std::min(std::abs(u.z()),std::abs(v.z()))>1.e-5;
            return extremum || u.normalized().dot(v.normalized())<cutoff;
        };
        for(int side=0;side<2;++side){
            const auto& rail=edges[side];
            for(size_t e=0;e<rail.size();++e){
                const auto& a=rail[e];const auto& b=next.edges[side].at(e);
                const auto& prior=rail[(e+rail.size()-1)%rail.size()];
                if(a.size()<2 || b.size()<2 || prior.size()<2)continue;
                const auto& after=rail[(e+1)%rail.size()];
                bool head=sharp(prior[prior.size()-2],a[0],a[1]);
                bool tail=after.size()>1 && sharp(a[a.size()-2],a.back(),after[1]);
                if(head)
                    result[side].push_back({a.front(),b.front(),e});
                if(a.size()<3)continue;
                RouteMeasure lo(a),hi(b);
                // Keep triangle splits in the same corner together. Lifting
                // a nearby split independently can create a second false kink.
                std::vector<double> stations;
                if(head)stations.push_back(0.);
                if(tail)stations.push_back(lo.total());
                for(size_t j=1;j+1<a.size();++j)
                    if(sharp(a[j-1],a[j],a[j+1]))stations.push_back(lo.at[j]);
                // Include the endpoints in the search. A split can pass
                // through a corner and change sides between sections.
                auto nearest=[](const RouteMeasure& line,double f){
                    size_t id=0;double best=2.;
                    for(size_t j=0;j<line.pts.size();++j){
                        double d=std::abs(line.at[j]/line.total()-f);
                        if(d<best){id=j;best=d;}
                    }
                    return id;
                };
                std::vector<std::pair<size_t,size_t>> anchors{{0,0}};
                const double span=std::max((a.front()-b.front()).norm(),(a.back()-b.back()).norm());
                for(size_t j=1;j+1<a.size();++j){
                    size_t q=nearest(hi,lo.at[j]/lo.total());
                    if(!q || q+1==b.size() || nearest(lo,hi.at[q]/hi.total())!=j)continue;
                    if((a[j]-b[q]).norm()<=2.*std::max(1.e-6,span))anchors.emplace_back(j,q);
                }
                anchors.emplace_back(a.size()-1,b.size()-1);
                // Interpolate unmatched crossings strictly between their
                // bracketing features so tiny segments cannot double back.
                size_t right=1;
                for(size_t j=1;j+1<a.size();++j){
                    if(std::none_of(stations.begin(),stations.end(),[&](double u){
                        return std::abs(lo.at[j]-u)<=.5*width;
                    }))continue;
                    while(anchors[right].first<j)++right;
                    const auto [l0,l1]=anchors[right-1];
                    const auto [r0,r1]=anchors[right];
                    double f=(lo.at[j]-lo.at[l0])/(lo.at[r0]-lo.at[l0]);
                    Point q=hi.sample(hi.at[l1]+f*(hi.at[r1]-hi.at[l1]));
                    result[side].push_back({a[j],q,e});
                }
            }
        }
        return result;
    }
    // Index only the portions actually covered by a partial. Its original
    // lower-wall foot identifies the design edge, including at a crease.
    void receive(const Walls& upper,const Move& patch,Move& receiver)const{
        std::array<std::vector<Rings>,2> spans;
        for(int side=0;side<2;++side)spans[side].resize(edges[side].size());
        for(size_t j=1;j<patch.targets.size();++j){
            auto& a=patch.targets[j-1];auto& b=patch.targets[j];
            if(b.role=="wall_return")continue;
            int side=track(b.role);
            Point foot=.5*(a.p-a.axis*a.height+b.p-b.axis*b.height);
            spans[side][owner(side,foot)].push_back({a.p,b.p});
        }
        for(auto& t:receiver.targets){
            int side=track(t.role);size_t id=upper.owner(side,t.p);
            double best=1e100,h=t.height;
            // At a shared rail vertex both incident edges are homologous.
            // Never search an unrelated edge across a narrow corner.
            size_t other=id,count=upper.edges[side].size();
            const auto& line=upper.edges[side][id];
            if((line.front()-t.p).norm()<1e-5)other=(id+count-1)%count;
            else if((line.back()-t.p).norm()<1e-5)other=(id+1)%count;
            for(int pass=0;pass<(id==other?1:2);++pass)for(auto& seg:spans[side][pass?other:id]){
                Point delta=t.p-closest(seg,t.p);
                double axial=delta.dot(t.axis);
                if(axial<=0||delta.squaredNorm()>=best)continue;
                // Only the covered bead can replace the full-course support.
                if((delta-axial*t.axis).norm()>.5*t.width)continue;
                best=delta.squaredNorm();h=axial;
            }
            t.height=std::min(t.height,h);
        }
    }
};
#include "LateralSupport.h"
#include "WalkRecovery.h"
// Build the full courses from native charts. The guide callbacks are
// only used while these section meshes are alive.
#include "BraceRouting.h"
#include "BraceLimits.h"
#include "BandSpacing.h"
#include "BodyFeatureField.h"
// Mirror HarmonicSlicer::columnLengths on the already solved surface.
// The fixed schedule needs only the count, not a second set of meshes.
inline size_t nominalIntervals(const HarmonicSlicer& op){
    if(op.flowIntervals()>0)return size_t(op.flowIntervals());
    const auto& field=op.getTetVolume();
    const auto& [lo,hi]=field.HeatValue;
    const auto n=field.Surface.Positions.size();
    if(!n || lo.size()!=n || hi.size()!=n || field.vertextag.size()<n)return 0;
    double shortest=std::numeric_limits<double>::infinity();
    for(size_t i=0;i<n;++i){
        const int tag=field.vertextag[i];
        if(tag==int(VertexTag::Bottom)||tag==int(VertexTag::Top))continue;
        shortest=std::min(shortest,double(lo[i])+double(hi[i]));
    }
    const double pitch=op.getSettings().LayerSpacing;
    if(!std::isfinite(shortest)||shortest<=0.||!(pitch>0.))return 0;
    return size_t(std::max(1,zTsUtils::layersFromSpacing(shortest,pitch)-1));
}
template<class Solver>
void build(Solver& op, const Rings& columns, const zTsIO::SlicerUSDInput& input,
           Job& job, std::vector<Move>& moves, bool preview,
           seamCourses::WallFrontierPreview* frontiers,Rings& display,bool previewRays=false,const nlohmann::json* bracing=nullptr,std::vector<Rings>* folds=nullptr,BodyFaceLabel* featureField=nullptr,BodyFieldChart* featureChart=nullptr,BodyFaceMap* featureMap=nullptr,BodyInnerFace* innerFace=nullptr,std::function<void(const std::vector<Section>&)> capture={},size_t nominal=0,bool useFixedLevels=false){
    StageTimer timing;
    // Only the interactive preview can skip support rays.
    const bool checkRays=previewRays;
    if(input.Settings.BoundaryWidth.empty()||columns.size()<3 ||
       !std::isfinite(input.Settings.BoundaryWidth.front())||input.Settings.BoundaryWidth.front()<=0 ||
       !std::isfinite(input.PrintSettings.ResampleLength)||input.PrintSettings.ResampleLength<=0 ||
       !std::isfinite(input.PrintSettings.InnerResampleLength)||input.PrintSettings.InnerResampleLength<=0)
        throw std::runtime_error("Missing width, rails or positive sampling lengths");
    for(auto& col:columns)if(col.size()<2||!std::all_of(col.begin(),col.end(),[](const Point& v){return v.allFinite();}))
        throw std::runtime_error("Invalid wall rail");
    auto& meshes=op.getIsoMeshes();auto& flat=op.getIsoMeshes2D();
    if(!nominal && (meshes.size()<2||flat.size()!=meshes.size()))throw std::runtime_error("Missing section charts");
    const size_t initialCount=nominal?nominal:meshes.size()-1;
    if(!std::isfinite(input.Settings.LayerSpacing)||input.Settings.LayerSpacing<=0)
        throw std::runtime_error("Invalid projected minimum");
    // Densify only the set of candidate surfaces. The user's two toolpath
    // sampling lengths and the native surface parameterizations stay fixed.
    auto& spacing=op.getSettings().LayerSpacing;
    const auto saved=spacing;
    auto solve=[&](){
        if constexpr(std::is_same_v<Solver,HarmonicSlicer>)return op.computeContours();
        else return op.computeSlice()&&op.computeUnroll();
    };
    struct Restore {decltype(op.getSettings().LayerSpacing)& value;double prior;~Restore(){value=prior;}} restore{spacing,saved};
    constexpr size_t subdivisions=12;
    const bool railSchedule=std::is_same_v<Solver,TopologySlicer> && bracing && bracing->contains("insertionCurves");
    const bool fixedHarmonic=std::is_same_v<Solver,HarmonicSlicer> && (useFixedLevels || input.Settings.PrintLayerCount>0);
    size_t railIntervals=0;
    if(railSchedule){
        double shortest=std::numeric_limits<double>::infinity();
        for(const auto& column:columns)shortest=std::min(shortest,RouteMeasure(column).total());
        // The native solver uses ceil(L/spacing). Place its temporary setting
        // inside the requested count's range, away from rounding boundaries.
        railIntervals=input.Settings.PrintLayerCount>0?size_t(input.Settings.PrintLayerCount):std::max<size_t>(1,static_cast<size_t>(std::floor(shortest/saved)));
        spacing=shortest/(double(railIntervals)-.5);
        std::cout<<"Shortest body rail "<<shortest<<" mm, "<<railIntervals
                 <<" equal intervals of "<<shortest/railIntervals<<" mm"<<std::endl;
    }else spacing=saved/subdivisions;
    // A pinned layer count takes precedence over spacing in both solvers.
    const bool pinned=input.Settings.PrintLayerCount>0;
    const bool prescribed=fixedHarmonic && preview && bracing && bracing->contains("insertionCurves");
    bool ok=true;
    if(!pinned && prescribed){
        // Fixed fulls never search candidate heights. The single-return
        // editor needs only the true midpoint chart. Retain the complete
        // candidate grid for nested returns with variable transition heights.
        const auto curves=seamCourses::BraceCurveSet::read(bracing->at("insertionCurves"));
        const size_t step=curves.hasThird()?subdivisions:2;
        auto& count=op.getSettings().PrintLayerCount;
        struct RestoreCount {int& count; ~RestoreCount(){count=0;}} restoreCount{count};
        if(initialCount>size_t(std::numeric_limits<int>::max()-1)/step)
            throw std::runtime_error("Too many field sections");
        count=int(step*initialCount);
        spacing=saved;
        ok=solve();
        if(nominal && ok && meshes.size()!=1+step*initialCount)
            throw std::runtime_error("Inconsistent fixed section schedule");
    }else if(!pinned){
        ok=solve();
        if(!railSchedule&&ok&&meshes.size()>1&&meshes.size()-1!=subdivisions*initialCount){
            spacing*=(meshes.size()-1.5)/(subdivisions*initialCount-.5);
            ok=solve();
        }
    }
    timing.step("candidate_sections");
    if(timing.enabled)std::cout<<"[size] initial="<<initialCount+1<<" sections="<<meshes.size()<<std::endl;
    spacing=saved;
    if(!ok || meshes.size()<2 || flat.size()!=meshes.size())throw std::runtime_error(op.getStatus());
    const auto& settings=input.Settings;const auto& print=input.PrintSettings;
    const auto& s=settings;const auto& ps=print;
    double w=zTsField::printedWidth(s.BoundaryWidth.front(),true,s.DoubleBoundary,s.OverlapWidth);
    if(!std::isfinite(w)||w<=0)throw std::runtime_error("Invalid wall pass width");
    Line floor;for(auto& col:columns)floor.push_back(col.front());
    double anchor=rimParameter(floor,Point(input.StartPoint.x,input.StartPoint.y,input.StartPoint.z));
    std::vector<Section> sections;sections.reserve(meshes.size());
    Job guides;std::vector<Walls> walls;
    const size_t last=meshes.size()-1;
    std::vector<size_t> selected;
    if(railSchedule && last!=railIntervals)throw std::runtime_error("Native Topology returned an unexpected rail interval count");
    const double pitch=railSchedule?1.:double(last)/initialCount;
    if(pitch<1 || floor.size()<3)throw std::runtime_error("Unmeasurable section schedule");
    const bool useFieldWalls=bracing!=nullptr;
    const auto categories=useFieldWalls?bodyRailCategories(columns,input):std::vector<BodyRailCategories>{};
    auto setField=[&](Section& sec){
        zIntArray ids;
        for(const auto& category:categories)
            ids.push_back(category.widths.at(tagStripAt(category,sec.nativeFraction)));
        sec.fieldLanes=std::make_shared<FieldWallPair>(fieldWalls(sec.rim,ids,s.BoundaryWidth,s.OverlapWidth,s.FieldCellSize,std::is_same_v<Solver,HarmonicSlicer> && !fixedHarmonic));
    };
    // The fixed rail schedule uses every section exactly once. Their fields
    // are independent; publish the computed sections in deposition order.
    std::vector<std::optional<Section>> prepared;
    if(useFieldWalls && (railSchedule || fixedHarmonic)){
        prepared.resize(meshes.size());
        const size_t intervals=fixedHarmonic?initialCount:last;
        std::vector<std::exception_ptr> errors(intervals+1);
        #pragma omp parallel for schedule(dynamic) num_threads(8)
        for(int i=0;i<=int(intervals);++i){
            try{
                const size_t idx=fixedHarmonic?size_t(std::llround(double(i)*last/initialCount)):size_t(i);
                auto& sec=prepared[idx].emplace(meshes[idx],flat[idx],columns);
                sec.nativeFraction=double(idx)/last;
                setField(sec);
            }catch(...){errors[i]=std::current_exception();}
        }
        for(const auto& error:errors)if(error)std::rethrow_exception(error);
    }
    timing.step("wall_fields");
    std::map<size_t,std::shared_ptr<FieldWallPair>> laneCache;
    auto addSection=[&](size_t idx){
        auto& sec=prepared.empty()?sections.emplace_back(meshes[idx],flat[idx],columns):
                                  sections.emplace_back(std::move(prepared[idx].value()));
        sec.nativeFraction=double(idx)/double(last);
        walls.emplace_back();selected.push_back(idx);
        if(useFieldWalls && prepared.empty()){
            auto& cache=laneCache[idx];
            if(!cache){setField(sec);cache=sec.fieldLanes;}
            else sec.fieldLanes=cache;
        }
    };
    // Preserve chart breaks and their physical metric. On a single facet
    // the UV-to-XYZ map is affine, so the same parameter samples both.
    struct FlatStroke {Line uv;std::vector<int> sides;};
    using StrokeSides=std::vector<FlatStroke>;
    auto mapWalls=[&](size_t k,StrokeSides& sourceSides){
        const auto& sec=sections[k];
        Course tracks{{sec.wallLoop(0,1.5*w-s.OverlapWidth),w,"inner"},
                      {sec.wallLoop(1,.5*w),w,"outer"}};
        Course guide=tracks;
        for(auto& t:guide){
            const int lane=Walls::track(t.role);
            auto& edges=walls[k].edges[lane];
            const auto original=t.points;
            if(sec.fieldLanes){
                const auto& spans=sec.fieldLanes->at(lane).sides;
                t.points.clear();
                for(const auto& side:spans){
                    edges.push_back(sec.mapped(side));
                    t.points.push_back(edges.back().front());
                }
                t.points.push_back(t.points.front());
                t.station=[&,k,lane](size_t edge,double f)->Point{
                    const auto& sec=sections[k];
                    RouteMeasure span(sec.fieldLanes->at(lane).sides.at(edge));
                    return sec.lift(span.sample(f*span.total()));
                };
                if(lane)t.points=sec.mapped(original);
            }else{
                for(size_t i=1;i<original.size();++i)edges.push_back(sec.mapped({original[i-1],original[i]}));
                t.station=[&,original,k](size_t edge,double f)->Point{
                    return sections[k].lift(blend(original.at(edge),original.at(edge+1),f));
                };
                if(lane)t.points=sec.mapped(original);
                else for(auto& point:t.points)point=sec.lift(point);
            }
            walls[k].prepare(lane);
        }
        if(frontiers && preview){
            // Parameterize from the fixed design seam. Actual slot lips
            // alternate, so using either lip as zero introduces a sawtooth.
            RouteMeasure loop(tracks.back().points);
            double at=sec.wallStation(1,loop,anchor);
            at=std::fmod(at+ps.SeamOffset+loop.total(),loop.total());
            if(at<0)at+=loop.total();
            Line ring=tracks.back().points;
            if(at>1e-6 && at<loop.total()-1e-6){
                ring=loop.sub(at,loop.total());
                auto head=loop.sub(0,at);ring.insert(ring.end(),head.begin()+1,head.end());
            }
            std::reverse(ring.begin(),ring.end());
            frontiers->chartRims[k]=sec.mapped(ring);
        }
        if(k)guide.front().previousGap=[&,k](const Point& p,const std::string& role){
            const Point q=walls[k].match(walls[k-1],p,role);
            return std::abs((p-q).dot(sections[k].normal(p)));
        };
        guides[k]=std::move(guide);
        for(auto& track:tracks){
            RouteMeasure loop(track.points);
            double at=sec.wallStation(Walls::track(track.role),loop,anchor);
            at=std::fmod(at+ps.SeamOffset+(!k||k%2?1.:-1.)*s.SlotOffset*ps.SeamSize*.5+loop.total(),loop.total());
            if(at>1e-5&&at<loop.total()-1e-5){
                Line l=loop.sub(at,loop.total()),head=loop.sub(0,at);l.insert(l.end(),head.begin()+1,head.end());track.points.swap(l);
            }
        }
        Course path=joinLower(tracks,s.BracingSlot*w,0,0,0,s.OverlapWidth);
        sourceSides.resize(path.size());
        const Line innerRim=inset(sec.rim,1.5*w-s.OverlapWidth),outerRim=inset(sec.rim,.5*w);
        for(size_t i=0;i<path.size();++i){
            auto& t=path[i];
            const Line* rim=t.role=="inner"?&innerRim:(t.role=="outer"?&outerRim:nullptr);
            t.points=sec.mapped(t.points,rim,&sourceSides[i].sides,&sourceSides[i].uv);
        }
        job[k]=std::move(path);
    };
    auto measureWalls=[&](size_t k,const StrokeSides& sourceSides){
        auto& sec=sections[k];
        const auto& prev=sections[k-1];
        auto samples=std::make_shared<Section::UVTable>();

        Move m{{},"lower",int(k-1)};
        for(size_t kStroke=0;kStroke<job[k].size();++kStroke){
          const auto& stroke=job[k][kStroke];
          for(size_t j=1;j<stroke.points.size();++j){
            Point a=stroke.points[j-1],b=stroke.points[j];
            double step=stroke.role=="inner"?ps.InnerResampleLength:ps.ResampleLength;
            const auto& chart=sourceSides[kStroke].uv;
            const double flatLength=(chart[j]-chart[j-1]).norm(),length=(b-a).norm();
            int count=std::max(1,int(std::ceil(flatLength/step)));
            const int physical=std::max(1,int(std::ceil(length/step)));
            ++sec.chartSpans;
            if(count!=physical){
                ++sec.correctedSpans;
                sec.maxPitchError=std::max(sec.maxPitchError,length/count-step);
                count=physical;
            }
            for(int i=m.targets.empty()?0:1;i<=count;++i){
                const double u=double(i)/count;
                Point uv=blend(chart[j-1],chart[j],u);
                Point p=blend(a,b,u),onSurface,axis=sec.normal(p,&onSurface);
                if((p-onSurface).norm()>1.e-3){
                    // A chord that straddles a folded facet is not on the surface.
                    // Lift its station from the retained chart and validate again.
                    // The discrete contour is only resolved to one SDF cell.
                    p=sec.lift(uv,s.FieldCellSize);
                    axis=sec.normal(p,&onSurface);
                    if((p-onSurface).norm()>1.e-3)throw std::runtime_error("UV station outside slice surface");
                }
                if(featureField && preview && bracing){
                    // Validate the 2D sample against its physical facet. The
                    // projected UV preserves one-sided edge and crease ties.
                    const Point canonical=projectedChartPoint(sec,onSurface);
                    if((uv-canonical).squaredNorm()>1.e-18)uv=canonical;
                    samples->emplace(Section::key(p),uv);
                }
                Point below;prev.normal(p,&below);
                if(axis.dot(p-below)<0)axis=-axis;
                // The short cross-wall connector follows the previous
                // connector. Wall points use the continuous pre-slot guides.
                Point q=stroke.role=="wall_return"?Walls::closest(job[k-1][1].points,p)
                    :walls[k].match(walls[k-1],p,stroke.role);
                double h=std::abs(axis.dot(p-q));
                if(!std::isfinite(h)||h<1.e-7)throw std::runtime_error("Degenerate corresponding wall height");
                m.targets.push_back({p,axis,h,w,stroke.role});
                m.targets.back().wallSide=sourceSides[kStroke].sides.at(j-1);
            }
          }
        }
        if(m.targets.empty())throw std::runtime_error("No measurable full-course samples");
        sec.wallUV=std::move(samples);
        moves[k-1]=std::move(m);
    };
    auto allocate=[&](){
        const auto n=sections.size();
        guides.resize(n);job.resize(n);moves.resize(n-1);
        if(frontiers && preview)frontiers->chartRims.resize(n);
    };
    auto append=[&](size_t idx){
        addSection(idx);allocate();
        const size_t k=sections.size()-1;
        StrokeSides sides;
        mapWalls(k,sides);
        if(k)measureWalls(k,sides);
    };
    auto pop=[&](){selected.pop_back();sections.pop_back();guides.pop_back();walls.pop_back();job.pop_back();moves.pop_back();};
    auto minimum=[&](){
        double h=std::numeric_limits<double>::infinity();
        for(auto& t:moves.back().targets){
            if(!std::isfinite(t.height)||!t.p.allFinite()||!t.axis.allFinite())throw std::runtime_error("Invalid projected height");
            h=std::min(h,t.height);
        }
        if(!std::isfinite(h))throw std::runtime_error("No projected minimum");
        return h;
    };
    // Walk both walls from each side of the seam. If an isolated shallow
    // depression recovers within two widths, try a later native section.
    // Never split a measured in-domain interval or relax the reported bounds.
    auto dip=[&](int checkSide,double& stop){
        size_t k=sections.size()-2;
        const auto& path=job[k];
        auto gap=[&](Point p,const std::string& role){
            Point n=sections[k].normal(p),q=walls[k].match(walls[k+1],p,role);
            return std::abs(n.dot(q-p));
        };
        double limit=2*s.LayerSpacing;
        for(bool reverse:{false,true}){
            if(checkSide>=0&&int(reverse)!=checkSide)continue;
            Line in=path.front().points,out=path.back().points;
            if(reverse)std::reverse(in.begin(),in.end());else std::reverse(out.begin(),out.end());
            RouteMeasure inner(in),outer(out);double start=-1,previous=0;
            for(double u=0;u<.5*(outer.total()-w);u+=.5*w){
                Point p=outer.sample(u);double v=inner.nearest(p);
                if(v<previous-1e-5)break;
                previous=v;
                double h=std::min(gap(p,"outer"),gap(inner.sample(v),"inner"));
                if(h>limit+1.e-7){
                    if(checkSide>=0&&u>=stop)return 1;
                    if(start>=0&&u-start<=2*w){stop=u;return int(reverse);}
                }else{
                    if(checkSide>=0||h<.95*limit||u<2*w)break;
                    if(start<0)start=u;
                }
                if(start>=0&&u-start>=3*w)break;
            }
        }
        return -1;
    };
    // Fixed contours are independent. Finish all wall geometry before
    // measuring adjacent pairs. Adaptive schedules still append one at a time.
    if(fixedHarmonic || railSchedule){
        const size_t count=fixedHarmonic?initialCount:last;
        for(size_t k=0;k<=count;++k)
            addSection(fixedHarmonic?size_t(std::llround(double(k)*last/count)):k);
        allocate();
        std::vector<StrokeSides> sides(count+1);
        independentRows(count+1,[&](size_t k){mapWalls(k,sides[k]);});
        independentRows(count,[&](size_t i){measureWalls(i+1,sides[i+1]);});
    }else append(0);
    size_t dips=0,adjusted=0;
    const bool bandSchedule=preview && bracing;
    std::optional<seamCourses::BraceCurveSet> placementCurves;
    if(bandSchedule && bracing->contains("insertionCurves"))
        placementCurves=seamCourses::BraceCurveSet::read(bracing->at("insertionCurves"));
    const auto mouths=bandSpacing::attachments(columns,bandSchedule?bracing:nullptr,
                                                placementCurves && placementCurves->supportReturn);
    auto profileOf=[&](const Move& move){
        const auto& sec=sections.at(size_t(move.layer)+1);
        if(!placementCurves)return bandSpacing::sectionProfile(move,sec,mouths);
        auto current=mouths;
        int level=placementCurves->supportReturn?1:0;
        for(const auto& axis:curveBraceAxes(sec,*placementCurves,sec.nativeFraction,anchor,ps.SeamOffset,w)){
            const double a=rimParameter(sec.rim,axis.front()),b=rimParameter(sec.rim,axis.back());
            current.push_back({{a,b},{a,b},true,++level});
        }
        return bandSpacing::sectionProfile(move,sec,current);
    };
    const double target=s.LayerSpacing;
    if(fixedHarmonic)std::cout<<"Fixed field levels: "<<initialCount<<" nominal intervals"<<std::endl;
    while(selected.back()<last){
        size_t from=selected.back(),idx=std::min(last,from+size_t(std::round(pitch)));
        append(idx);
        while(minimum()<target-1.e-7&&idx<last){
            double ratio=target/std::max(.5*target,minimum());
            size_t next=std::min(last,from+std::max(idx-from+1,size_t(std::ceil((idx-from)*ratio-1.e-6))));
            pop();idx=next;append(idx);
        }
        if(idx==last&&minimum()<target-1.e-7){
            // Spread the short remainder over preceding intervals. Keep
            // the top fixed and validate all newly selected projected gaps.
            pop();
            if(!from)throw std::runtime_error("Section depth below minimum projected height");
            const auto savedIds=selected;
            bool found=false;
            for(size_t count=std::min(std::max(size_t(8),last-from),savedIds.size()-1);count>0&&!found;--count){
                size_t start=savedIds.size()-1-count;
                while(selected.size()>start+1)pop();
                // Spread ticks evenly, preserving the established seam parity.
                for(size_t j=1;j<=count;++j){
                    size_t idx2=savedIds[start+j]+((last-from)*j+count/2)/count;
                    append(idx2);
                    if(minimum()<target-1.e-7)break;
                    if(j==count)found=true;
                }
                if(!found){
                    while(selected.size()>start+1)pop();
                    for(size_t j=start+1;j<savedIds.size();++j)append(savedIds[j]);
                }
            }
            if(!found)throw std::runtime_error("Insufficient projected height at cap");
            break;
        }
        if(bandSchedule){
            const size_t previous=selected.size()>2?from-selected[selected.size()-3]:0;
            bandSpacing::choose(from,last,previous,idx,moves,target,append,pop,minimum,profileOf);
            if(idx==last && minimum()<target-1.e-7)
                throw std::runtime_error("Selected cap violates the projected minimum");
            continue;
        }
        double stop=0;
        int side=preview&&idx+pitch<last?dip(-1,stop):-1;
        if(side>=0){
            ++dips;pop();append(idx+1);
            if(minimum()>=target-1.e-7&&dip(side,stop)==1){++adjusted;}
            else{pop();append(idx);}
        }
    }

    if(!fixedHarmonic && !railSchedule && bandSchedule)bandSpacing::balanceCap(selected,moves,target,append,pop,minimum,profileOf);
    if(!fixedHarmonic && !railSchedule && placementCurves && placementCurves->supportReturn)
        bandSpacing::regularizeSupportCap(selected,moves,target,std::abs(s.SlotOffset)>1.e-7,append,pop,minimum);
    if(capture)capture(sections);
    display.clear();
    for(auto& section:sections){Line ring;for(auto& q:section.rim)ring.push_back(section.lift(q));display.push_back(std::move(ring));}
    if(const char* output=std::getenv("ALICE_SECTION_RIMS");output && *output){
        std::ofstream stream(output);
        stream<<"row\trail\tx\ty\tz\n"<<std::setprecision(17);
        for(size_t row=0;row<display.size();++row)for(size_t rail=0;rail<display[row].size();++rail){
            const Point& p=display[row][rail];
            stream<<row<<'\t'<<rail<<'\t'<<p.x()<<'\t'<<p.y()<<'\t'<<p.z()<<'\n';
        }
        stream.close();
        if(!stream)throw std::runtime_error("Could not write section rims");
    }
    timing.step("wall_paths");
    if(timing.enabled){
        size_t spans=0,corrected=0;double overshoot=0.;
        for(const auto& sec:sections){
            spans+=sec.chartSpans;corrected+=sec.correctedSpans;
            overshoot=std::max(overshoot,sec.maxPitchError);
        }
        std::cout<<"[uv] spans="<<spans<<" corrected="<<corrected<<" max_excess_mm="<<overshoot<<std::endl;
        size_t triangles=0,targets=0;
        for(const auto& sec:sections)triangles+=sec.faces.size();
        for(const auto& m:moves)targets+=m.targets.size();
        std::cout<<"[size] triangles="<<triangles<<" wall_samples="<<targets<<std::endl;
    }
    double minPitch=1e100,maxPitch=0;
    for(auto& m:moves)for(auto& t:m.targets){minPitch=std::min(minPitch,t.height);maxPitch=std::max(maxPitch,t.height);}
    std::cout<<"Projected spacing "<<initialCount<<" -> "<<moves.size()<<" full, range "<<minPitch<<" / "<<maxPitch
             <<", local dips "<<dips<<" redistributed "<<adjusted<<std::endl;
    if(moves.empty()||!std::isfinite(minPitch)||(!fixedHarmonic && !railSchedule && minPitch<target-1.e-7))
        throw std::runtime_error("No valid projected schedule");
    if(preview){
        const double allowance=frontiers?frontiers->allowance:0.;
        // Many return candidates share identical sampled prefixes. Reuse only
        // exact per-pass, per-section projections within this fixed schedule.
        using Key=std::tuple<double,double,double,int>;
        std::vector<std::map<Key,Point>> memo(sections.size());
        for(size_t k=0;k+1<sections.size();++k){
            if constexpr(std::is_same_v<Solver,TopologySlicer>){
                if(folds){
                    const auto peaks=walls[k].peaksTo(walls[k+1],ps.FeatureAngleTol,w);
                    folds->resize(sections.size()-1);
                    const double cutoff=-std::cos(std::clamp(double(ps.FeatureAngleTol),0.,180.)*std::acos(-1.)/180.);
                    for(const auto& peak:peaks[1]){
                        const Line& edge=walls[k].edges[1].at(peak.edge);
                        for(size_t j=1;j+1<edge.size();++j){
                            if((edge[j]-peak.from).squaredNorm()>1.e-12)continue;
                            Point a=edge[j]-edge[j-1],b=edge[j+1]-edge[j];
                            if(a.norm()<1.e-6||b.norm()<1.e-6)continue;
                            if(a.normalized().dot(b.normalized())<cutoff ||
                              (a.z()*b.z()<0 && std::min(std::abs(a.z()),std::abs(b.z()))>1.e-5))
                                (*folds)[k].push_back({peak.from,peak.to});
                            break;
                        }
                    }
                }
            }
            guides[k].front().advanceToNext=[&,k](const Point& p,const std::string& role)->Point{
                if(!p.allFinite())throw std::runtime_error("Invalid advance point");
                const Key key{p.x(),p.y(),p.z(),Walls::track(role)};
                auto& cache=memo[k];
                if(auto it=cache.find(key);it!=cache.end())return it->second;
                Point n=sections[k].normal(p);
                Point q=walls[k].match(walls[k+1],p,role);
                Point step=n.dot(q-p)*n;
                cache.emplace(key,step);return step;
            };
        }
        auto receive=[&](size_t k,const Move& patch,Move& receiver){
            walls[k-1].receive(walls[receiver.role=="partial"?k-1:k],patch,receiver);
        };
        const auto originals=moves;
        Job bracedRoutes;
        BraceLimits bounds;
        // Prescribed curves return from improvePeaks before reading
        // brace limits. finishBraced can use its own routed fulls.
        if(bracing && !placementCurves){
            bracedRoutes=job;
            auto baseline=moves;
            routeBracedFull(*bracing,columns,sections,input,bracedRoutes,baseline,originals);
            bounds=braceLimits(bracedRoutes);
        }
        Move bed{{},"bed",0};
        for(const auto& p:job.front().back().points)
            bed.targets.push_back({p,sections.front().normal(p),target,w,"outer"});
        if(bed.targets.size()<2 || sections.front().facets.empty())throw std::runtime_error("Unmeasurable bottom");
        std::cout<<"Bottom faces "<<sections.front().facets.size()<<std::endl;
        std::vector<seamCourses::WalkDip> dipsToCheck;
        seamCourses::improvePeaks(job,moves,guides,guides.size(),settings.LayerSpacing,
                                  print.ResampleLength,print.InnerResampleLength,
                                  false,nullptr,false,frontiers,true,receive,&bed,&sections.front().facets,&dipsToCheck,checkRays,bracing?&bounds:nullptr,placementCurves.has_value());
        if(bracing && !placementCurves)std::erase_if(dipsToCheck,[&](const auto& dip){
            return dip.recovery>bounds.at(dip.interval)[dip.reverse?1:0];
        });
        if(placementCurves || (frontiers && frontiers->drawing.complete())){
            for(const auto& m:moves)for(const auto& t:m.targets)
                if(!std::isfinite(t.height)||t.height<=0||!t.p.allFinite()||
                   !t.axis.allFinite()||std::abs(t.axis.norm()-1.)>1e-6)
                    throw std::runtime_error("Invalid target in drawn preview");
        }else{
            size_t k=0, refined=0;
            for (size_t i=0;checkRays && i<moves.size();++i) {
                if (moves[i].role=="lower") {++k; continue;}
                if (i==0 || i+1>=moves.size() || moves[i-1].role!="lower" || moves[i+1].role!="lower") continue;
                Move baseline=originals.at(k), savedPath=moves[i], savedUpper=moves[i+1];
                baseline.layer=savedUpper.layer;
                const auto match=[&](const Move& patch,Move& receiver){receive(k+1,patch,receiver);};
                const auto project=[&](const Target& from,const Target& to) {
                    const int side=Walls::track(from.role);
                    const size_t edge=walls[k].owner(side,from.p-from.height*from.axis);
                    return (to.p-Walls::closest(walls[k].edges[side][edge],to.p)).dot(to.axis);
                };
                refine(moves[i-1],moves[i],moves[i+1],baseline,settings.LayerSpacing,
                       print.InnerResampleLength,print.ResampleLength,match,project);
                const auto& tuned=moves[i];
                const bool valid=std::all_of(tuned.targets.begin(),tuned.targets.end(),[&](const Target& p) {
                    const double floorHeight=seamCourses::besideTurn(tuned,p.p,w)?target-allowance:target;
                    return p.height>=floorHeight-1e-7 && p.height<=2*target+1e-7;
                });
                if (!valid) {
                    moves[i]=std::move(savedPath);
                    moves[i+1]=std::move(savedUpper);
                    continue;
                }
                bool changed=false;
                for (size_t j=0;j<tuned.targets.size();++j)
                    changed|=(tuned.targets[j].p-savedPath.targets[j].p).norm()>1e-7;
                if (!changed) continue;
                ++refined;
                job[i+1]=seamCourses::sampledCourse(tuned);
                if (frontiers && !frontiers->levels.empty()) {
                    const RouteMeasure rim(job[i].back().points);
                    const auto tips=seamCourses::wallReturnTips(tuned,rim);
                    auto& accepted=frontiers->levels.front().accepted[k+1];
                    for (int arm=0;arm<2;++arm) accepted[arm]=tips[arm];
                }
            }
            if(frontiers && !frontiers->drawing.complete() && !frontiers->levels.empty())
                recoverWalks(dipsToCheck,job,moves,originals,walls,guides,bed,sections.front().facets,
                             target,print.InnerResampleLength,print.ResampleLength,*frontiers,checkRays);
            // Veto a failed interval as a unit. Keep the original receiver when
            // a partial still misses the deposited centre after seam correction.
            size_t interval=0,veto=0;
            for(size_t i=0;i<moves.size();){
                const size_t first=i;
                while(i<moves.size() && moves[i].role=="partial")++i;
                if(i>=moves.size() || moves[i].role!="lower")throw std::runtime_error("Missing scheduled receiver");
                if(checkRays && i>first){
                    bool safe=true;
                    for(size_t j=first;j<i && safe;++j){
                        const auto support=j?seamCourses::BeadFootprintSupport(moves[j-1]):
                                             seamCourses::BeadFootprintSupport(sections.front().facets);
                        for(const auto& t:moves[j].targets)
                            if(!std::isfinite(t.height)||!t.p.allFinite()||!t.axis.allFinite()||
                               !std::isfinite(support.distance(t.p,t.axis,2*t.height+target,nullptr,t.height))){safe=false;break;}
                        const seamCourses::BeadFootprintSupport patch(moves[j]);
                        for(const auto& t:originals.at(interval).targets){
                            double bound=seamCourses::clearanceAt(moves[j],t,target,j==first?allowance:0.);
                            if(patch.tree.distance(t.p,t.axis,bound)<bound-1.e-7){safe=false;break;}
                        }
                    }
                    if(!safe){
                        ++veto;
                        moves[i]=originals.at(interval);
                        moves.erase(moves.begin()+first,moves.begin()+i);
                        job.erase(job.begin()+first+1,job.begin()+i+1);
                        if(frontiers)for(auto& l:frontiers->levels)if(l.accepted.size()>interval+1)l.accepted[interval+1]={};
                        i=first;
                    }
                }
                ++interval;++i;
            }
            for(size_t i=0;i<moves.size();++i)moves[i].layer=int(i);
            if(checkRays)std::cout<<"Post-correction vetoes "<<veto<<std::endl;
            size_t checked=0,protectedCount=0;const Move* firstPatch=nullptr;
            for(auto& m:moves){
                if(m.role=="partial"&&!firstPatch)firstPatch=&m;
                if(m.targets.empty())throw std::runtime_error("No measurable deposited targets");
                for(size_t j=0;j<m.targets.size();++j){
                    const auto& t=m.targets[j];
                    if(!std::isfinite(t.height)||t.height<target-allowance-1e-7||!t.p.allFinite()||
                       !t.axis.allFinite()||std::abs(t.axis.norm()-1.)>1e-6 ||
                       (m.role=="partial" && t.height>2*target+1e-7))
                        throw std::runtime_error("Infeasible or unmeasured deposit");
                    if(m.role=="lower"){
                        const auto& original=originals.at(checked).targets.at(j);
                        const double minGap=firstPatch?seamCourses::clearanceAt(*firstPatch,original,target,allowance):std::min(original.height,target);
                        if(t.height<minGap-1e-7)throw std::runtime_error("Receiver below local floor");
                        if(original.height<=2*target+1.e-7&&minGap==original.height){
                            ++protectedCount;
                            if(std::abs(t.height-original.height)>1.e-7)throw std::runtime_error("Protected receiver changed");
                        }
                    }
                }
                if(m.role=="lower"){++checked;firstPatch=nullptr;}
            }
            if(checked!=originals.size())throw std::runtime_error("Missing full courses");
            std::cout<<"Protected scheduled targets "<<protectedCount<<" first move "<<moves.front().role<<std::endl;
            if(checkRays)std::cout << "Bounded lateral refinements: " << refined << std::endl;
        }
        timing.step("wall_frontiers");
        if(bracing)finishBraced(*bracing,columns,sections,input,job,moves,originals,bracedRoutes,[&](size_t row){
            if(!frontiers)return;
            for(auto& l:frontiers->levels)if(row<l.accepted.size())l.accepted[row]={};
            if(frontiers->drawing.complete())frontiers->skipped.push_back(row);
        },checkRays,frontiers,railSchedule);
    }
    {
        timing.step("brace_and_partial");
        if(featureField && bracing && preview)
            *featureField=bodyFaceLabel(op,selected,sections,moves,columns,input,*bracing,anchor,featureChart,featureMap,innerFace);
    }
    timing.step("ownership_charts");
    // Compare like passes. The outer wall returns in the opposite direction
    // to the inner, so a full exit is not a reference for the next entry.
    size_t fullIndex=0;
    for(const auto& m:moves){
        const auto& ts=m.targets;
        const size_t ref=fullIndex+(m.role=="lower");
        if(ts.size()<2 || ts.front().role!="inner" || ref>=guides.size())
            throw std::runtime_error("Missing inner wall entry");
        const auto& wall=guides[ref];
        double score[2]={},length[2]={};
        for(size_t j=1;j<ts.size();++j){
            const auto& t=ts[j];
            if(t.role=="wall_return"||t.role=="brace"||t.role=="brace_partial")continue;
            const int side=Walls::track(t.role);
            const Line& rim=side?wall.back().points:wall.front().points;
            const Point mid=.5*(ts[j-1].p+t.p);
            const Point d=t.p-ts[j-1].p;
            double best=1.e100,along=0.;
            for(size_t q=1;q<rim.size();++q){
                Point edge=rim[q]-rim[q-1],to=mid-rim[q-1];
                double sq=edge.squaredNorm();if(sq<1.e-16)continue;
                double dist=(to-edge*std::clamp(to.dot(edge)/sq,0.,1.)).squaredNorm();
                if(dist<best){best=dist;along=d.dot(edge)/std::sqrt(sq);}
            }
            score[side]+=side?-along:along;length[side]+=d.norm();
        }
        for(int side=0;side<2;++side)if(!(length[side]>0 && score[side]>0))
            throw std::runtime_error("Wall winding reversal on course "+std::to_string(m.layer));
        if(m.role=="lower")++fullIndex;
    }
    std::cout<<"Consistent inner and outer winding on "<<moves.size()<<" courses"<<std::endl;
    if(!checkRays){
        for(auto& m:moves)m.matchedHeight=true;
        std::cout<<"Projected heights only | bead support and clearance unchecked"<<std::endl;
        return;
    }
    // Independently inspect the finished bead geometry. Include the full
    // supporting layer and every partial deposited above it in this gap.
    std::vector<seamCourses::BeadFootprintSupport> below;
    below.emplace_back(sections.front().facets);
    size_t partialMissing=0,partialSeam=0,fullMissing=0,fullSeam=0;
    size_t lateralTotal=0,lateralMisses=0;
    for (auto& move:moves) {
        move.matchedHeight=true;
        if (move.role=="partial" && !below.empty()) {
            const bool brace=!move.targets.empty()&&move.targets.front().role=="brace_partial";
            const auto coverage=seamCourses::lateralSupport(move,brace?below.front():below.back(),settings.LayerSpacing,
                                                           std::min(print.InnerResampleLength,print.ResampleLength));
            lateralTotal+=coverage.probes;lateralMisses+=coverage.uncovered;
            move.localReview="Lateral probes with no bead hit: "+std::to_string(coverage.uncovered)+
                             " / "+std::to_string(coverage.probes);
        }
        for (size_t j=0;j<move.targets.size();++j) {
            const auto& target=move.targets[j];
            bool seam=false,found=false;
            for (const auto& support:below)
                found |= std::isfinite(support.tree.distance(target.p,target.axis,1e6));

            if (!found) {
                for (const auto& support:below) {
                    bool lip=false;
                    support.distance(target.p,target.axis,1e6,&lip,target.height);
                    seam|=lip;
                }
                if (seam) {
                    if (move.role=="partial") ++partialSeam; else ++fullSeam;
                } else {
                    move.unsupported.push_back(j);
                    if (move.role=="partial") ++partialMissing; else ++fullMissing;
                }
            }
        }
        std::sort(move.unsupported.begin(),move.unsupported.end());
        move.unsupported.erase(std::unique(move.unsupported.begin(),move.unsupported.end()),move.unsupported.end());
        if (move.role=="lower") below.clear();
        below.emplace_back(move);
    }
    std::cout << "Installed partial footprint: " << lateralMisses << "/" << lateralTotal << " probes without a hit" << std::endl;
    std::cout << "Unsupported bead centre rays: " << fullMissing << " full, " << partialMissing
              << " partial | seam-edge recoveries: " << fullSeam << " full, " << partialSeam
              << " partial" << std::endl;
    if(partialMissing && !(preview && (bracing || (frontiers && frontiers->drawing.complete()))))throw std::runtime_error("Unverified partial support");
    if (!preview && (fullMissing || partialMissing))
        throw std::runtime_error("Unsupported wall targets. Inspect the preview.");
}
}
