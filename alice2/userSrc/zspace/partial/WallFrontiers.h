#pragma once

// Columns follow matching wall edges from bottom to top. Each sample is
// the limiting gap across the two print tracks, in model units.
struct WallGapSample {
    Point position;
    double gap,inner,outer;
    Point lower=Point::Zero();
};

using WallReach = std::array<double, 2>;

struct WallFrontier {
    std::vector<WallReach> preferred;
    std::vector<std::array<std::optional<Point>, 2>> planned;
    std::vector<std::array<std::optional<Point>, 2>> accepted;
};

#include "FrontierDrawing.h"
struct WallFrontierPreview {
    FrontierDrawing drawing;
    std::vector<size_t> skipped;
    std::vector<Line> chartRims;
    Rings drawnBodyAxes; // Actual body return axes at the cap, far then near.
    std::vector<std::array<double,2>> supportStations; // Positive left/right reach on each displayed rim.
    std::vector<size_t> railColumns;
    std::vector<WallReach> lipOffsets;
    std::vector<std::vector<double>> braceStations;
    double smooth=0.;   // label 0..100 mapped to 0..1
    double allowance=0.; // mm below nominal, only near a first-level return
    std::vector<std::vector<WallGapSample>> height;
    std::vector<WallFrontier> levels;

    std::vector<std::pair<int, std::array<Point, 2>>> demandContours;

    bool empty() const { return height.empty(); }
};

void sampleWallGaps(const Job& guides, size_t boundary, double step, WallFrontierPreview& preview) {
    const auto& reference = guides[boundary / 2].front().points;
    std::vector<std::pair<size_t, double>> stations;
    preview.railColumns.clear();
    for (size_t edge = 1; edge < reference.size(); ++edge) {
        preview.railColumns.push_back(stations.size());
        const int count = std::max(1, int(std::ceil((reference[edge] - reference[edge - 1]).norm() / step)));
        for (int column = 0; column < count; ++column)
            stations.emplace_back(edge, double(column) / count);
    }
    if (stations.empty()) return;
    stations.emplace_back(reference.size() - 1, 1.0);
    preview.height.resize(boundary - 1);
    for (size_t k = 1; k < boundary; ++k) {
        const auto& previous = guides[k - 1];
        const auto& current = guides[k];
        for (auto [edge, fraction] : stations) {
            const auto at = [&](const Stroke& stroke) -> Point {
                if (stroke.station) return stroke.station(edge - 1, fraction);
                return blend(stroke.points[edge - 1], stroke.points[edge], fraction);
            };
            const Point inner = at(current.front());
            const Point outer = at(current.back());
            const auto gap = [&](const Point& p, const std::string& role) {
                if (current.front().previousGap) return current.front().previousGap(p,role);
                return layerAdvance(p, current, previous, role, true).norm();
            };
            const double innerGap = gap(inner, "inner"), outerGap = gap(outer, "outer");
            const double h = std::isfinite(innerGap) && std::isfinite(outerGap) ?
                             std::min(innerGap, outerGap) : std::numeric_limits<double>::quiet_NaN();
            preview.height[k - 1].push_back({blend(at(previous.back()), outer, .5), h,innerGap,outerGap,at(previous.back())});
        }
    }
}

// Clip each track's isoline against the other track. Interpolating
// min(inner,outer) instead would miss a change of limiting pass in a face.
template<class Emit>
void wallCrossings(const WallGapSample& a,const WallGapSample& b,double iso,Emit emit){
    for(int side=0;side<2;++side){
        const double x=side?a.outer:a.inner,y=side?b.outer:b.inner;
        if((x>iso)==(y>iso))continue;
        double f=(iso-x)/(y-x);
        double u=side?a.inner:a.outer,v=side?b.inner:b.outer;
        emit(side,f,u+f*(v-u));
    }
}
void traceWallDemand(double nominal, WallFrontierPreview& preview) {
    preview.demandContours.clear();
    if(!(nominal>0))return;
    auto march=[&](const WallGapSample& a,const WallGapSample& b,const WallGapSample& c){
        const WallGapSample* t[]={&a,&b,&c};
        for(auto v:t)if(!std::isfinite(v->gap))return;
        const double high=std::min(std::max({a.inner,b.inner,c.inner}),std::max({a.outer,b.outer,c.outer}));
        for(int pieces=2;pieces*nominal<=high;++pieces){
            const double iso=pieces*nominal+(pieces==2?1.e-7:0.);
            Point ends[2][2];double other[2][2];int n[2]={};
            for(int j=0;j<3;++j){
                auto& x=*t[j];auto& y=*t[(j+1)%3];
                wallCrossings(x,y,iso,[&](int side,double f,double h){
                    ends[side][n[side]]=blend(x.position,y.position,f);
                    other[side][n[side]++]=h;
                });
            }
            for(int side=0;side<2;++side)if(n[side]==2){
                double x=other[side][0],y=other[side][1];
                if(x<iso && y<iso)continue;
                if((x<iso)!=(y<iso))ends[side][x<iso?0:1]=blend(ends[side][0],ends[side][1],(iso-x)/(y-x));
                if((ends[side][0]-ends[side][1]).norm()>1.e-8)
                    preview.demandContours.push_back({pieces-1,{ends[side][0],ends[side][1]}});
            }
        }
    };
    for(size_t k=1;k<preview.height.size();++k){
        auto& a=preview.height[k-1];auto& b=preview.height[k];
        for(size_t j=1;j<a.size();++j){
            march(a[j-1],a[j],b[j]);march(a[j-1],b[j],b[j-1]);
        }
    }
}

Point wallFrontierPoint(const RouteMeasure& rim, double reach, int arm) {
    return rim.sample(arm == 0 ? rim.total() - reach : reach);
}

// Estimate the continuous boundary from the entire stack. Filter in
// normalized arc length so taper does not move a boundary around the wall.
WallFrontier localWallFrontier(const Job& courses, const std::vector<WallReach>& limits,
                             size_t boundary, double target, double width, int level) {
    WallFrontier frontier;
    frontier.preferred.resize(boundary);
    frontier.planned.resize(boundary);
    frontier.accepted.resize(boundary);
    std::vector<double> perimeter(boundary, 0.0);
    for (size_t k = 2; k < boundary; ++k)
        perimeter[k] = RouteMeasure(courses[k - 1].back().points).total();
    const int radius = std::min(int(boundary), std::max(1, int(std::ceil(2 * width / target))));
    for (size_t k = 2; k < boundary; ++k) {
        const RouteMeasure rim(courses[k - 1].back().points);
        for (int arm = 0; arm < 2; ++arm) {
            double estimate = 0, weightSum = 0;
            for (int offset = -radius; offset <= radius; ++offset) {
                const int neighbour = int(k) + offset;
                if (neighbour < 2 || size_t(neighbour) >= boundary) continue;
                const double reach = limits[neighbour][arm];
                if (reach <= 2 * width) continue;
                const double w = radius + 1 - std::abs(offset);
                estimate += w * reach / perimeter[neighbour];
                weightSum += w;
            }
            if (weightSum == 0 || (level > 1 && limits[k][arm] <= 2 * width)) continue;
            const double trend = estimate / weightSum * rim.total();
            frontier.preferred[k][arm] = std::min(trend, limits[k][arm]);
            frontier.planned[k][arm] = wallFrontierPoint(rim, trend, arm);
        }
    }
    return frontier;
}


// Intersect the raw paired isoline with every row, transferring its
// station to the lower pass. Only the first boundary from each seam lip
// belongs to the connected component that the paired path can traverse.
WallFrontier solveFrontier(const Job& courses,const std::vector<WallReach>& bounds,
                           const WallFrontierPreview& field,double target,double width,int level) {
    WallFrontier out;
    size_t n=bounds.size();
    out.preferred.resize(n);out.planned.resize(n);out.accepted.resize(n);
    std::vector<double> length(n);
    std::vector<WallReach> goal(n);
    const double threshold=(level+1)*target+(level==1?1.e-7:0.);
    size_t crossings=0;
    for(size_t k=1;k<n;++k){
        if(std::min(bounds[k][0],bounds[k][1])<=2*width)continue;
        RouteMeasure rim(courses[k-1].back().points);
        length[k]=rim.total();
        const auto& row=field.height.at(k-1);
        goal[k]={length[k],length[k]};
        for(size_t i=1;i<row.size();++i){
            const auto &a=row[i-1],&b=row[i];
            if(!std::isfinite(a.gap)||!std::isfinite(b.gap))continue;
            wallCrossings(a,b,threshold,[&](int,double f,double other){
                if(other<threshold-1.e-9)return;
                double u=rim.nearest(blend(a.lower,b.lower,f));
                int arm=u>length[k]*.5?0:1;
                double reach=arm?u:length[k]-u;
                goal[k][arm]=std::min(goal[k][arm],reach);
            });
        }
        for(int arm=0;arm<2;++arm){
            if(goal[k][arm]<length[k])++crossings;
            goal[k][arm]=std::min(bounds[k][arm],goal[k][arm]);
        }
    }
    std::cout<<"Raw contour crossings "<<crossings<<" level "<<level<<std::endl;
    // Limit how rapidly a frontier can fan out from a short interval.
    // Use wall fractions so taper alone does not move the design boundary.
    // A pair of passes propagates restrictions through each connected run.
    const double design=field.smooth;
    auto envelope=bounds;
    for(int dir:{1,-1})for(size_t j=1;j<n;++j){
        size_t k=dir==1?j:n-j;
        if(!length[k]||(dir<0 && k+1>=n))continue;
        size_t prev=dir==1?k-1:k+1;
        if(!length[prev])continue;
        for(int arm=0;arm<2;++arm){
            double last=envelope[prev][arm]*length[k]/length[prev];
            envelope[k][arm]=std::min(envelope[k][arm],std::max(2*width+1.e-4,last+3*width/(1.+4.*design)));
            goal[k][arm]=std::min(goal[k][arm],envelope[k][arm]);
        }
    }
    // Optimize actual positions on each open 3D rim. The phase of the
    // staggered seam is a coordinate change, not a lateral design offset.
    // For each free station the exact coordinate minimizer is the projection
    // of a weighted point onto its permitted arc. No averaging across gaps.
    std::vector<RouteMeasure> rims;
    for(auto& c:courses)rims.emplace_back(c.back().points);
    for(int arm=0;arm<2;++arm){
        Line x(n,Point::Zero()),data=x;
        for(size_t k=1;k<n;++k)if(length[k]){
            data[k]=wallFrontierPoint(rims[k-1],goal[k][arm],arm);
            x[k]=data[k];
            out.preferred[k][arm]=goal[k][arm];
        }
        const double scale=std::clamp(width/target,1.,8.);
        const double slope=5.*scale*(1.+8.*design),bend=110.*scale*scale*(1.+12.*design);
        const double sigma=scale*(1.+2.5*design);
        // Start with a low-frequency curve so a sharp inward safety bound
        // influences both neighbours even on long runs. Never bridge a hole.
        const int radius=int(std::ceil(3*sigma));
        for(size_t k=1;k<n;++k)if(length[k]){
            Point sum=data[k];double weights=1.;
            for(int dir:{-1,1})for(int step=1;step<=radius;++step){
                int l=int(k)+step*dir;
                if(l<1||l>=int(n)||!length[l])break;
                double w=std::exp(-.5*step*step/(sigma*sigma));
                sum+=data[l]*w;weights+=w;
            }
            double station=rims[k-1].nearest(sum/weights);
            double u=std::clamp(arm?station:length[k]-station,std::min(envelope[k][arm],2*width+1.e-4),envelope[k][arm]);
            out.preferred[k][arm]=u;
            x[k]=wallFrontierPoint(rims[k-1],u,arm);
        }
        // Smooth the full reachable isoline before the constrained iterations.
        // Higher settings preserve its broad trend through local allowed dips.
        for(size_t k=1;k<n;++k)if(length[k])data[k]=blend(data[k],x[k],design);
        for(int sweep=0;sweep<1200;++sweep){
            double residual=0;
            for(size_t j=1;j<n;++j){
                const size_t k=(sweep%2)?n-j:j;
                if(!length[k])continue;
                Point rhs=data[k];double diag=1.;
                if(length[k-1]){rhs+=slope*x[k-1];diag+=slope;}
                if(k+1<n && length[k+1]){rhs+=slope*x[k+1];diag+=slope;}
                for(size_t c=std::max(size_t(1),k-1);c<=k+1 && c+1<n;++c){
                    if(!length[c-1]||!length[c]||!length[c+1])continue;
                    double coeff=c==k?-2.:1.;
                    rhs-=bend*coeff*(x[c-1]-2*x[c]+x[c+1]-coeff*x[k]);
                    diag+=bend*coeff*coeff;
                }
                const Point aim=rhs/diag;
                const double cap=envelope[k][arm],start=std::min(cap,2*width+1.e-4);
                const double lo=arm?start:length[k]-cap,hi=arm?cap:length[k]-start;
                const auto& r=rims[k-1];
                double best=(x[k]-aim).squaredNorm();
                Point next=x[k];
                for(size_t i=1;i<r.at.size() && r.at[i-1]<=hi;++i){
                    if(r.at[i]<lo)continue;
                    const double len=r.at[i]-r.at[i-1];
                    if(len<1e-9)continue;
                    Point dir=(r.pts[i]-r.pts[i-1])/len;
                    double u=std::clamp((aim-r.pts[i-1]).dot(dir)+r.at[i-1],
                                        std::max(lo,r.at[i-1]),std::min(hi,r.at[i]));
                    Point v=r.pts[i-1]+(u-r.at[i-1])*dir;
                    double err=(v-aim).squaredNorm();
                    if(err<best){best=err;next=v;out.preferred[k][arm]=arm?u:length[k]-u;}
                }
                residual=std::max(residual,(next-x[k]).norm());x[k]=next;
            }
            if(residual<1.e-4*target)break;
        }
        for(size_t k=1;k<n;++k)if(length[k])out.planned[k][arm]=x[k];
    }
    return out;
}

struct WallReturnCandidate {
    Move path;
    Move receiver;
    WallReach stations;
    std::array<Point, 2> tips;
    double excess = 0.0;
    double uncoveredFraction = 0.0;
};

std::array<Point, 2> wallReturnTips(const Move& move, const RouteMeasure& rim) {
    std::array<Point, 2> tips{Point::Zero(), Point::Zero()};
    for (size_t j = 1; j < move.targets.size(); ++j) {
        const auto& a = move.targets[j - 1];
        const auto& b = move.targets[j];
        const Target* tip = nullptr;
        if (a.role == "wall_return" && b.role == "outer") tip = &a;
        if (a.role == "outer" && b.role == "wall_return") tip = &a;
        if (!tip) continue;
        const double station = rim.nearest(tip->p);
        tips[station > rim.total() * .5 ? 0 : 1] = tip->p;
    }
    return tips;
}

double receiverExcess(const Move& receiver, double maximum) {
    double error = 0, length = 0;
    for (size_t j = 1; j < receiver.targets.size(); ++j) {
        const auto& a = receiver.targets[j - 1];
        const auto& b = receiver.targets[j];
        const double span = (b.p - a.p).norm();
        error += span * std::max(0.0, b.height - maximum);
        length += span;
    }
    return length > 0 ? error / length : 0;
}

// One candidate per gap is chosen with dynamic programming. A missing pair
// breaks the run. It must never cause us to connect across an empty gap.
std::vector<size_t> selectWallReturns(const std::vector<std::vector<WallReturnCandidate>>& options,
                                     double target, double width, double perimeter) {
    std::vector<size_t> chosen(options.size(), 0);
    std::vector<std::vector<size_t>> parent(options.size());
    std::vector<double> previous;
    for (size_t k = 0; k < options.size(); ++k) {
        const auto& row = options[k];
        if (row.empty()) continue;
        std::vector<double> cost(row.size(), 0.0);
        parent[k].resize(row.size());
        const bool follows = k > 0 && !options[k - 1].empty();
        for (size_t j = 0; j < row.size(); ++j) {
            cost[j] = 3.0 * width * (row[j].excess / target + row[j].uncoveredFraction);
            if (!follows) continue;
            double best = std::numeric_limits<double>::infinity();
            for (size_t i = 0; i < previous.size(); ++i) {
                double transition = previous[i];
                for (int arm = 0; arm < 2; ++arm) {
                    const double shift = perimeter * (row[j].stations[arm] - options[k - 1][i].stations[arm]);
                    transition += .5 * shift * shift / width;
                }
                if (transition < best) {
                    best = transition;
                    parent[k][j] = i;
                }
            }
            cost[j] += best;
        }
        previous.swap(cost);
        if (k + 1 < options.size() && !options[k + 1].empty()) continue;
        size_t winner = std::min_element(previous.begin(), previous.end()) - previous.begin();
        for (size_t rowIndex = k;; --rowIndex) {
            chosen[rowIndex] = winner;
            if (rowIndex == 0 || options[rowIndex - 1].empty()) break;
            winner = parent[rowIndex][winner];
        }
    }
    return chosen;
}
