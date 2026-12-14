#pragma once
#include "CentralBearingSupport.h"
// Evaluate actual deposited targets on a bounded set of legal, whole-brace bays.
// An empty guide list leaves the full interval at its original measured heights.
struct BandOption {
    std::vector<size_t> guides;
    std::shared_ptr<NestedDeposit> nested;
    double supportAlignment=0.;
    // Number of physical brace mouths reached on each walk away from the seam.
    // The guide ID is an authoring index and need not increase along a wall.
    std::array<size_t,2> reach{};
    size_t notchDeficit=0;
    long long uncoveredMicrons=0,partialUncovered=0;
    double squaredError=0.,length=0.;
    double splitGain=0.;
    size_t drawnPenalty=0;
    double fullMinimum=1.e100,minimum=1.e100,frontierDistance=0.;

    template<class Height>
    void measurePath(const Move& move,bool full,Height heightAt){
        // Integrate the square of the linear height interpolant on each
        // physical extrusion edge. A new call starts an independent curve.
        double previous=0.;
        for(size_t i=0;i<move.targets.size();++i){
            const auto& t=move.targets[i];
            const double height=heightAt(t);
            if(!std::isfinite(height)||height<=0.)throw std::runtime_error("Invalid terminal print height");
            minimum=std::min(minimum,height);
            if(full)fullMinimum=std::min(fullMinimum,height);
            const double error=height-1.35;
            if(i){
                const double d=(t.p-move.targets[i-1].p).norm();
                length+=d;
                squaredError+=d*(previous*previous+previous*error+error*error)/3.;
            }
            previous=error;
        }
    }
    void measurePath(const Move& move,bool full){
        measurePath(move,full,[](const Target& t){return t.height;});
    }
};
#include "StaggerRuns.h"

// A uniform XY grid narrows the deposited-segment distance query. The final
// predicate is exactly the 3D swept-radius test used for receiver heights.
class BandFootprint {
    const Move& path;
    double cell=1.;
    std::map<std::pair<int,int>,std::vector<size_t>> grid;
    int key(double x)const{return int(std::floor(x/cell));}
public:
    explicit BandFootprint(const Move& m):path(m){
        for(const auto& t:m.targets)cell=std::max(cell,2*t.width);
        for(size_t j=1;j<m.targets.size();++j){
            const Point& a=m.targets[j-1].p;const auto& b=m.targets[j];
            double r=.5*b.width+1.e-4;
            for(int x=key(std::min(a.x(),b.p.x())-r);x<=key(std::max(a.x(),b.p.x())+r);++x)
                for(int y=key(std::min(a.y(),b.p.y())-r);y<=key(std::max(a.y(),b.p.y())+r);++y)
                    grid[{x,y}].push_back(j);
        }
    }
    bool hits(const Point& p)const{
        const auto it=grid.find({key(p.x()),key(p.y())});if(it==grid.end())return false;
        for(auto j:it->second){
            const auto& a=path.targets[j-1];const auto& b=path.targets[j];
            const Point e=b.p-a.p;const double f=std::clamp((p-a.p).dot(e)/std::max(1.e-16,e.squaredNorm()),0.,1.);
            if((p-a.p-f*e).squaredNorm()<=.25*b.width*b.width+1.e-8)return true;
        }
        return false;
    }
};

inline std::vector<BandOption> bandOptions(const Move& full,const Move& original,const std::vector<Move>& moves,
        size_t begin,size_t n,const Section& sec,const Section& prev,const Course& chart,const Course& raw,
        const zTsIO::SlicerUSDInput& input,const domain::RayTree* support,const Course* lowerChart,const Course* lowerRaw,
        const domain::RayTree* webBase,const domain::RayTree& prior,bool manual){
    std::vector<BandOption> options(1);
    options[0].measurePath(full,true);
    const auto fullMisses=webBase?centralMisses(full,*webBase):std::vector<CentralProbe>{};
    options[0].uncoveredMicrons=std::llround(1000.*missingLength(fullMisses));
    const bool curveDriven=std::any_of(chart.begin(),chart.end(),[](const Stroke& s){return s.drawnLevel!=0;});
    if(manual&&!n&&!curveDriven)return options;
    const size_t passes=1;
    const double floor=input.Settings.LayerSpacing;
    struct Candidate{Bay bay;double distance;};
    std::vector<Candidate> candidates;
    const RouteMeasure rim(chart.front().points);
    std::vector<std::pair<double,double>> reaches;
    for(size_t i=0;i<n;++i){
        const auto& ts=moves[begin+i].targets;size_t a=0,b=ts.size()-1;
        while(a+1<ts.size()&&ts[a+1].role=="inner")++a;
        while(b>0&&ts[b].role=="inner")--b;
        double left=rim.nearest(braceChartPoint(sec,ts[a].p)),right=rim.nearest(braceChartPoint(sec,ts[b].p));
        reaches.push_back(std::minmax(left,right));
    }
    std::vector<std::pair<double,double>> mouthStations(chart.size());
    std::vector<double> orderedMouths;
    for(size_t b=1;b+1<chart.size();++b){
        const auto& line=chart[b].points;
        if(line.size()<2)throw std::runtime_error("Missing brace endpoints");
        const double a=rim.nearest(line.front()),z=rim.nearest(line.back());
        mouthStations[b]={std::min(a,z),std::max(a,z)};
        orderedMouths.push_back(a);
        orderedMouths.push_back(z);
    }
    std::sort(orderedMouths.begin(),orderedMouths.end());
    for(size_t b=1;b+1<chart.size();++b){
        try{
            if(curveDriven && !chart[b].drawnLevel)continue;
            const auto lanes=terminalLanes(chart,b,input.Settings.OverlapWidth);
            double distance=0.;
            for(const auto& r:reaches)distance+=std::abs(lanes[0].a-r.first)+std::abs(lanes[0].b-r.second);
            candidates.push_back({{b,lanes[0].a,lanes[0].b,bay(chart,raw,lanes,chart[b].receiving)},distance});
        }catch(const std::runtime_error&){continue;}
    }
    std::stable_sort(candidates.begin(),candidates.end(),[](const Candidate& a,const Candidate& b){return a.distance<b.distance;});
    // Bound work even for imported models with many braces. The v2 example
    // has five, so every terminal receives an explicit measurement.
    if(candidates.size()>12)candidates.resize(12);
    std::map<size_t,BaySamples> measured;
    for(const auto& candidate:candidates){
        try{
            const auto& choice=candidate.bay;
            const auto& samples=measured.emplace(choice.guide,measureBay(choice.path,sec,prev,original,input)).first->second;
            if(curveDriven && chart[choice.guide].drawnLevel!=1)continue;
            const bool carriesWeb=webBase&&std::any_of(choice.path.begin(),choice.path.end(),[](const Stroke& s){return s.receiving;});
            std::optional<Course> bearing;
            auto evaluate=[&](double alignment)->std::optional<BandOption>{
                BandOption option;option.guides.assign(passes,choice.guide);
                const auto [left,right]=mouthStations[choice.guide];
                option.reach[0]=std::upper_bound(orderedMouths.begin(),orderedMouths.end(),left+1.e-7)-orderedMouths.begin();
                option.reach[1]=orderedMouths.end()-std::lower_bound(orderedMouths.begin(),orderedMouths.end(),right-1.e-7);
                option.frontierDistance=candidate.distance/(passes*rim.total());
                std::vector<Move> footprints;
                auto remaining=fullMisses;
                double partialMissing=0.;
                std::vector<domain::RayTree> earlierPartialRoofs;
                for(size_t pass=1;pass<=passes;++pass){
                    Move patch;
                    auto upper=depositTerminal(patch,choice,samples,full,input,footprints,pass,passes,floor,
                                              alignment?&*bearing:nullptr,alignment);
                    for(const auto& t:patch.targets){
                        if(support&&(support->nodes.empty()||!std::isfinite(support->distance(t.p,t.axis,2*t.height+floor))))
                            return std::nullopt;
                    }
                    option.measurePath(patch,false);
                    if(webBase){
                        auto missed=centralMisses(patch,*webBase);
                        for(const auto& earlier:earlierPartialRoofs)removeSupported(missed,earlier);
                        partialMissing+=missingLength(missed);
                        if(!remaining.empty()||pass<passes){
                            domain::RayTree roof(beadSurface(patch,true));
                            removeSupported(remaining,roof);
                            if(pass<passes)earlierPartialRoofs.push_back(std::move(roof));
                        }
                    }
                    footprints.push_back(std::move(upper));
                }
                std::vector<BandFootprint> masks;
                for(const auto& f:footprints)masks.emplace_back(f);
                option.measurePath(full,true,[&](const Target& t){
                    double height=t.height;
                    for(size_t j=0;j<masks.size();++j)if(masks[j].hits(t.p))height=t.height-rise(t.height,j+1,passes,floor);
                    return height;
                });
                option.supportAlignment=alignment;
                option.uncoveredMicrons=std::llround(1000.*missingLength(remaining));
                option.partialUncovered=std::llround(1000.*partialMissing);
                return option;
            };
            for(double fraction:{0.,.5,.8}){
                if(fraction){
                    if((!support&&!carriesWeb)||!lowerChart||!lowerRaw)break;
                    if(!bearing)bearing=mappedBearing(*lowerChart,*lowerRaw,prev,choice,input.Settings.OverlapWidth);
                }
                auto option=evaluate(fraction);
                if(option){
                    const bool complete=!carriesWeb||(option->uncoveredMicrons==0&&option->partialUncovered==0);
                    options.push_back(std::move(*option));
                    if(complete)break;
                }
            }
        }catch(const std::runtime_error&){continue;}
    }
    // Test two complete nested bays even when the upstream wall heuristic
    // asked for a single midpoint. Both mouth stations must enclose the
    // shorter bay in the material printed from the common seam.
    auto seamGap=[&](const Target& t){return prior.distance(t.p,t.axis,std::max(8.,8.*floor));};
    if(std::min(seamGap(full.targets.front()),seamGap(full.targets.back()))>=3.*floor-1.e-6){
        for(const auto& far:candidates)for(const auto& near:candidates)for(bool nearFirst:{false,true}){
            const auto& a=far.bay;const auto& b=near.bay;
            if(curveDriven && (chart[a.guide].drawnLevel!=1||chart[b.guide].drawnLevel!=2))continue;
            if(a.a<=b.a||a.b>=b.b||!measured.count(a.guide)||!measured.count(b.guide))continue;
            auto pair=staggeredOrder(a,measured.at(a.guide),b,measured.at(b.guide),full,input,prior,nearFirst);
            if(!pair && curveDriven && lowerChart && lowerRaw){
                try{
                    const auto farBearing=mappedBearing(*lowerChart,*lowerRaw,prev,a,input.Settings.OverlapWidth);
                    const auto nearBearing=mappedBearing(*lowerChart,*lowerRaw,prev,b,input.Settings.OverlapWidth);
                    pair=staggeredOrder(a,measured.at(a.guide),b,measured.at(b.guide),full,input,prior,
                                        nearFirst,&farBearing,&nearBearing);
                }catch(const std::runtime_error&){
                    // Different cut topology precludes interpolation along homologous strokes.
                }
            }
            if(!pair)continue;
            BandOption option;option.guides={a.guide,b.guide};
            option.frontierDistance=far.distance/(std::max(size_t(1),n)*rim.total());
            const auto [left,right]=mouthStations[a.guide];
            option.reach[0]=std::upper_bound(orderedMouths.begin(),orderedMouths.end(),left+1.e-7)-orderedMouths.begin();
            option.reach[1]=orderedMouths.end()-std::lower_bound(orderedMouths.begin(),orderedMouths.end(),right-1.e-7);
            option.measurePath(pair->far,false);option.measurePath(pair->near,false);option.measurePath(pair->receiver,true);
            if(option.minimum<floor-1.e-6)continue;
            // Prioritize useful triple coverage in the shared wall band.
            // Every candidate here has already passed actual deposition checks.
            // Use native arclength so adding TCPs cannot increase the benefit.
            const Target* last=nullptr;
            for(const auto& stroke:measured.at(b.guide).strokes)for(const auto& t:stroke){
                if(last&&(t.role=="inner"||t.role=="outer")){
                    const double h=.5*(t.height+last->height);
                    if(h>=3.*floor-1.e-6 && h/2.>1.7){
                        const double two=h/2.-1.35,three=h/3.-1.35;
                        option.splitGain+=(t.p-last->p).norm()*std::max(0.,two*two-three*three);
                    }
                }
                last=&t;
            }
            if(webBase){
                auto remaining=fullMisses;
                const domain::RayTree farRoof(beadSurface(pair->far,true)),nearRoof(beadSurface(pair->near,true));
                removeSupported(remaining,farRoof);removeSupported(remaining,nearRoof);
                option.uncoveredMicrons=std::llround(1000.*missingLength(remaining));
                const Move& first=nearFirst?pair->near:pair->far;
                const Move& second=nearFirst?pair->far:pair->near;
                auto laterMisses=centralMisses(second,*webBase);removeSupported(laterMisses,nearFirst?nearRoof:farRoof);
                option.partialUncovered=std::llround(1000.*(missingLength(centralMisses(first,*webBase))+missingLength(laterMisses)));
            }
            option.nested=std::make_shared<NestedDeposit>(std::move(*pair));
            options.push_back(std::move(option));
        }
    }
    // Both automatic methods protect the native full floor and prefer two
    // feasible passes; an interval may keep its uninserted full course.
    const double fullFloor=std::min(floor,options[0].fullMinimum);
    double bestMinimum=options[0].minimum;
    for(const auto& opt:options)if(opt.fullMinimum>=fullFloor-1.e-7)bestMinimum=std::max(bestMinimum,opt.minimum);
    const double localFloor=std::min(floor,bestMinimum);
    options.erase(std::remove_if(options.begin(),options.end(),[&](const BandOption& opt){
        return opt.fullMinimum<fullFloor-1.e-7||opt.minimum<localFloor-1.e-7;
    }),options.end());
    if(manual&&n){
        // Preserve the user's outer reach while allowing the independently
        // selected shorter return. Keep alternatives for consecutive runs.
        std::vector<double> distances;
        for(const auto& v:options)if(!v.guides.empty())distances.push_back(v.frontierDistance);
        std::sort(distances.begin(),distances.end());
        distances.erase(std::unique(distances.begin(),distances.end()),distances.end());
        for(auto& v:options)v.drawnPenalty=v.guides.empty()?distances.size()+1:
            size_t(std::lower_bound(distances.begin(),distances.end(),v.frontierDistance)-distances.begin());
    }
    return options;
}

// Determine the original, unconstrained RMSE footprint before adding
// continuity constraints. Preserve its active intervals and close a missing
// middle interval when an admissible complete bay exists. This prevents
// hiding a one-layer hole by deleting an otherwise printable neighbour.
inline void preservePartialRuns(std::vector<std::vector<BandOption>>& table){
    if(table.empty())return;
    std::vector<BandOption> intended(table.size());
    double ratio=0.;
    for(size_t step=0;step<24;++step){
        double error=0.,length=0.;
        for(size_t i=0;i<table.size();++i){
            auto cost=[ratio](const BandOption& v){return v.squaredError-ratio*v.length;};
            const auto& row=table[i];
            const auto best=std::min_element(row.begin(),row.end(),[&](const auto& a,const auto& b){return cost(a)<cost(b);});
            intended[i]=*best;error+=best->squaredError;length+=best->length;
        }
        if(!(length>0.))throw std::runtime_error("Empty RMSE route");
        const double next=error/length;
        if(std::abs(next-ratio)<1.e-12)break;
        ratio=next;
    }
    std::vector<size_t> levels;
    std::vector<std::array<size_t,2>> reach(table.size(),{0,0});
    for(const auto& v:intended)levels.push_back(v.guides.size());
    for(size_t i=1;i+1<table.size();++i){
        const size_t common=std::min(intended[i-1].guides.size(),intended[i+1].guides.size());
        levels[i]=std::max(levels[i],common);
        if(!common)continue;
        for(size_t arm=0;arm<2;++arm){
            const size_t shared=std::min(intended[i-1].reach[arm],intended[i+1].reach[arm]);
            if(intended[i].reach[arm]>=shared)continue;
            for(size_t j=i-1;j<=i+1;++j)reach[j][arm]=std::max(reach[j][arm],shared);
        }
    }
    for(size_t i=0;i<table.size();++i){
        auto& row=table[i];
        size_t available=0;
        for(const auto& v:row)available=std::max(available,v.guides.size());
        if(available<levels[i])
            std::cout<<"No admissible partial at requested level on full interval "<<i+1<<std::endl;
        const size_t keep=std::min({size_t(1),levels[i],available});
        row.erase(std::remove_if(row.begin(),row.end(),[keep](const auto& v){return v.guides.size()<keep;}),row.end());
        for(auto& v:row)for(size_t arm=0;arm<2;++arm)
            if(v.reach[arm]<reach[i][arm])v.notchDeficit+=reach[i][arm]-v.reach[arm];
    }
}

inline void planBand(Job& job,std::vector<Move>& moves,const std::vector<Move>& originals,
        const std::vector<Section>& sections,const Job& tracks,const Job& chartFull,
        const zTsIO::SlicerUSDInput& input,bool manual,std::set<size_t>& installed,const std::function<void(size_t)>& drop){
    if(moves.empty())return;
    std::vector<std::vector<BandOption>> table;
    std::vector<size_t> fullIndices;
    for(size_t i=0;i<moves.size();){
        const size_t begin=i;
        while(i<moves.size()&&moves[i].role=="partial")++i;
        if(i==moves.size()||moves[i].role!="lower")throw std::runtime_error("Missing band receiver");
        const size_t row=table.size();
        std::optional<domain::RayTree> support;
        const bool hasWeb=std::any_of(moves[i].targets.begin(),moves[i].targets.end(),[](const Target& t){return t.supportsTop;});
        if(row)support.emplace(beadSurface(moves[fullIndices.back()],true));
        else support.emplace(sections.front().facets);
        table.push_back(bandOptions(moves[i],originals.at(row),moves,begin,i-begin,
            sections.at(row+1),sections.at(row),tracks.at(row),chartFull.at(row),input,begin==i?&*support:nullptr,
            row?&tracks[row-1]:nullptr,row?&chartFull[row-1]:nullptr,hasWeb?&*support:nullptr,*support,manual));
        fullIndices.push_back(i++);
    }
    if(!manual)preservePartialRuns(table);
    const auto picked=staggerRuns(table);
    if(picked.size()!=table.size())throw std::runtime_error("No consecutive schedule of printable brace returns at this spacing");
    for(size_t start=0;start<picked.size();){
        const auto& guides=table[start][picked[start]].guides;
        size_t end=start+1;
        while(end<picked.size()&&table[end][picked[end]].guides==guides)++end;
        std::cout<<"Body intervals "<<start+1<<"-"<<end<<" | returns from seam";
        for(auto guide:guides)std::cout<<" "<<guide;
        if(guides.empty())std::cout<<" none";
        std::cout<<std::endl;start=end;
    }
    Job result{std::move(job.front())};std::vector<Move> paths;
    double squaredError=0.,length=0.;size_t removed=0,added=0;
    long long fullMissed=0,partialMissed=0;
    for(size_t row=0;row<picked.size();++row){
        const size_t full=fullIndices[row],begin=row?fullIndices[row-1]+1:0;
        const auto& choice=table[row][picked[row]];
        if(choice.nested){
            installed.insert(row);moves[full]=std::move(choice.nested->receiver);
        }
        for(size_t k=0;k<choice.guides.size();++k){
            const size_t reach=choice.nested&&choice.nested->nearFirst?1-k:k;
            Move patch=choice.nested?std::move(reach?choice.nested->near:choice.nested->far):
                       begin+k<full?std::move(moves[begin+k]):Move{{},"partial",0};
            patch.role="partial";
            patch.braceReachLevel=int(reach+1);
            patch.supportAlignment=choice.supportAlignment;patch.terminalBrace=int(choice.guides[reach]);patch.layer=int(paths.size());
            if(choice.nested)result.push_back(seamCourses::sampledCourse(patch));else result.emplace_back();
            paths.push_back(std::move(patch));
        }
        if(begin<full&&choice.guides.empty()){drop(row+1);++removed;}
        if(begin==full&&!choice.guides.empty())++added;
        moves[full].layer=int(paths.size());paths.push_back(std::move(moves[full]));
        result.push_back(std::move(job[full+1]));
        squaredError+=choice.squaredError;length+=choice.length;
        fullMissed+=choice.uncoveredMicrons;partialMissed+=choice.partialUncovered;
    }
    moves.swap(paths);job.swap(result);
    if(fullMissed||partialMissed)std::cout<<"Computed web center contact, estimated uncovered full / partial mm "<<fullMissed*.001<<" / "<<partialMissed*.001<<std::endl;
    std::cout<<"Length-weighted RMSE plan "<<std::sqrt(squaredError/length)<<" mm over "<<length<<" mm; removed "<<removed<<" intervals, added "<<added<<std::endl;
}
