#pragma once

// Each row contains already measured routes for a full-layer interval.
// Guide 0 means that the particular partial pass is absent. Track the far and
// near passes independently: starting the near pass need not move the far one.
inline std::vector<size_t> staggerRuns(const std::vector<std::vector<BandOption>>& table){
    if(table.empty())return {};
    using Guides=std::array<size_t,2>;
    struct Candidate {
        Guides guides;
        double unsupported;
    };
    std::vector<std::vector<Candidate>> candidates(table.size());
    for(size_t r=0;r<table.size();++r){
        if(table[r].empty())return {};
        for(const auto& option:table[r]){
            if(option.guides.size()>2)
                throw std::runtime_error("Expected at most two staggered brace passes");
            Guides guides{};
            std::copy(option.guides.begin(),option.guides.end(),guides.begin());
            candidates[r].push_back({guides,.001*(option.uncoveredMicrons+.25*option.partialUncovered)});
        }
    }

    struct Node {
        double loss=std::numeric_limits<double>::infinity();
        size_t notch=0,changes=0,parent=0;
        size_t drawn=0;
        double gain=0.;
    };
    auto better=[](const Node& a,const Node& b){
        if(!std::isfinite(b.loss))return true;
        if(a.drawn!=b.drawn)return a.drawn<b.drawn;
        if(std::abs(a.gain-b.gain)>1.e-7)return a.gain>b.gain;
        if(a.notch!=b.notch)return a.notch<b.notch;
        const double tol=1.e-12*(1.+std::max(std::abs(a.loss),std::abs(b.loss)));
        if(std::abs(a.loss-b.loss)>tol)return a.loss<b.loss;
        return a.changes<b.changes;
    };
    struct Plan {
        std::vector<size_t> pick;
        double squared=0.,length=0.,unsupported=0.;
        size_t changes=0;
        double rmse()const{return std::sqrt(squared/length);}
    };
    auto solve=[&](double supportPrice,double changePrice){
        Plan plan;
        double ratio=0.;
        for(int iteration=0;iteration<24;++iteration){
            // Two bits record whether each guide was also present on the
            // preceding row. This gives four states per measured option.
            std::vector<std::vector<Node>> layers(table.size());
            for(size_t r=0;r<table.size();++r){
                auto& row=layers[r];row.resize(4*table[r].size());
                for(size_t j=0;j<table[r].size();++j){
                    const auto& c=candidates[r][j];
                    const auto& option=table[r][j];
                    const double local=option.squaredError+supportPrice*c.unsupported-ratio*option.length;
                    if(!r){
                        // An inactive prefix may end after the first interval.
                        const size_t mask=(c.guides[0]==0)+2*(c.guides[1]==0);
                        row[4*j+mask]={local,option.notchDeficit,0,0,option.drawnPenalty,option.splitGain};
                        continue;
                    }
                    const auto& prev=layers[r-1];
                    for(size_t i=0;i<prev.size();++i){
                        const auto& parent=prev[i];
                        if(!std::isfinite(parent.loss))continue;
                        const auto& last=candidates[r-1][i/4].guides;
                        if(last==c.guides && last[1] &&
                           table[r-1][i/4].nested->nearFirst!=option.nested->nearFirst)continue;
                        const size_t same=(last[0]==c.guides[0])+2*(last[1]==c.guides[1]);
                        const size_t changed=3^same;
                        if(changed & ~(i%4))continue;
                        // A particular two-brace combination must also be
                        // printable on consecutive intervals as a pair.
                        if(last[1] && changed && i%4!=3)continue;
                        const size_t switches=(changed&1)+(changed>>1);
                        Node trial{parent.loss+local+switches*changePrice,
                                   parent.notch+option.notchDeficit,parent.changes+switches,i,
                                   parent.drawn+option.drawnPenalty,parent.gain+option.splitGain};
                        auto& slot=row[4*j+same];
                        if(better(trial,slot))slot=trial;
                    }
                }
            }
            const auto& tail=layers.back();
            size_t winner=tail.size();
            for(size_t i=0;i<tail.size();++i){
                if(!std::isfinite(tail[i].loss))continue;
                const auto& g=candidates.back()[i/4].guides;
                const size_t active=(g[0]!=0)+2*(g[1]!=0);
                if(table.size()>1 && (active & ~(i%4)))continue;
                if(winner==tail.size()||better(tail[i],tail[winner]))winner=i;
            }
            if(winner==tail.size())return Plan{};
            plan={};plan.pick.resize(table.size());plan.changes=tail[winner].changes;
            for(size_t r=table.size();r-->0;){
                const size_t j=winner/4;
                plan.pick[r]=j;
                plan.squared+=table[r][j].squaredError;
                plan.length+=table[r][j].length;
                plan.unsupported+=candidates[r][j].unsupported;
                winner=layers[r][winner].parent;
            }
            if(!(plan.length>0.))throw std::runtime_error("No length in staggered brace schedule");
            const double next=(plan.squared+supportPrice*plan.unsupported+changePrice*plan.changes)/plan.length;
            if(std::abs(next-ratio)<1.e-12)break;
            ratio=next;
        }
        return plan;
    };

    Plan best=solve(0.,0.);
    if(best.pick.empty())return {};
    const double tolerance=.001;
    const double limit=best.rmse()+tolerance;
    double supportPrice=0.;
    if(best.unsupported>0.)for(double price:{.01,.1,1.,10.}){
        auto trial=solve(price,0.);
        if(trial.rmse()>limit+1.e-12)break;
        if(trial.unsupported<best.unsupported-1.e-9){
            best=std::move(trial);supportPrice=price;
        }
    }
    const double step=(2.*best.rmse()+tolerance)*tolerance*best.length/table.size();
    for(double scale:{1.,16.,256.}){
        if(!best.changes)break;
        auto trial=solve(supportPrice,scale*step);
        if(trial.rmse()<=limit+1.e-12 && trial.unsupported<=best.unsupported+.001 &&
           trial.changes<best.changes)best=std::move(trial);
    }
    return best.pick;
}
