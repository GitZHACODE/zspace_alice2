// Plan a tier on already measured path candidates. Numeric brace IDs are
// identities; rank is their fixed order along the wall. Try both directions.
namespace braceRuns {
struct Option {
    size_t guide, rank, priority;
    double error, length;
};
using Table=std::vector<std::vector<Option>>;
struct State {
    size_t option;
    bool established, ended;
    size_t priority, changes, parent;
    double loss;
};
inline std::vector<size_t> choose(const Table& rows) {
    if(rows.empty())return {};
    double ratio=0.;
    std::vector<size_t> winner;
    for(int iteration=0;iteration<24;++iteration){
        bool found=false;
        State best{};
        auto better=[](const State& a,const State& b){
            if(a.priority!=b.priority)return a.priority<b.priority;
            const double tol=1.e-12*(1.+std::max(std::abs(a.loss),std::abs(b.loss)));
            if(std::abs(a.loss-b.loss)>tol)return a.loss<b.loss;
            return a.changes<b.changes;
        };
        for(bool ascending:{false,true}){
            std::vector<std::vector<State>> history(rows.size());
            for(size_t k=0;k<rows.size();++k){
                auto& next=history[k];
                for(size_t j=0;j<rows[k].size();++j){
                    const auto& option=rows[k][j];
                    const double loss=option.error-ratio*option.length;
                    if(!k){
                        next.push_back({j,false,false,option.priority,0,0,loss});
                        continue;
                    }
                    const auto& prev=history[k-1];
                    std::array<std::optional<State>,4> slots{};
                    for(size_t i=0;i<prev.size();++i){
                        const auto& state=prev[i];
                        const auto& last=rows[k-1][state.option];
                        const bool change=last.guide!=option.guide;
                        if(change && last.guide && !state.established)continue;
                        if(option.guide && state.ended)continue;
                        if(change && last.guide && option.guide){
                            const auto from=std::tie(last.rank,last.guide);
                            const auto to=std::tie(option.rank,option.guide);
                            if(ascending ? to<=from : to>=from)continue;
                        }
                        const bool established=option.guide && !change;
                        const bool ended=state.ended||(last.guide&&!option.guide);
                        State trial{j,established,ended,state.priority+option.priority,
                                    state.changes+size_t(change),i,state.loss+loss};
                        auto& slot=slots[size_t(established)+2*size_t(ended)];
                        if(!slot||better(trial,*slot))slot=trial;
                    }
                    for(const auto& slot:slots)if(slot)next.push_back(*slot);
                }
            }
            const auto& tail=history.back();
            for(size_t i=0;i<tail.size();++i){
                const auto& end=tail[i];
                if(rows.size()>1 && rows.back()[end.option].guide && !end.established)continue;
                if(found && !better(end,best))continue;
                found=true;best=end;winner.resize(rows.size());
                size_t state=i;
                for(size_t k=rows.size();k-->0;){
                    const auto& v=history[k][state];winner[k]=v.option;state=v.parent;
                }
            }
        }
        if(!found)return {};
        double error=0.,length=0.;
        for(size_t k=0;k<rows.size();++k){
            const auto& v=rows[k][winner[k]];error+=v.error;length+=v.length;
        }
        if(!(length>0.))throw std::runtime_error("Empty brace run");
        const double next=error/length;
        if(std::abs(next-ratio)<1.e-12)break;
        ratio=next;
    }
    return winner;
}
}
