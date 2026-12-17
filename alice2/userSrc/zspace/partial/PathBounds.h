#pragma once
// Bounds over contiguous groups of segments. Visit in input order so equal
// distances retain the original side, endpoint and prior-course tie rules.
struct PathBounds {
    struct Box { Point lo,hi; size_t end; };
    std::vector<Box> boxes;
    static constexpr size_t group=12;
    template<class Endpoints>
    void build(size_t count,Endpoints endpoints){
        boxes.clear();
        if(count<=group)return;
        boxes.reserve((count+group-1)/group);
        for(size_t i=0;i<count;i+=group){
            const size_t end=std::min(i+group,count);
            Box b{Point::Constant(1.e100),Point::Constant(-1.e100),end};
            for(size_t j=i;j<end;++j){
                const auto [a,z]=endpoints(j);
                b.lo=b.lo.cwiseMin(a).cwiseMin(z);
                b.hi=b.hi.cwiseMax(a).cwiseMax(z);
            }
            // Pad for rounding in endpoint reconstruction and projection.
            const Point pad=(b.lo.cwiseAbs()+b.hi.cwiseAbs()+Point::Ones())*1.e-12;
            b.lo-=pad;b.hi+=pad;
            boxes.push_back(b);
        }
    }
    template<class Visit>
    void scan(size_t count,const Point& p,const double& best,Visit visit)const{
        if(boxes.empty()){
            for(size_t i=0;i<count;++i)visit(i);
            return;
        }
        size_t start=0;
        for(const auto& b:boxes){
            const Point delta=(p-b.hi).cwiseMax(b.lo-p).cwiseMax(0.);
            if(delta.squaredNorm()<=best)
                for(size_t i=start;i<b.end;++i)visit(i);
            start=b.end;
        }
    }
};

// Callers allocate each output slot before dispatch. Report the earliest
// failing row in print order, never propagate an exception across OpenMP.
template<class Work>
void independentRows(size_t count,Work work){
    std::vector<std::exception_ptr> errors(count);
    #pragma omp parallel for schedule(dynamic) num_threads(8) if(count>=8)
    for(int i=0;i<int(count);++i){
        try{work(size_t(i));}catch(...){errors[i]=std::current_exception();}
    }
    for(const auto& error:errors)if(error)std::rethrow_exception(error);
}
