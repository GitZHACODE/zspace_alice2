#pragma once
namespace assemblyBatch {
namespace api=zSpace::assembly;
using Clock=std::chrono::steady_clock;
inline double elapsed(Clock::time_point t){return std::chrono::duration<double>(Clock::now()-t).count();}
void registerNative(api::Part& p,api::Lane& l,bool outer,const api::Settings& cfg){
    bedTransition::BedReference bed;
    // Only the lower outline and a print direction are needed, even for
    // independently sampled cap rings with no vertex correspondence.
    for(const auto& point:p.slices.front().rim)bed.rim.push_back(p.local(point));
    for(const auto& point:p.slices.back().rim)bed.up+=p.local(point)/double(p.slices.back().rim.size());
    for(const auto& point:bed.rim)bed.up-=point/double(bed.rim.size());
    std::vector<Move> moves(l.rows.size());
    std::vector<ti::Plan> plans(moves.size());
    for(size_t r=0;r<moves.size();r++){
        auto& m=moves[r];m.layer=int(r);m.role=p.key.second?"extension":"lower";
        auto& plan=plans[r];plan.move=&m;
        Point z=p.axes.transpose()*p.slices[r].normal;
        double offset=0.;
        for(size_t k=0;k<l.spans[r].size();k++){
            auto& s=l.spans[r][k];
            size_t start=k?m.targets.size()-1:0;
            for(size_t a=k?1:0;a<s.knots.size();a++){
                auto& knot=s.knots[a];
                m.targets.push_back({knot.p,z,cfg.pitch,cfg.width,outer?"outer":"inner"});
                plan.arc.push_back(offset+knot.arc);
            }
            auto& block=plan.blocks.emplace_back();
            block.track=outer?2:0;
            block.runs.push_back({start,m.targets.size()-1,{outer,int(k+1)},0,s.u.size(),s.knots.back().arc});
            plan.fractions.push_back(s.u);
            offset+=s.knots.back().arc;
        }
    }
    finalizeLanes(moves,plans,bed,p.key.second,p.partial?l.anchors[p.layout.web]:0,cfg.pitch,p.balanceHeight?3.:1.);
    for(size_t r=0;r<moves.size();r++){
        auto& v=moves[r].targets;
        for(size_t j=0;j+1<v.size();j++){
            auto& q=l.rows[r].emplace_back();
            q.p=p.axes*v[j].p+p.origin;q.axis=p.axes*v[j].axis;q.height=v[j].height;
        }
        for(auto& s:l.spans[r])for(auto& knot:s.knots)knot.p=p.axes*knot.p+p.origin;
    }
}
std::string blockName(int i){return "B"+std::to_string(1000+i).substr(1);}
// Index solved sections in the same order as the USDC curves. Partial
// paths share their parent SDF. Store actual post-route TCPs separately.
void writeLayers(const std::filesystem::path& dest,api::Job& job,api::Part& body,const std::vector<api::Course>& courses){
    std::ofstream out(dest/(blockName(body.key.first)+".layers"),std::ios::binary);
    out.exceptions(std::ios::badbit|std::ios::failbit);
    auto number=[&](int32_t x){out.write(reinterpret_cast<char*>(&x),sizeof(x));};
    auto scalar=[&](float x){out.write(reinterpret_cast<char*>(&x),sizeof(x));};
    auto point=[&](const Point& x){scalar(float(x.x()));scalar(float(x.y()));scalar(float(x.z()));};
    auto line=[&](auto& v){number(int(v.size()));for(auto& x:v)point(x);};
    number(0x41534c32);number(int(courses.size()));
    scalar(float(job.settings.cell));scalar(float(job.settings.width));
    for(auto& c:courses){
        auto& part=c.extension?job.get({body.key.first,1}):body;
        auto& sec=part.slices.at(c.row);
        number(c.row);number(c.extension?2:c.half?1:0);number(c.cut);
        number(int(c.path.size()));
        for(auto& q:c.path){
            point(body.local(q.tcp()));point(body.axes.transpose()*q.axis);
            scalar(float(q.height));number(q.role);
        }
        line(sec.uvRim);line(sec.uvWalls[0]);line(sec.uvWalls[1]);
        for(int id:sec.widthIds)number(id);
        scalar(float(c.field.brace));scalar(float(c.field.trim));
        line(c.field.slot);line(c.field.rib);
    }
    out.close();
}
void writeCourses(api::Export& usd,const std::filesystem::path& dest,int id,api::Part& p,std::vector<api::Course>& courses){
    api::Ring vertices;
    auto name=blockName(id);
    bool debug=std::getenv("ALICE_DUMP_TARGETS")!=nullptr;
    std::ofstream out;
    if(debug)out.open(dest/(name+".bin"),std::ios::binary);
    out.exceptions(std::ios::failbit|std::ios::badbit);
    for(auto& c:courses){
        int header[]={c.row,int(c.half),int(c.extension),c.cut,int(c.path.size())};
        if(debug)out.write(reinterpret_cast<char*>(header),sizeof(header));
        Move move{};move.layer=0;move.axialProfile=c.row==1||c.extension;
        for(auto& q:c.path){
            if(!(q.height>0)||!q.p.allFinite())throw std::runtime_error("Invalid TCP");
            double data[]={q.p.x(),q.p.y(),q.p.z(),q.axis.x(),q.axis.y(),q.axis.z(),q.height,q.width,double(q.role),double(q.tag),double(q.group),double(q.station),q.blue,q.delta,q.shift.x(),q.shift.y(),q.shift.z()};
            if(debug)out.write(reinterpret_cast<char*>(data),sizeof(data));
            move.targets.push_back({q.tcp(),q.axis,q.height,q.width,"wall"});
        }
        zObjMesh mesh;makeBeads({move},mesh);zFnMesh fn(mesh);
        if(fn.numVertices()!=4*int(c.path.size()))throw std::runtime_error("Invalid profile");
        auto v=fn.getRawVertexPositions();
        for(int k=0;k<fn.numVertices();k++){
            vertices.emplace_back(v[k].x,v[k].y,v[k].z);
            double x[]={v[k].x,v[k].y,v[k].z};
            if(debug)out.write(reinterpret_cast<char*>(x),sizeof(x));
        }
    }
    if(debug)out.close();
    usd.block(name,p,courses,vertices);
}
int run(std::filesystem::path root,std::filesystem::path dest,std::string method,int only){
    auto start=Clock::now();
    if(only < -1 || only>26)throw std::invalid_argument("Block outside 000-026");
    if(method!="Topology"&&method!="Harmonic")throw std::runtime_error("Unknown method");
    Json data;std::ifstream(root/"job.json")>>data;
    // Reuse solved sections within the interactive process. The source
    // layout, method, mesh files and solve parameters invalidate this cache.
    static std::mutex lock;
    std::lock_guard<std::mutex> guard(lock);
    static std::map<std::string,api::Job> cache;
    // A shared source takes precedence over historical method-specific snapshots.
    auto source=[&](int id){
        auto relative=std::filesystem::path(blockName(id))/"input.usda";
        auto base=root/"solver";
        if(std::filesystem::exists(base/relative))return base/relative;
        if(std::filesystem::exists(base/"Topology"/relative))return base/"Topology"/relative;
        return base/method/relative;
    };
    std::string signature=root.string()+method+data.dump();
    for(auto& block:data.at("parts")){
        int i=block.at("id");
        auto src=source(i);
        signature+=src.string();
        signature+=":"+std::to_string(std::filesystem::last_write_time(src).time_since_epoch().count());
    }
    if(!cache.count(signature)&&cache.size()>=2)cache.clear();
    auto& job=cache[signature];
    bool ready=!job.parts.empty() && job.parts.back().phase>=0;
    if(!ready){
    job=api::Job{};
    auto& s=data.at("settings");
    job.settings={s.at("pitch"),s.at("width"),s.at("cell"),s.at("sample"),s.at("inner"),s.value("amplitude",api::Settings{}.amplitude),s.at("offset")};
    job.settings.braceWidth=s.value("braceWidth",job.settings.width);
    if(!(job.settings.braceWidth>0))throw std::invalid_argument("Invalid bracing width");
    job.settings.stagger=s.value("stagger",5.);
    if(!(job.settings.stagger>=0))throw std::invalid_argument("Negative bracing stagger");
    for(auto& part:data.at("parts"))job.parts.push_back(api::readPart(part,method=="Harmonic"));
    if(method=="Harmonic"){
        job.settings.flowRadius=s.value("flowRadius",22.);
        job.settings.flowWeight=s.value("flowWeight",.85);
        const auto selected=s.value("harmonicHeightBlocks",std::vector<int>{});
        for(auto& part:job.parts)
            part.balanceHeight=!s.contains("harmonicHeightBlocks")||
                std::find(selected.begin(),selected.end(),part.key.first)!=selected.end();
    }
    for(auto& j:data.at("joints"))job.joints.push_back({j.at(0).get<api::End>(),j.at(1).get<api::End>(),j.at(2).get<bool>()});
    }
    std::filesystem::create_directories(dest);
    std::atomic<size_t> next{0};
    auto worker=[&](){
        for(size_t k=next++;k<job.parts.size();k=next++){
            auto& p=job.parts[k];
            auto src=source(p.key.first);
            auto t=Clock::now();
            try {solve(src,{},p.key.second,method,&p,job.settings);}
            catch(const std::exception& ex){
                throw std::runtime_error(blockName(p.key.first)+(p.key.second?" extension ":" body ")+ex.what());
            }
            p.timing.solve=elapsed(t);
        }
    };
    if(!ready){
    auto f=std::async(std::launch::async,worker),g=std::async(std::launch::async,worker);
    worker();f.get();g.get();
    job.allocate();
    }
    double solving=elapsed(start);
    std::ofstream stats(dest/"section_times.csv");
    stats<<"block,extension,total_s,charts_wall_s,unroll_thread_s,field_thread_s,map_thread_s,cached,streamline_s,seeds,failures,area_coverage,length02,length98\n";
    for(const auto& part:job.parts){
        auto t=part.timing;
        stats<<part.key.first<<","<<part.key.second<<","<<t.solve<<","<<t.charts<<","<<t.unroll<<","<<t.field<<","<<t.mapping<<","<<ready<<","<<t.flow<<","<<t.seeds<<","<<t.failed<<","<<t.coverage<<","<<t.shortLength<<","<<t.longLength<<"\n";
    }
    api::Export usd{dest};
    api::Contacts contacts;
    std::cout<<"Native solver "<<solving<<std::endl;
    for(auto& p:job.parts)if(!p.key.second&&(only<0||only==p.key.first)){
        auto mark=Clock::now();int i=p.key.first;
        api::Report report;
        auto courses=api::buildBlock(job,i,report,registerNative,api::routeField);
        contacts.record(p,courses);
        if(p.brace)contacts.record(job.get({i,1}),courses);
        double paths=elapsed(mark);
        writeLayers(dest,job,p,courses);
        writeCourses(usd,dest,i,p,courses);
        std::cout<<blockName(i)<<" "<<courses.size()<<" paths "<<paths<<" loft "<<elapsed(mark)-paths
                 <<" nonpositive "<<report.nonpositive<<" min "<<report.lowest<<std::endl;
    }
    if(only<0){
        std::ofstream joints(dest/"joints.csv");
        contacts.check(job,joints);
    }
    usd.finish();
    std::cout<<"Assembly total "<<elapsed(start)<<std::endl;
    return 0;
}
}
