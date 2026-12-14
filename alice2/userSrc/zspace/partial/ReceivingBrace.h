// Place the brace supporting an extension wall under the midpoint of its two
// deposited passes. The authored contact edge stays on the source mesh.
// Use the contact-face winding also used by continuousCourses for the sign.
nlohmann::json receivingBraceGuides(const nlohmann::json& original,const nlohmann::json& ext,
                                    const Line& cap,double rib,double overlap){
    auto g=original;
    if(g.at("upper").empty()||!g.contains("extensionSupportEdges")||g.at("extensionSupportEdges").empty())return g;
    struct Edge{Point a,b;};std::vector<Edge> edges;Point normal=Point::Zero();
    const auto verts=readLine(ext.at("points"));const Point origin=verts.front();
    for(const auto& face:ext.at("faces"))for(size_t j=0;j<face.size();++j){
        int a=face[j],b=face[(j+1)%face.size()];
        if(ext.at("distance")[a].get<double>()>=.01||ext.at("distance")[b].get<double>()>=.01)continue;
        edges.push_back({verts[a],verts[b]});normal+=(verts[a]-origin).cross(verts[b]-origin);
    }
    if(normal.norm()<1e-8)throw std::runtime_error("Degenerate extension contact rim");
    normal.normalize();
    std::set<size_t> assigned;
    for(const auto& raw:g.at("extensionSupportEdges")){
        Line ref=readLine(raw);if(ref.size()!=2)throw std::runtime_error("Expected a straight receiving edge");
        Point dir=(ref.back()-ref.front()).normalized();double orient=0.;
        for(const auto& e:edges){
            auto on=[&](const Point& p){double t=(p-ref.front()).dot(dir);return t>=-.01&&t<=(ref.back()-ref.front()).norm()+.01&&
                (p-ref.front()-t*dir).norm()<.01;};
            if(on(e.a)&&on(e.b))orient+=(e.b-e.a).dot(dir);
        }
        if(std::abs(orient)<.01)throw std::runtime_error("Receiving edge is missing from the extension contact rim");
        Point inward=normal.cross(dir).normalized()*(orient>0?1.:-1.);
        // The two extension centrelines are 0.5w and 1.5w-overlap inward.
        const double inset=rib-.5*overlap;
        auto capPoint=[&](Point p){
            Point best=Point::Zero();double d=1e100;
            for(size_t j=0;j<cap.size();++j){Point a=cap[j],b=cap[(j+1)%cap.size()];
                double x=(a-p).dot(inward)-inset,y=(b-p).dot(inward)-inset;
                if(x*y>0||std::abs(x-y)<1e-10)continue;
                Point q=blend(a,b,x/(x-y));double score=(q-p).squaredNorm();
                if(score<d){d=score;best=q;}}
            if(d==1e100)throw std::runtime_error("Offset receiving brace misses main cap perimeter");
            return best;};
        Point A=capPoint(ref.front()),B=capPoint(ref.back());
        size_t idx=0;bool reverse=false;double best=1e100;
        for(size_t i=0;i<g.at("upper").size();++i){Line v=readLine(g["upper"][i]);
            for(bool r:{false,true}){
                Point p=r?v.back():v.front(),q=r?v.front():v.back();
                double err=std::min(std::max((p-ref.front()).norm(),(q-ref.back()).norm()),std::max((p-A).norm(),(q-B).norm()));
                if(err<best){best=err;idx=i;reverse=r;}
            }}
        if(best>.1||!assigned.insert(idx).second)throw std::runtime_error("No unique authored brace matches the receiving edge");
        g["receivingBraceIndices"].push_back(idx);
        Line v=readLine(g["upper"][idx]);if(reverse)std::swap(A,B);auto f=arc(v);
        Point da=A-v.front(),db=B-v.back();
        for(size_t j=0;j<v.size();++j){Point q=v[j]+blend(da,db,f[j]);g["upper"][idx][j]={q.x(),q.y(),q.z()};}
        std::cout<<"Receiving brace "<<idx<<" midpoint offset "<<inset<<" mm"<<std::endl;
    }
    return g;
}
