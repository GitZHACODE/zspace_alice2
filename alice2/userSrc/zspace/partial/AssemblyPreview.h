// Preview the same assembled world-space meshes as the batch export.
std::filesystem::path assemblyRoot;
int assemblyBlock=-1;
std::future<std::string> assemblyTask;
std::string assemblyMessage;
void computeAssembly(){
#ifdef ALICE2_PARTIAL_LAYER
    if(assemblyTask.valid())return;
    auto job=assemblyRoot.parent_path();
    if(!std::filesystem::exists(job/"job.json")){
        job=std::filesystem::weakly_canonical(assemblyRoot).parent_path();
        if(!std::filesystem::exists(job/"job.json")){assemblyMessage="No job.json";return;}
    }
    auto dest=job/("compute-"+std::to_string(GetTickCount64()));
    assemblyMessage="Computing...";
    assemblyTask=std::async(std::launch::async,[job,dest,choice=method,block=assemblyBlock](){
        std::string name=choice?"Topology":"Harmonic";
        assemblyBatch::run(job,dest/name,name,block);
        return (dest/name).string();
    });
#endif
}

std::vector<GLfloat> assemblyPoints;
std::vector<unsigned int> assemblyFaces;
std::vector<std::pair<size_t,size_t>> assemblyRanges;
void selectAssemblyBlock(int direction){
    const int size=int(assemblyRanges.size());
    int next=assemblyBlock<0?(direction<0?0:-1):assemblyBlock;
    for(int n=0;n<size;++n){
        next=(next+direction+size)%size;
        if(assemblyRanges[next].second){assemblyBlock=next;return;}
    }
    assemblyBlock=-1;
}
void loadAssembly(int choice){
    const std::string name=choice==0?"Harmonic":"Topology";
    const auto file=assemblyRoot/name/"Assembly_original.usdc";
    if(!std::filesystem::exists(file)){assemblyMessage=name+" not available";return;}
    if(choice==method&&!assemblyFaces.empty())return;
    USDdoc doc;doc.open(file.string());
    std::set<std::string> meshes;
    for(const auto& prim:doc.readMetadata().prims)if(prim.type=="Mesh")meshes.insert(prim.path);
    assemblyPoints.clear();assemblyFaces.clear();assemblyRanges.assign(27,{0,0});
    assemblyMessage.clear();
    Eigen::AlignedBox3f bounds;
    for(int i=0;i<27;++i){
        std::ostringstream path;
        path<<"/Assembly/B"<<std::setfill('0')<<std::setw(3)<<i<<"/TDP_printmesh";
        if(!meshes.count(path.str()))continue;
        auto pts=doc.readWorldPoints(path.str());
        auto faces=doc.readIntArray(path.str(),"faceVertexIndices");
        if(pts.empty()||faces.empty()||faces.size()%4)throw std::runtime_error("Invalid assembly mesh");
        const size_t start=assemblyPoints.size()/3;
        assemblyRanges[i]={assemblyFaces.size(),faces.size()};
        for(auto p:pts){
            Eigen::Vector3f v(float(p[0]),float(-p[2]),float(p[1]));
            bounds.extend(v);
            assemblyPoints.insert(assemblyPoints.end(),v.data(),v.data()+3);
        }
        for(int j:faces){
            if(j<0||size_t(j)>=pts.size())throw std::runtime_error("Invalid assembly index");
            assemblyFaces.push_back(unsigned(start+j));
        }
    }
    if(assemblyFaces.empty())throw std::runtime_error("Empty assembly");
    if(assemblyBlock>=0&&!assemblyRanges.at(assemblyBlock).second)selectAssemblyBlock(1);
    const auto center=bounds.center().eval();
    for(size_t j=0;j<assemblyPoints.size();++j)
        assemblyPoints[j]=(assemblyPoints[j]-center[j%3])*8.f/bounds.sizes().maxCoeff();
    method=choice;
}
#include "AssemblyLayers.h"
void drawAssembly(Renderer& r){
    if(inspect){
        try{drawLayer(r);return;}
        catch(const std::exception& e){inspect=false;assemblyMessage=e.what();}
    }
    glPushClientAttrib(GL_CLIENT_VERTEX_ARRAY_BIT);
    glPushAttrib(GL_CURRENT_BIT|GL_POLYGON_BIT|GL_ENABLE_BIT|GL_LINE_BIT);
    glEnableClientState(GL_VERTEX_ARRAY);glDisableClientState(GL_COLOR_ARRAY);
    glVertexPointer(3,GL_FLOAT,0,assemblyPoints.data());
    const auto range=assemblyBlock<0?std::make_pair(size_t(0),assemblyFaces.size()):assemblyRanges.at(assemblyBlock);
    auto draw=[&](){glDrawElements(GL_QUADS,GLsizei(range.second),GL_UNSIGNED_INT,assemblyFaces.data()+range.first);};
    glDisable(GL_LIGHTING);glEnable(GL_DEPTH_TEST);
    glColor3f(.78f,.77f,.72f);glEnable(GL_POLYGON_OFFSET_FILL);glPolygonOffset(1,1);draw();
    glDisable(GL_POLYGON_OFFSET_FILL);glPolygonMode(GL_FRONT_AND_BACK,GL_LINE);
    glLineWidth(1);glColor3f(.16f,.17f,.18f);draw();
    glPopAttrib();glPopClientAttrib();
    r.setColor(Color(.08f,.09f,.12f,1));
    r.drawString(std::string(method?"Topology":"Harmonic")+"    "+(assemblyBlock<0?"All":std::to_string(assemblyBlock))+"    T/H switch    [ ] block    A all    k / Shift+K cycle    O input    L course    F SDF    Y width    R compute    "+assemblyMessage,10,28);
}
