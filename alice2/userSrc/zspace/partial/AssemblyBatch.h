// Command-line entry for the partial-layer sketch. Coordinates stay in the
// local print frame until the assembly exporter restores source placement.
#include "AssemblyCharts.h"
namespace assemblyBatch {
Json xyz(const zPoint& p){return {p.x,p.y,p.z};}

#include <zspace/zToolsets/fabrication/slicing/assembly/Solve.inl>
void solve(const std::filesystem::path& input, const std::filesystem::path& out,
           bool extension, const std::string& method,assembly::Part* part=nullptr, const assembly::Settings& cfg={}){
    USDdoc doc;
    doc.open(input.string());
    const std::string prim=extension?"/StackedJob/Extension":"/AG_block";
    const std::string data=extension?"/StackedJob/Slicer_data":"/Slicer_data";
    zPointArray points;
    for(auto p:doc.readWorldPoints(prim))points.emplace_back(p[0],p[1],p[2]);
    auto sizes=doc.readIntArray(prim,"faceVertexCounts");
    auto ids=doc.readIntArray(prim,"faceVertexIndices");
    auto tags=solverFaceTags(doc.readIntArray(data,"block:FaceTag"));
    auto widths=doc.readIntArray(data,"block:widthid");
    if(points.empty() || tags.size()!=sizes.size() || widths.size()!=sizes.size())
        throw std::runtime_error("Missing indexed faces or tags in "+prim);
    const auto metadata=doc.readMetadata();
    const bool split=!extension && std::any_of(metadata.prims.begin(),metadata.prims.end(),
        [](const auto& item){return item.path=="/StackedJob/Extension";});
    Json result;
    solveMesh(points,sizes,ids,tags,widths,extension,split,method,part,cfg,result,out,input);
    if(part)return;
    std::ofstream file(out);
    file.exceptions(std::ios::failbit|std::ios::badbit);
    file<<result;
    file.close();
    std::cout<<out<<" intervals "<<result["intervals"]<<std::endl;
}
}
// Binary transfer uses little-endian uint32 counts and eight doubles per TCP.
// Keep the first course and fitted extension seats axial, as in makeBeads.
namespace assemblyBatch {
void loft(const char* source,const char* destination){
    std::ifstream in(source,std::ios::binary);
    std::ofstream out(destination,std::ios::binary);
    in.exceptions(std::ios::badbit|std::ios::failbit);
    out.exceptions(std::ios::badbit|std::ios::failbit);
    auto read=[&](auto& x){in.read(reinterpret_cast<char*>(&x),sizeof(x));};
    uint32_t count;
    read(count);
    if(!count || count>100000)throw std::runtime_error("Invalid course count");
    for(uint32_t i=0;i<count;++i){
        uint32_t size,axial;
        read(size);read(axial);
        if(size<2 || size>1000000)throw std::runtime_error("Invalid point count");
        Move move{};
        move.layer=0;
        move.axialProfile=axial!=0;
        move.targets.reserve(size);
        for(uint32_t j=0;j<size;++j){
            double t[8];
            read(t);
            move.targets.push_back({Point(t[0],t[1],t[2]),Point(t[3],t[4],t[5]),t[6],t[7],"wall"});
        }
        zObjMesh mesh;
        makeBeads({move},mesh);
        zFnMesh fn(mesh);
        if(fn.numVertices()!=int(4*size))throw std::runtime_error("Unexpected loft layout");
        const auto* vertices=fn.getRawVertexPositions();
        for(size_t j=0;j<4*size;++j){
            const auto& p=vertices[j];
            double v[]={p.x,p.y,p.z};
            out.write(reinterpret_cast<const char*>(v),sizeof(v));
        }
    }
    out.close();
}
}

#include "AssemblyRegistration.h"
#include "NativeAssembly.h"
int sliceAssembly(int argc,char** argv){
    if(argc>=6 && std::string(argv[2])=="run")return assemblyBatch::run(argv[3],argv[4],argv[5],argc>6?std::stoi(argv[6]):-1);
    if(argc==5 && std::string(argv[2])=="register"){assemblyBatch::registerLane(argv[3],argv[4]);return 0;}
    if(argc==5 && std::string(argv[2])=="loft"){assemblyBatch::loft(argv[3],argv[4]);return 0;}
    if(argc!=6)throw std::runtime_error("--slice-assembly input.usda output.json body|extension Topology|Harmonic");
    assemblyBatch::solve(argv[2],argv[3],std::string(argv[4])=="extension",argv[5]);
    return 0;
}
