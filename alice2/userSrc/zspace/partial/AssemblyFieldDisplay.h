// Ordered like the single-block inspector. The only raster maps are the
// slicer's UV fields. Height and FaceTag use the exported TCPs directly.
enum class AssemblyMap { Preview,Input,Paths,Mesh,Scene,Contour,UV,SolverWidth,Height,Tags,Count };
AssemblyMap mapMode=AssemblyMap::Scene;
static constexpr int modeTotal=int(AssemblyMap::Count);
static const char* assemblyModeTitle(AssemblyMap m){
    static constexpr const char* titles[]={"Input + course","Input mesh","Print paths","Print mesh",
        "Sampled course","Raw SDF contour","Solver SDF","Solver width","Print height","FaceTags"};
    static_assert(std::size(titles)==modeTotal);
    return titles[int(m)];
}
bool traceMaps=true;
int mapMouseX=-1,mapMouseY=-1;
int visiblePart=0;
struct InputPart {
    bool extension=false;
    Line vertices;
    std::vector<int> counts,indices,tags;
};
std::vector<InputPart> inputParts;
std::string inputKey;
void loadInput(){
    const auto name="B"+std::to_string(1000+assemblyBlock).substr(1);
    const auto rel=std::filesystem::path(name)/"input.usda";
    auto base=assemblyRoot.parent_path()/"solver";
    if(!std::filesystem::exists(base))base=std::filesystem::weakly_canonical(assemblyRoot).parent_path()/"solver";
    auto file=base/rel;
    if(!std::filesystem::exists(file))file=base/"Topology"/rel;
    if(!std::filesystem::exists(file))file=base/(method?"Topology":"Harmonic")/rel;
    if(!std::filesystem::exists(file))throw std::runtime_error("Missing solver input for "+name);

    USDdoc doc;doc.open(file.string());
    std::vector<InputPart> parts;
    for(const auto& prim:doc.readMetadata().prims){
        if(prim.path!="/AG_block"&&prim.path!="/StackedJob/Extension")continue;
        auto& p=parts.emplace_back();
        p.extension=prim.path!="/AG_block";
        for(auto& x:doc.readPoints(prim.path))p.vertices.emplace_back(x[0],x[1],x[2]);
        p.counts=doc.readIntArray(prim.path,"faceVertexCounts");
        p.indices=doc.readIntArray(prim.path,"faceVertexIndices");
        p.tags=doc.readIntArray(prim.path=="/AG_block"?"/Slicer_data":"/StackedJob/Slicer_data","block:FaceTag");
        size_t n=0;
        for(int count:p.counts){
            if(count<3)throw std::runtime_error("Invalid input face");
            n+=count;
        }
        if(!n||n!=p.indices.size()||p.tags.size()!=p.counts.size())throw std::runtime_error("Invalid mesh data for "+name);
        for(int j:p.indices)if(j<0||size_t(j)>=p.vertices.size())throw std::runtime_error("Invalid mesh index");
    }
    if(parts.empty())throw std::runtime_error("Missing block mesh for "+name);
    visiblePart=0;inputParts=std::move(parts);inputKey=loadedLayer;
    std::cout<<"[input] "<<file<<" parts="<<inputParts.size()<<std::endl;
}
bool includeInputPart(const InputPart& p)const{return !visiblePart||visiblePart==(p.extension?2:1);}
void drawInput(bool solid){
    if(solid){
        glEnable(GL_DEPTH_TEST);glEnable(GL_POLYGON_OFFSET_FILL);glPolygonOffset(1,1);
        glBegin(GL_TRIANGLES);
        for(auto& p:inputParts)if(includeInputPart(p)){
            size_t k=0;
            for(size_t f=0;f<p.counts.size();++f){
                if(p.tags[f]==1)glColor3f(.29f,.56f,.93f);
                else if(p.tags[f]==2)glColor3f(.98f,.49f,.25f);
                else if(!p.extension)glColor3f(.8f,.84f,.87f);
                else glColor3f(.46f,.79f,.74f);
                for(int j=2;j<p.counts[f];++j)for(int d:{0,j-1,j})glVertex3dv(p.vertices[p.indices[k+d]].data());
                k+=p.counts[f];
            }
        }
        glEnd();glDisable(GL_POLYGON_OFFSET_FILL);
    }
    glLineWidth(1);glBegin(GL_LINES);
    for(auto& p:inputParts)if(includeInputPart(p)){
        size_t k=0;
        if(solid)glColor3f(.19f,.24f,.28f);
        else if(!p.extension)glColor3f(.77f,.8f,.83f);
        else glColor3f(.48f,.76f,.74f);
        for(int n:p.counts){
            for(int j=0;j<n;j++){
                glVertex3dv(p.vertices[p.indices[k+j]].data());
                glVertex3dv(p.vertices[p.indices[k+(j+1)%n]].data());
            }
            k+=n;
        }
    }
    glEnd();glDisable(GL_DEPTH_TEST);
}
void drawAttributes(Renderer& renderer,const SliceView& v){
    Point normal=Point::Zero();
    for(const auto& axis:v.axis)normal+=axis;
    if(normal.norm()<1.e-8)throw std::runtime_error("Missing print axis");
    normal.normalize();
    const Point u=normal.unitOrthogonal(),w=normal.cross(u);
    Eigen::AlignedBox2d box;
    std::vector<Eigen::Vector2d> xy;
    for(const auto& p:v.path)box.extend(xy.emplace_back(u.dot(p),w.dot(p)));
    GLint vp[4];glGetIntegerv(GL_VIEWPORT,vp);
    if(vp[2]<64||vp[3]<192)return;
    const double scale=std::min((vp[2]-64)/std::max(1.,box.sizes().x()),(vp[3]-184)/std::max(1.,box.sizes().y()));
    glPushAttrib(GL_ALL_ATTRIB_BITS);
    glMatrixMode(GL_PROJECTION);glPushMatrix();glLoadIdentity();glOrtho(0,vp[2],vp[3],0,-1,1);
    glMatrixMode(GL_MODELVIEW);glPushMatrix();glLoadIdentity();
    glDisable(GL_DEPTH_TEST);glDisable(GL_LIGHTING);
    const auto [lo,hi]=std::minmax_element(v.height.begin(),v.height.end());
    double nearest=24*24;
    size_t index=xy.size();
    glLineWidth(3);glBegin(GL_LINE_STRIP);
    for(size_t j=0;j<xy.size();++j){
        xy[j]-=box.center();
        xy[j]={vp[2]*.5+scale*xy[j].x(),vp[3]*.5+38-scale*xy[j].y()};
        if(mapMode==AssemblyMap::Height){
            float f=*hi-*lo<1.e-5f?.5f:(v.height[j]-*lo)/(*hi-*lo);
            glColor3f(f,.18f+.55f*(1-std::abs(2*f-1)),1-f);
        }else glColor3ubv(categoryColor(v.role[j]==3?-1:3+v.tags[j]%1000).data());
        glVertex2dv(xy[j].data());
        double d=(xy[j]-Eigen::Vector2d(mapMouseX,mapMouseY)).squaredNorm();
        if(d<nearest){nearest=d;index=j;}
    }
    glEnd();glPointSize(7);glBegin(GL_POINTS);
    glColor3f(.02f,.72f,.19f);glVertex2dv(xy.front().data());
    glColor3f(.87f,.06f,.28f);glVertex2dv(xy.back().data());
    if(index<xy.size()){glColor3f(.04f,.07f,.12f);glVertex2dv(xy[index].data());}
    glEnd();
    glPopMatrix();glMatrixMode(GL_PROJECTION);glPopMatrix();glMatrixMode(GL_MODELVIEW);glPopAttrib();
    if(index<xy.size()){
        std::ostringstream info;
        info<<std::fixed<<std::setprecision(3)<<"TCP "<<index+1<<"    Tag "<<v.tags[index]<<"    Station "<<v.stations[index]<<"    h "<<v.height[index]<<" mm    w "<<v.width[index]<<" mm";
        renderer.setColor(Color(.07f,.10f,.16f,1));renderer.drawString(info.str(),12,vp[3]-11);
    }
}
