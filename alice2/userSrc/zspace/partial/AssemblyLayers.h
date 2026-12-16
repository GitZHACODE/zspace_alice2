// Assembly inspector. Load a single block at a time. TCP, height and normal
// come from the final routed courses, including the fitted junction.
struct SliceView {
    int row=0,kind=0,cut=0;
    size_t start=0;
    Line path,axis,rim,inside,outside;
    std::vector<float> height,width;
    std::vector<int> tags,stations;
    std::vector<int> role;
};
std::vector<SliceView> layerViews;
Line layerMesh;
float fieldPitch=.8f,beadWidth=5;
int courseIndex=0,fieldIndex=-1;
bool inspect=false,showMesh=true,showNormals=false,showPath=true,showStack=false;
#include "AssemblyFieldDisplay.h"
std::string loadedLayer;
std::vector<GLfloat> fieldPixels;
int fieldW=0,fieldH=0;
Point fieldLo=Point::Zero(),fieldHi=Point::Zero();
void readLayers(){
    if(assemblyBlock<0)selectAssemblyBlock(1);
    std::string name="B"+std::to_string(1000+assemblyBlock).substr(1);
    auto dir=assemblyRoot/(method?"Topology":"Harmonic");
    auto file=dir/(name+".layers");
    if(loadedLayer==file.string()&&!layerViews.empty())return;
    clearLayerFields();
    loadedLayer.clear();fieldIndex=-1;layerViews.clear();layerMesh.clear();
    std::ifstream in(file,std::ios::binary);
    if(!in)throw std::runtime_error("Missing "+file.string());
    in.exceptions(std::ios::badbit|std::ios::failbit);
    auto integer=[&](){int32_t x;in.read(reinterpret_cast<char*>(&x),sizeof(x));return int(x);};
    auto scalar=[&](){float x;in.read(reinterpret_cast<char*>(&x),sizeof(x));return x;};
    auto size=[&](){int n=integer();if(n<1||n>1000000)throw std::runtime_error("Invalid layer data");return n;};
    auto point=[&](){float x=scalar(),y=scalar(),z=scalar();return Point(x,y,z);};
    auto line=[&](Line& v){int n=size();v.reserve(n);while(n--)v.push_back(point());};
    if(integer()!=0x41534c31)throw std::runtime_error("Unsupported layer format");
    int count=size();
    fieldPitch=scalar();beadWidth=scalar();
    if(!(fieldPitch>0&&beadWidth>0))throw std::runtime_error("Invalid field parameters");
    size_t base=0;
    for(int r=0;r<count;r++){
        auto& v=layerViews.emplace_back();
        v.start=base;v.row=integer();v.kind=integer();v.cut=integer();
        int n=size();base+=4*n;
        for(int j=0;j<n;j++){
            v.path.push_back(point());v.axis.push_back(point());
            v.height.push_back(scalar());v.role.push_back(integer());
        }
        line(v.rim);line(v.inside);line(v.outside);
    }
    USDdoc doc;doc.open((dir/(name+".usdc")).string());
    auto vertices=doc.readPoints("/Assembly/"+name+"/TDP_printmesh");
    const auto path="/Assembly/"+name+"/TDP_printpath";
    const auto widths=doc.readFloatArray(path,"printWidth");
    const auto tags=doc.readIntArray(path,"localFaceTag");
    const auto stations=doc.readIntArray(path,"station");
    const auto counts=doc.readIntArray(path,"curveVertexCounts");
    if(widths.size()!=base/4||tags.size()!=base/4||stations.size()!=base/4||counts.size()!=layerViews.size())
        throw std::runtime_error("Invalid per-target attributes in "+name);
    for(size_t i=0;i<layerViews.size();++i){
        auto& v=layerViews[i];
        const size_t a=v.start/4,b=a+v.path.size();
        if(counts[i]!=int(v.path.size())||counts[i]<2)throw std::runtime_error("Mismatched paths in "+name);
        v.width.assign(widths.begin()+a,widths.begin()+b);
        v.tags.assign(tags.begin()+a,tags.begin()+b);
        v.stations.assign(stations.begin()+a,stations.begin()+b);
    }
    if(vertices.size()!=base)throw std::runtime_error("Print mesh and path differ");
    layerMesh.reserve(base);
    for(auto& x:vertices)layerMesh.emplace_back(x[0],x[1],x[2]);
    courseIndex=std::clamp(courseIndex,0,count-1);
    loadedLayer=file.string();
    std::cout<<"[inspect] "<<file<<" courses="<<count<<std::endl;
}
void rasterField(const SliceView& v){
    if(fieldIndex==courseIndex)return;
    // Re-evaluate on the original global UV lattice, including the interior
    // beyond the sparse band used during production.
    auto graph=sectionFieldGraph(v.rim,true);
    using DF=zTsField::prepared::PreparedBoundary;
    DF df(graph);DF::Scratch tmp;
    std::vector<zTsField::prepared::FastSegment> polygon;df.appendTo(polygon);
    zTsField::prepared::WindingIndex winding(polygon);
    Eigen::AlignedBox3d bounds;
    for(auto& x:v.rim)bounds.extend(x);
    double cell=fieldPitch;
    int x0=int(std::floor((bounds.min().x()-10)/cell)),y0=int(std::floor((bounds.min().y()-10)/cell));
    fieldW=int(std::ceil((bounds.max().x()+10)/cell))-x0+1;
    fieldH=int(std::ceil((bounds.max().y()+10)/cell))-y0+1;
    if(fieldW<=0||fieldH<=0||size_t(fieldW)*fieldH>10000000)throw std::runtime_error("Invalid field bounds");
    fieldLo=Point((x0-.5)*cell,(y0-.5)*cell,0);
    fieldHi=fieldLo+Point(fieldW*cell,fieldH*cell,0);
    fieldPixels.resize(size_t(fieldW)*fieldH*3);
    zPointArray pts;zScalarArray signs;
    for(int y=0;y<fieldH;y+=32)for(int x=0;x<fieldW;x+=32){
        pts.clear();
        int nx=std::min(32,fieldW-x),ny=std::min(32,fieldH-y);
        for(int j=0;j<ny;j++)for(int i=0;i<nx;i++)
            pts.emplace_back((x0+x+i)*cell,(y0+y+j)*cell,0.);
        df.sample(pts,tmp);
        winding.evaluate(pts.data(),int(pts.size()),polygon,signs);
        for(int j=0;j<ny;j++)for(int i=0;i<nx;i++){
            int k=j*nx+i;
            double d=tmp.distance[k]*signs[k],value=std::max(d+.5*beadWidth,-d-1.5*beadWidth);
            double t=std::clamp(std::abs(value)/(value<0?.5*beadWidth:6.*beadWidth),0.,1.);
            Point color=value<0?Point(.86,.26,.09):d>0?Point(.88,.91,.94):Point(.07,.22,.42);
            color=Point::Ones()*(1-t)+t*color;
            for(int b=0;b<3;b++)fieldPixels[3*((y+j)*fieldW+x+i)+b]=float(color[b]);
        }
    }
    fieldIndex=courseIndex;
    std::cout<<"[field] "<<courseIndex<<" "<<fieldW<<"x"<<fieldH<<std::endl;
}
void drawLayer(Renderer& renderer){
    auto& v=layerViews.at(courseIndex);
    if(mapMode==AssemblyMap::UV)rasterField(v);
    glPushAttrib(GL_ALL_ATTRIB_BITS);
    glDisable(GL_LIGHTING);glDisable(GL_DEPTH_TEST);glDisable(GL_CULL_FACE);
    glPolygonMode(GL_FRONT_AND_BACK,GL_FILL);
    glMatrixMode(GL_PROJECTION);glPushMatrix();
    glMatrixMode(GL_MODELVIEW);glPushMatrix();
    if(mapMode==AssemblyMap::UV){
        GLint viewport[4];glGetIntegerv(GL_VIEWPORT,viewport);
        double aspect=double(viewport[2])/std::max(1,viewport[3]);
        Point mid=(fieldLo+fieldHi)*.5,span=fieldHi-fieldLo;
        double half=.66*std::max(span.x()/aspect,span.y());
        glMatrixMode(GL_PROJECTION);glLoadIdentity();
        glOrtho(mid.x()-half*aspect,mid.x()+half*aspect,mid.y()-half,mid.y()+half,-1,1);
        glMatrixMode(GL_MODELVIEW);glLoadIdentity();
        glRasterPos2d(fieldLo.x(),fieldLo.y());
        glPixelZoom(float(viewport[2]*span.x()/(2*half*aspect*fieldW)),float(viewport[3]*span.y()/(2*half*fieldH)));
        glDrawPixels(fieldW,fieldH,GL_RGB,GL_FLOAT,fieldPixels.data());
        glLineWidth(2);
        auto drawLine=[&](const Line& q){glBegin(GL_LINE_LOOP);for(auto& x:q)glVertex2d(x.x(),x.y());glEnd();};
        glColor3f(.1f,.1f,.1f);drawLine(v.rim);
        glColor3f(.12f,.85f,.75f);drawLine(v.inside);
        glColor3f(.85f,.13f,.28f);drawLine(v.outside);
    }else if(mapMode==AssemblyMap::Scene){
        Eigen::AlignedBox3d bounds;
        for(auto& x:v.path)bounds.extend(x);
        if(showStack)for(auto& x:layerMesh)bounds.extend(x);
        if(miniMaps){
            GLint vp[4];glGetIntegerv(GL_VIEWPORT,vp);
            glViewport(vp[0],vp[1],int(vp[2]*.66),vp[3]);
            glMatrixMode(GL_PROJECTION);glScaled(1./.66,1.,1.);glMatrixMode(GL_MODELVIEW);
        }
        Point mid=bounds.center();
        double scale=7./std::max(1.,bounds.sizes().maxCoeff());
        glScaled(scale,scale,scale);glTranslated(-mid.x(),-mid.y(),-mid.z());
        if(showMesh){
            glEnable(GL_DEPTH_TEST);
            for(int r=showStack?0:courseIndex;r<=courseIndex;r++){
                const auto& rowView=layerViews[r];
                glBegin(GL_QUADS);
                for(size_t j=1;j<rowView.path.size();j++){
                    size_t k=rowView.start+4*j;
                    for(int a=0;a<4;a++){
                        int b=(a+1)%4;float shade=r==courseIndex?.84f:.68f;
                        if(a==0||a==2)shade-=.12f;
                        glColor3f(shade,shade+.02f,shade+.04f);
                        for(auto idx:{k-4+a,k-4+b,k+b,k+a})glVertex3dv(layerMesh[idx].data());
                    }
                }
                glEnd();
            }
            glDisable(GL_DEPTH_TEST);
        }
        if(showPath){
            glLineWidth(2.5f);glBegin(GL_LINE_STRIP);
            for(size_t j=0;j<v.path.size();j++){
                if(v.role[j]==3)glColor3f(.92f,.31f,.04f);
                else if(v.role[j]==2)glColor3f(.03f,.31f,.73f);
                else glColor3f(.02f,.55f,.47f);
                glVertex3dv(v.path[j].data());
            }
            glEnd();glPointSize(4);glColor3f(.09f,.12f,.16f);
            glBegin(GL_POINTS);for(auto& p:v.path)glVertex3dv(p.data());glEnd();
            glPointSize(10);glBegin(GL_POINTS);glColor3f(.02f,.72f,.19f);glVertex3dv(v.path.front().data());
            glColor3f(.87f,.06f,.28f);glVertex3dv(v.path.back().data());glEnd();
        }
        if(showNormals){
            glColor3f(.63f,.12f,.76f);glLineWidth(1.4f);glBegin(GL_LINES);
            for(size_t j=0;j<v.path.size();j++){
                glVertex3dv(v.path[j].data());
                Point tip=v.path[j]+v.axis[j]*beadWidth*3.;
                glVertex3dv(tip.data());
            }
            glEnd();
        }
    }
    glPopMatrix();glMatrixMode(GL_PROJECTION);glPopMatrix();glMatrixMode(GL_MODELVIEW);glPopAttrib();
    if(mapMode!=AssemblyMap::UV&&(mapMode!=AssemblyMap::Scene||miniMaps))drawRoutedMaps(renderer,v);
    auto range=std::minmax_element(v.height.begin(),v.height.end());
    std::ostringstream text;
    text<<(method?"Topology":"Harmonic")<<"   B"<<std::setfill('0')<<std::setw(3)<<assemblyBlock<<"   "<<courseIndex+1<<" / "<<layerViews.size()
        <<"   "<<(v.kind==2?"Extension":v.kind?"Partial":"Body")<<" "<<v.row<<"    "<<v.path.size()<<" TCP    "
        <<std::fixed<<std::setprecision(3)<<*range.first<<" - "<<*range.second<<" mm";
    renderer.setColor(Color(.08f,.09f,.12f,1));renderer.drawString(text.str(),12,25);
    renderer.drawString("[ ] block   J/K step   U/I +/-10   E extension   T/H method   L exit   A all",12,49);
    renderer.drawString("P path   M mesh   N normals   S stack   B maps   D SDF   W width   G height   V tags   F UV",12,73);
    renderer.drawString(mapMode==AssemblyMap::UV?
        (v.kind==1?"Parent UV wall SDF   Partial shares this section   Teal inner   Red outer":"UV wall SDF before routing   Teal inner   Red outer"):
        "TCP maps projected on the mean print plane   C toggles traces   Green start   Red end",12,97);
}
bool inspectKey(unsigned char key){
    if(key>='a'&&key<='z')key-=32;
    if(key=='A'){inspect=false;return false;}
    if(key=='L'&&inspect){inspect=false;return true;}
    auto selected=key=='F'?AssemblyMap::UV:key=='W'?AssemblyMap::Width:key=='D'?AssemblyMap::Distance:
        key=='V'?AssemblyMap::Tags:key=='G'?AssemblyMap::Height:AssemblyMap::Scene;
    if(!inspect&&key!='L'&&selected==AssemblyMap::Scene&&key!='P'&&key!='E'&&key!='B')return false;
    if(key=='R')return false;
    try{
        if(key==']')selectAssemblyBlock(1);
        if(key=='[')selectAssemblyBlock(-1);
        if(key=='T'||key=='H')loadAssembly(key=='T');
        bool entering=!inspect;
        readLayers();inspect=true;
        if(entering)mapMode=AssemblyMap::Scene;
        if(selected!=AssemblyMap::Scene)mapMode=selected==mapMode?AssemblyMap::Scene:selected;
        if(key=='P'){showPath=entering||mapMode!=AssemblyMap::Scene||!showPath;mapMode=AssemblyMap::Scene;}
        if(key=='B'){miniMaps=entering||mapMode!=AssemblyMap::Scene||!miniMaps;mapMode=AssemblyMap::Scene;}
        if(key=='C')traceMaps=!traceMaps;
        if(key=='M')showMesh=!showMesh;
        if(key=='S')showStack=!showStack;
        if(key=='N')showNormals=!showNormals;
        if(key=='J'||key=='K'||key=='U'||key=='I'){
            int d=key=='J'?-1:key=='K'?1:key=='U'?-10:10;
            courseIndex=std::clamp(courseIndex+d,0,int(layerViews.size())-1);
        }
        if(key=='E'){
            auto it=std::find_if(layerViews.begin(),layerViews.end(),[](auto& s){return s.kind==2;});
            courseIndex=it==layerViews.end()?0:int(it-layerViews.begin());
        }
        std::cout<<"[layer] "<<assemblyBlock<<" "<<courseIndex<<" map="<<int(mapMode)<<std::endl;
    }catch(const std::exception& e){inspect=false;assemblyMessage=e.what();std::cerr<<e.what()<<std::endl;}
    return true;
}
