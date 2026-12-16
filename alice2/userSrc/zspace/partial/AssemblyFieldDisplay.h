// Batch diagnostics. The UV wall field precedes routing. For the final paths,
// evaluate the same swept-stroke distance used by the single-block inspector.
enum class AssemblyMap { Scene,UV,Distance,Width,Height,Tags };
AssemblyMap mapMode=AssemblyMap::Scene;
bool miniMaps=true,traceMaps=true;
int mapMouseX=-1,mapMouseY=-1;

const LayerFields& routedFields(const SliceView& v){
    if(auto it=layerFields.find(courseIndex);it!=layerFields.end()){
        if(cachedLayer!=courseIndex)view.fieldPreview.selectLayerGrid(it->second.grid);
        cachedLayer=courseIndex;
        it->second.used=++useClock;
        return it->second;
    }
    // Project on the mean print plane. In particular an extension course
    // may be almost edge-on in the body's local XY frame.
    Point normal=Point::Zero();
    for(const auto& axis:v.axis)normal+=axis;
    if(normal.norm()<1.e-8)throw std::runtime_error("Missing print axis");
    normal.normalize();
    const Point seed=std::abs(normal.x())<.9?Point::UnitX().eval():Point::UnitY().eval();
    const Point u=(seed-normal*normal.dot(seed)).normalized(),w=normal.cross(u);
    Line xy;
    Eigen::AlignedBox2d box;
    Course strokes;
    for(size_t i=0;i<v.path.size();++i){
        xy.emplace_back(u.dot(v.path[i]),w.dot(v.path[i]),0.);
        box.extend(xy.back().head<2>());
        if(!i)continue;
        double width=v.width[i-1];
        if(!(width>0)||!std::isfinite(width))throw std::runtime_error("Invalid TCP width");
        if(strokes.empty()||strokes.back().width!=width){
            strokes.emplace_back();
            strokes.back().width=width;
            strokes.back().points.push_back(xy[i-1]);
        }
        strokes.back().points.push_back(xy[i]);
    }
    // Cache one grid for the overview and detailed panels. Preserve the pitch
    // for normal blocks, capping exceptionally long courses at 1024 samples.
    const double margin=std::max(10.,2.*double(*std::max_element(v.width.begin(),v.width.end())));
    const Eigen::Vector2d lo=box.min().array()-margin;
    const Eigen::Vector2d extent=box.sizes().array()+2*margin;
    const double cell=std::max(double(fieldPitch),extent.maxCoeff()/1023.);
    const int nx=int(std::ceil(extent.x()/cell))+1,ny=int(std::ceil(extent.y()/cell))+1;
    zPointArray points;points.reserve(size_t(nx)*ny);
    for(int x=0;x<nx;++x)for(int y=0;y<ny;++y)
        points.emplace_back(lo.x()+x*cell,lo.y()+y*cell,0.);
    LayerFields fields;
    fields.grid=alice2::slicing::fieldGridSnapshot(std::move(points),nx,ny);
    auto& line=fields.samples.emplace_back();
    for(auto& p:xy)line.Points.emplace_back(p.x(),p.y(),0.);
    const CourseMinimap map(strokes);
    const int n=nx*ny;
    fields.path.resize(n);fields.width.resize(n);
#ifdef _OPENMP
#pragma omp parallel for num_threads(2) schedule(static) if(n>65536)
#endif
    for(int i=0;i<n;++i){
        const auto& p=fields.grid.Positions[i];
        const auto [distance,width]=map.sample(p.x,p.y);
        fields.path[i]=distance;
        // A blank background makes the uniform-width case legible. The
        // owner width belongs to the deposited footprint, including returns.
        fields.width[i]=distance<=0?width:0.;
    }
    if(layerFields.size()>=4){
        auto oldest=std::min_element(layerFields.begin(),layerFields.end(),
            [](auto& a,auto& b){return a.second.used<b.second.used;});
        layerFields.erase(oldest);
    }
    fields.used=++useClock;
    view.fieldPreview.selectLayerGrid(fields.grid);
    cachedLayer=courseIndex;
    auto range=std::minmax_element(v.width.begin(),v.width.end());
    std::cout<<"[TCP field] "<<courseIndex<<" "<<nx<<"x"<<ny<<" width="<<*range.first<<"-"<<*range.second
             <<" minSDF="<<*std::min_element(fields.path.begin(),fields.path.end())<<std::endl;
    return layerFields.emplace(courseIndex,std::move(fields)).first->second;
}
void drawRoutedMaps(Renderer& renderer,const SliceView& v){
    const auto& fields=routedFields(v);
    const auto& textures=view.fieldPreview.layer(courseIndex,grid,fields.path,fields.width,{},nullptr);
    const auto& points=fields.samples.front().Points;
    const auto& gridData=fields.grid;
    const auto& lo=gridData.Min;
    const double dx=gridData.Max.x-lo.x,dy=gridData.Max.y-lo.y;
    GLint vp[4];glGetIntegerv(GL_VIEWPORT,vp);
    const bool overview=mapMode==AssemblyMap::Scene;
    double width=overview?std::min(420.,vp[2]*.31):vp[2]-36.;
    double height=overview?(vp[3]-186.)*.5:vp[3]-176.;
    if(width<10||height<10||dx<=0||dy<=0)return;
    const double scale=std::min(width/dx,height/dy);
    width=dx*scale;height=dy*scale;
    const double left=overview?vp[2]-width-18:(vp[2]-width)/2.;
    const double top=overview?114:114+(vp[3]-176.-height)*.5;
    std::ostringstream info;
    glPushAttrib(GL_ALL_ATTRIB_BITS);
    glDisable(GL_LIGHTING);glDisable(GL_CULL_FACE);glDisable(GL_DEPTH_TEST);
    glPolygonMode(GL_FRONT_AND_BACK,GL_FILL);
    glMatrixMode(GL_PROJECTION);glPushMatrix();glLoadIdentity();glOrtho(0,vp[2],vp[3],0,-1,1);
    glMatrixMode(GL_MODELVIEW);glPushMatrix();glLoadIdentity();
    auto panel=[&](AssemblyMap mode,double y){
        const auto& tex=mode==AssemblyMap::Width?textures.Width:textures.Path;
        const double right=left+width,bottom=y+height;
        const float a=.5f/tex.Width,b=.5f/tex.Height;
        glPushAttrib(GL_TEXTURE_BIT|GL_ENABLE_BIT);
        glActiveTexture(GL_TEXTURE0);
        glEnable(GL_TEXTURE_2D);glBindTexture(GL_TEXTURE_2D,tex.Id);
        glTexEnvi(GL_TEXTURE_ENV,GL_TEXTURE_ENV_MODE,GL_REPLACE);
        glBegin(GL_QUADS);
        glTexCoord2f(a,b);glVertex2d(left,bottom);
        glTexCoord2f(1-a,b);glVertex2d(right,bottom);
        glTexCoord2f(1-a,1-b);glVertex2d(right,y);
        glTexCoord2f(a,1-b);glVertex2d(left,y);
        glEnd();glPopAttrib();
        glLineWidth(1);glColor3f(.71f,.75f,.81f);
        glBegin(GL_LINE_LOOP);glVertex2d(left,y);glVertex2d(right,y);glVertex2d(right,bottom);glVertex2d(left,bottom);glEnd();
        auto screen=[&](size_t i){return Eigen::Vector2d(left+(points[i].x-lo.x)*scale,bottom-(points[i].y-lo.y)*scale);};
        const bool heightView=mode==AssemblyMap::Height,tagView=mode==AssemblyMap::Tags;
        if(traceMaps||heightView||tagView){
            glLineWidth(overview?1.f:(heightView||tagView?4.f:1.5f));glBegin(GL_LINES);
            auto [low,high]=std::minmax_element(v.height.begin(),v.height.end());
            for(size_t i=0;i+1<points.size();++i){
                if(heightView){
                    float f=(*high-*low)<1.e-4f?.5f:(v.height[i]-*low)/(*high-*low);
                    glColor3f(f,.18f+.55f*(1-std::abs(2*f-1)),1-f);
                }else if(tagView){
                    const auto c=categoryColor(v.role[i]==3?-1:3+v.tags[i]%1000);
                    glColor3ubv(c.data());
                }else if(mode==AssemblyMap::Width)glColor3f(.17f,.11f,.15f);
                else if(v.role[i]==3)glColor3f(.94f,.42f,.05f);
                else if(v.role[i]==2)glColor3f(.92f,.08f,.43f);
                else glColor3f(.03f,.31f,.73f);
                glVertex2dv(screen(i).data());glVertex2dv(screen(i+1).data());
            }
            glEnd();
            glPointSize(overview?4:8);glBegin(GL_POINTS);
            glColor3f(.03f,.78f,.21f);glVertex2dv(screen(0).data());
            glColor3f(.82f,.04f,.14f);glVertex2dv(screen(points.size()-1).data());glEnd();
        }
        if(mapMouseX>=left&&mapMouseX<=right&&mapMouseY>=y&&mapMouseY<=bottom){
            const Eigen::Vector2d mouse(mapMouseX,mapMouseY);
            size_t station=0;double best=1.e30;
            for(size_t j=0;j<points.size();++j){
                const auto d=(mouse-screen(j)).squaredNorm();
                if(d<best){station=j;best=d;}
            }
            const int x=int(std::round((mapMouseX-left)/width*(gridData.Nx-1)));
            const int row=int(std::round((bottom-mapMouseY)/height*(gridData.Ny-1)));
            info<<std::fixed<<std::setprecision(3)<<"SDF "<<fields.path.at(x*gridData.Ny+row)<<" mm    Nearest TCP "<<station+1
                <<"    Tag "<<v.tags[station]<<"    Station "<<v.stations[station]<<"    h "<<v.height[station]<<" mm    w "<<v.width[station]<<" mm";
            glPointSize(9);glColor3f(.06f,.07f,.1f);glBegin(GL_POINTS);glVertex2dv(screen(station).data());glEnd();
        }
    };
    if(overview){panel(AssemblyMap::Distance,top);panel(AssemblyMap::Width,top+height+30);}
    else panel(mapMode,top);
    glPopMatrix();glMatrixMode(GL_PROJECTION);glPopMatrix();glMatrixMode(GL_MODELVIEW);glPopAttrib();
    renderer.setColor(Color(.07f,.10f,.16f,1));
    std::ostringstream widthText;
    const auto [low,high]=std::minmax_element(v.width.begin(),v.width.end());
    widthText<<"Width  "<<*low;
    if(*high>*low)widthText<<" - "<<*high;
    widthText<<" mm";
    if(overview){
        renderer.drawString("TCP SDF",left,top+height+18);
        renderer.drawString(widthText.str(),left,top+2*height+48);
    }else{
        renderer.drawString(mapMode==AssemblyMap::Width?widthText.str():mapMode==AssemblyMap::Distance?"TCP SDF   Blue inside the bead":
            mapMode==AssemblyMap::Height?"Print height   Blue minimum   Red maximum":"Face tags   Red bracing",left,top+height+19);
    }
    renderer.drawString(info.str().empty()?"Hover over a map to sample SDF and inspect the closest TCP":info.str(),12,vp[3]-11);
}
