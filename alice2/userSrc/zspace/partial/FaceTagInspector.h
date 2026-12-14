// The field is sampled in the same section chart and units as the path labels.
// Raster resolution is limited to the HUD. Texture filtering keeps categories discrete.
inline std::array<unsigned char,3> categoryColor(int tag){
    if(tag<0){
        // Both lanes and both lips identify the same physical guide.
        constexpr std::array<std::array<unsigned char,3>,5> braces{{
            {206,54,39},{224,97,20},{165,54,88},{156,74,22},{197,72,114}}};
        return braces[((-1-tag)/4)%braces.size()];
    }
    switch(tag){
    case 3:return {33,196,94};
    case 4:return {163,74,230};
    case 5:return {10,184,224};
    case 6:return {230,31,56};
    default:break;
    }
    if(tag<3)return {158,166,176};
    // Use the geometry-preparation palette for arbitrary authored side tags.
    const double phase=std::fmod((tag-3)*.618033988749895,1.)*6.;
    auto channel=[&](double n){
        const double k=std::fmod(n+phase,6.);
        return static_cast<unsigned char>(213.*(1.-.68*std::max(0.,std::min({k,4.-k,1.}))));
    };
    return {channel(5),channel(3),channel(1)};
}

struct FaceTagInspector {
    struct Tile {
        GLuint texture=0;
        double aspect=1.;
        std::vector<int> tags;
        std::vector<std::array<double,2>> rim;
        using UV=std::array<double,2>;
        std::vector<UV> contour,samples,junctions,rawContour;
        std::vector<double> widths;
        std::vector<int> owners;
        size_t used=0;
    };
    std::map<std::pair<int,double>,Tile> cache;
    std::vector<double> fractions;
    size_t selected=0,clock=0;
    int layer=-1;
    void clear(){
        for(const auto& entry:cache)if(entry.second.texture)glDeleteTextures(1,&entry.second.texture);
        cache.clear();fractions.clear();selected=clock=0;layer=-1;
    }
    void select(int index,const Move& m){
        if(layer==index)return;
        layer=index;selected=0;fractions.clear();
        std::map<double,double> weights;
        if(m.role=="partial"){
            for(size_t j=0;j+1<m.targets.size();++j){
                const auto& a=m.targets[j];const auto& b=m.targets[j+1];
                const double halfLength=.5*(b.p-a.p).norm();
                weights[a.sectionFraction]+=halfLength;
                weights[b.sectionFraction]+=halfLength;
            }
        }
        std::vector<double> groupedWeights;
        for(const auto& e:weights){
            if(fractions.empty()||std::abs(e.first-fractions.back())>1.e-9){
                fractions.push_back(e.first);groupedWeights.push_back(e.second);
            }else groupedWeights.back()+=e.second;
        }
        if(fractions.empty())fractions.push_back(1.);
        else selected=std::max_element(groupedWeights.begin(),groupedWeights.end())-groupedWeights.begin();
    }
    void step(bool forward){
        if(!fractions.empty())selected=(selected+(forward?1:fractions.size()-1))%fractions.size();
    }
    static Tile raster(const frontierUSD::FaceFieldChart& chart,double cell,const Move& move,double fraction,const Course& raw){
        Tile tile;
        if(chart.rim.size()<3||!chart.label)return tile;
        Point lo=chart.rim.front(),hi=lo;
        for(const auto& p:chart.rim){lo=lo.cwiseMin(p);hi=hi.cwiseMax(p);}
        const double margin=std::max(2.,.05*std::max(hi.x()-lo.x(),hi.y()-lo.y()));
        lo.array()-=margin;hi.array()+=margin;
        const double dx=hi.x()-lo.x(),dy=hi.y()-lo.y();
        tile.aspect=dx/dy;
        for(const auto& p:chart.rim)tile.rim.push_back({(p.x()-lo.x())/dx,(p.y()-lo.y())/dy});
        if(chart.project){
            auto uv=[&](const Point& world)->Tile::UV{
                const Point p=chart.project(world);return {(p.x()-lo.x())/dx,(p.y()-lo.y())/dy};
            };
            auto onChart=[&](const Target& t){return move.role!="partial"||std::abs(t.sectionFraction-fraction)<=1.e-9;};
            bool prior=false;
            for(const auto& stroke:raw)for(size_t i=1;i<stroke.points.size();++i){
                if(!stroke.sectionFractions.empty() &&
                   (std::abs(stroke.sectionFractions.at(i-1)-fraction)>1.e-9 ||
                    std::abs(stroke.sectionFractions.at(i)-fraction)>1.e-9))continue;
                tile.rawContour.push_back(uv(stroke.points[i-1]));
                tile.rawContour.push_back(uv(stroke.points[i]));
            }
            int priorOwner=0;
            for(const auto& t:move.targets){
                const bool active=onChart(t);
                if(active){
                    const auto point=uv(t.p);
                    if(prior){
                        tile.contour.push_back(tile.samples.back());tile.contour.push_back(point);
                        tile.owners.push_back(priorOwner);
                        tile.widths.push_back(t.width);
                    }
                    tile.samples.push_back(point);
                    if(t.innerFeature||t.faceTagFeature)tile.junctions.push_back(point);
                }
                prior=active;
                priorOwner=t.outgoingInnerOwner?t.outgoingInnerOwner:t.outgoingFaceTag;
            }
        }
        const double step=std::max(cell,std::max(dx,dy)/240.);
        const int nx=std::max(2,int(std::ceil(dx/step))),ny=std::max(2,int(std::ceil(dy/step)));
        std::vector<std::array<unsigned char,3>> rgb(nx*ny);
        std::map<int,std::array<unsigned char,3>> colors;
        for(int j=0;j<ny;++j)for(int i=0;i<nx;++i){
            const Point uv(lo.x()+(i+.5)*dx/nx,lo.y()+(j+.5)*dy/ny,0.);
            int tag=chart.owner(uv);
            auto it=colors.find(tag);
            if(it==colors.end())it=colors.emplace(tag,categoryColor(tag)).first;
            rgb[size_t(j)*nx+i]=it->second;
        }
        for(const auto& c:colors)tile.tags.push_back(c.first);
        glPushAttrib(GL_TEXTURE_BIT);glPushClientAttrib(GL_CLIENT_PIXEL_STORE_BIT);
        glGenTextures(1,&tile.texture);glBindTexture(GL_TEXTURE_2D,tile.texture);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_NEAREST);glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,GL_CLAMP_TO_EDGE);glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,GL_CLAMP_TO_EDGE);
        glPixelStorei(GL_UNPACK_ALIGNMENT,1);
        glTexImage2D(GL_TEXTURE_2D,0,GL_RGB,nx,ny,0,GL_RGB,GL_UNSIGNED_BYTE,rgb.data());
        glPopClientAttrib();glPopAttrib();
        return tile;
    }
    template<class Provider>const Tile& get(int index,double fraction,double cell,const Move& move,const Course& raw,Provider chart){
        const auto key=std::make_pair(index,fraction);
        auto it=cache.find(key);
        if(it==cache.end()){
            Tile built=raster(chart(),cell,move,fraction,raw);
            if(cache.size()>=8){
                auto oldest=std::min_element(cache.begin(),cache.end(),[](const auto& a,const auto& b){return a.second.used<b.second.used;});
                if(oldest->second.texture)glDeleteTextures(1,&oldest->second.texture);
                cache.erase(oldest);
            }
            it=cache.emplace(key,std::move(built)).first;
        }
        it->second.used=++clock;return it->second;
    }
    void draw(Renderer& r,const Tile& tile,const Move& m,bool rawView,bool features)const{
        GLint vp[4];glGetIntegerv(GL_VIEWPORT,vp);
        const double limit=std::min({360.,vp[2]*.33,vp[3]*.44});
        const double w=std::min(limit,limit*tile.aspect),h=w/tile.aspect;
        const double right=vp[2]-25.,left=right-w,top=std::min(214.,vp[3]*.30),bottom=top+h;
        r.setColor(Color(.09f,.11f,.15f,1.f));
        const std::string title="Wall and brace ownership | "+m.role+" "+std::to_string(layer);
        const double titleLeft=std::max(4.,std::min(left,right-10.*title.size()));
        r.drawString(title,float(titleLeft),float(top-12));
        if(!tile.texture){r.drawString("No section field available",float(left),float(top+16));return;}
        glPushAttrib(GL_ALL_ATTRIB_BITS);
        glDisable(GL_DEPTH_TEST);glDisable(GL_LIGHTING);glDisable(GL_CULL_FACE);glDisable(GL_BLEND);
        glPolygonMode(GL_FRONT_AND_BACK,GL_FILL);glEnable(GL_TEXTURE_2D);glBindTexture(GL_TEXTURE_2D,tile.texture);
        glTexEnvi(GL_TEXTURE_ENV,GL_TEXTURE_ENV_MODE,GL_REPLACE);
        glMatrixMode(GL_PROJECTION);glPushMatrix();glLoadIdentity();glOrtho(0,vp[2],vp[3],0,-1,1);
        glMatrixMode(GL_MODELVIEW);glPushMatrix();glLoadIdentity();
        glBegin(GL_QUADS);
        glTexCoord2i(0,0);glVertex2d(left,bottom);glTexCoord2i(1,0);glVertex2d(right,bottom);
        glTexCoord2i(1,1);glVertex2d(right,top);glTexCoord2i(0,1);glVertex2d(left,top);glEnd();
        auto plot=[&](GLenum primitive,const std::vector<Tile::UV>& points){
            glBegin(primitive);
            for(const auto& uv:points)glVertex2d(left+w*uv[0],bottom-h*uv[1]);
            glEnd();
        };
        glDisable(GL_TEXTURE_2D);glColor3ub(80,83,90);glLineWidth(1.f);plot(GL_LINE_LOOP,tile.rim);
        if(rawView){
            glColor3ub(22,28,38);glLineWidth(1.5f);plot(GL_LINES,tile.rawContour);
        }else{
        glColor3ub(22,28,38);glLineWidth(4.f);plot(GL_LINES,tile.contour);
        glLineWidth(2.f);glBegin(GL_LINES);
        for(size_t j=0;j<tile.owners.size();++j){
            const auto rgb=categoryColor(tile.owners[j]);glColor3ubv(rgb.data());
            for(size_t k=2*j;k<=2*j+1;++k){
                const auto& uv=tile.contour[k];glVertex2d(left+w*uv[0],bottom-h*uv[1]);
            }
        }
        glEnd();glColor3ub(22,28,38);
        glPointSize(4.f);plot(GL_POINTS,tile.samples);
        glPointSize(2.f);glColor3ub(255,255,255);plot(GL_POINTS,tile.samples);
        if(features){glPointSize(7.f);glColor3ub(255,217,0);plot(GL_POINTS,tile.junctions);}
        }
        glPopMatrix();glMatrixMode(GL_PROJECTION);glPopMatrix();glMatrixMode(GL_MODELVIEW);glPopAttrib();
        double y=bottom+20.,x=left;
        if(m.role=="partial"){
            std::ostringstream label;label<<std::fixed<<std::setprecision(1)<<"Section "<<100.*fractions[selected]<<"%";
            if(fractions.size()>1)label<<"  [ / ] to step";
            r.drawString(label.str(),float(x),float(y));y+=22;
        }
        std::set<int> seenBraces;
        for(int tag:tile.tags){
            auto rgb=categoryColor(tag);
            auto label=tag?std::to_string(tag):std::string("0 other");
            if(tag<0){
                const int id=1+(-1-tag)/4;
                if(!seenBraces.insert(id).second)continue;
                label="B"+std::to_string(id);
            }
            const double width=11.*label.size()+15.;
            if(x>left&&x+width>right){y+=18;x=left;}
            r.setColor(Color(rgb[0]/255.f,rgb[1]/255.f,rgb[2]/255.f,1.f));
            r.drawString(label,float(x),float(y));x+=width;
        }
        r.setColor(Color(.09f,.11f,.15f,1.f));
    }
};
