    bool heightMode=false,showAxes=false;
    GLuint heightList=0;size_t lowCount=0,highCount=0,targetCount=0,unmeasuredCount=0;
    GLuint wallFieldList=0, depositedFieldList=0;
    static constexpr int wallViewCount=5;

    static const char* wallViewName(int index) {
        const char* names[] = {"Wall gaps before insertion", "Raw paired height isolines", "Smoothed isolines on feasible wall spans", "Accepted partial returns", "Deposited heights and actual frontiers"};
        return names[index];
    }

    void drawWallGapField() {
        if (!wallFieldList) {
            wallFieldList = glGenLists(1);
            if (!wallFieldList) return;
            glNewList(wallFieldList, GL_COMPILE);
            glPushAttrib(GL_CURRENT_BIT | GL_ENABLE_BIT | GL_POLYGON_BIT);
            glDisable(GL_LIGHTING);
            glDisable(GL_CULL_FACE);
            glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
            // Clip the two interpolated scalar fields at their physical
            // thresholds. Blending categorical RGB values puts the displayed
            // crossing halfway between stations regardless of their heights.
            using Sample=seamCourses::WallGapSample;
            using Polygon=std::vector<Sample>;
            const double nominal=input.Settings.LayerSpacing;
            auto cut=[](const Polygon& loop,bool outer,double iso,bool above){
                Polygon part;
                if(loop.empty())return part;
                auto value=[&](const Sample& p){return outer?p.outer:p.inner;};
                Sample a=loop.back();
                for(const auto& b:loop){
                    const double x=value(a),y=value(b);
                    if((x>iso)!=(y>iso)){
                        const double f=(iso-x)/(y-x);
                        part.push_back({blend(a.position,b.position,f),0.,
                            a.inner+f*(b.inner-a.inner),a.outer+f*(b.outer-a.outer)});
                    }
                    if((y>iso)==above)part.push_back(b);
                    a=b;
                }
                return part;
            };
            auto fill=[](const Polygon& p,float r,float g,float b){
                glColor3f(r,g,b);
                for(size_t i=2;i<p.size();++i){
                    glVertex3dv(p[0].position.data());glVertex3dv(p[i-1].position.data());glVertex3dv(p[i].position.data());
                }
            };
            auto tri=[&](const Sample& a,const Sample& b,const Sample& c){
                Polygon p{a,b,c};
                for(const auto& v:p)if(!std::isfinite(v.inner)||!std::isfinite(v.outer)){
                    fill(p,.8f,.1f,.55f);return;
                }
                const double lo=nominal-1.e-7,hi=2*nominal+1.e-7;
                for(bool side:{false,true}){
                    fill(cut(p,side,lo,false),.32f,.48f,.95f);
                    p=cut(p,side,lo,true);
                }
                auto low=cut(p,false,hi,false),high=cut(p,false,hi,true);
                fill(cut(low,true,hi,false),.83f,.85f,.88f);
                fill(cut(high,true,hi,false),.65f,.40f,.88f);
                fill(cut(low,true,hi,true),1.f,.72f,.16f);
                auto both=cut(high,true,hi,true);
                for(bool side:{false,true}){
                    fill(cut(both,side,3*nominal,false),.12f,.69f,.78f);
                    both=cut(both,side,3*nominal,true);
                }
                fill(both,1.f,.42f,.12f);
            };
            glBegin(GL_TRIANGLES);
            for(size_t k=1;k<wallPreview.height.size();++k){
                const auto& a=wallPreview.height[k-1];const auto& b=wallPreview.height[k];
                for(size_t j=1;j<a.size();++j){
                    tri(a[j-1],a[j],b[j]);tri(a[j-1],b[j],b[j-1]);
                }
            }
            glEnd();
            glPopAttrib();
            glEndList();
        }
        glCallList(wallFieldList);
        drawReturnOverlay();
    }

    // These lines join the measured ends of actual paired returns only.
    // Preserve holes and use the identical geometry on both field views.
    void drawReturnOverlay(){
        glPushAttrib(GL_CURRENT_BIT|GL_LINE_BIT|GL_ENABLE_BIT|GL_POINT_BIT);
        glDisable(GL_LIGHTING);glDisable(GL_DEPTH_TEST);glLineWidth(2.5f);glPointSize(3.f);
        for(size_t pass=0;pass<wallPreview.levels.size();++pass){
            if(pass==0)glColor3f(.50f,.15f,.39f);else glColor3f(.14f,.53f,.22f);
            const auto& trace=wallPreview.levels[pass].accepted;
            glBegin(GL_LINES);
            for(size_t k=1;k<trace.size();++k)for(int j=0;j<2;++j)
                if(trace[k-1][j]&&trace[k][j]){
                    glVertex3dv(trace[k-1][j]->data());glVertex3dv(trace[k][j]->data());
                }
            glEnd();
            glBegin(GL_POINTS);
            for(auto& pair:trace)for(auto& p:pair)if(p)glVertex3dv(p->data());
            glEnd();
        }
        glPopAttrib();
    }

    // Each deposited cross section has four vertices in PrintMesh order.
    // Colour the actual ribbons and clip spans at a scalar crossing. Neither
    // wall can hide a violation on its partner in the target overlay.
    void drawDepositedField(){
        if(!depositedFieldList){
            zPointArray vertices;zFnMesh mesh(beads);mesh.getVertexPositions(vertices);
            size_t count=0;for(const auto& m:moves)count+=m.targets.size();
            if(vertices.size()!=4*count)throw std::runtime_error("Unexpected PrintMesh target order");
            depositedFieldList=glGenLists(1);
            if(!depositedFieldList)throw std::runtime_error("Cannot cache deposited field");
            glNewList(depositedFieldList,GL_COMPILE);
            glPushAttrib(GL_CURRENT_BIT|GL_POLYGON_BIT|GL_ENABLE_BIT);
            glDisable(GL_LIGHTING);glDisable(GL_CULL_FACE);glPolygonMode(GL_FRONT_AND_BACK,GL_FILL);
            const double lo=input.Settings.LayerSpacing,hi=2*lo;
            size_t base=0;
            auto corner=[&](size_t i)->Point{const auto& v=vertices[i];return Point(v.x,v.y,v.z);};
            glBegin(GL_QUADS);
            for(const auto& m:moves){
                for(size_t i=1;i<m.targets.size();++i){
                    double a=m.targets[i-1].height,b=m.targets[i].height;
                    double knots[4]={0.,1.};int n=2;
                    for(double h:{lo-1.e-7,hi+1.e-7})if((a>h)!=(b>h))knots[n++]=(h-a)/(b-a);
                    std::sort(knots,knots+n);
                    size_t first=4*(base+i-1);
                    for(int j=1;j<n;++j){
                        double u=knots[j-1],v=knots[j],h=a+(b-a)*.5*(u+v);
                        if(h>hi+1.e-7)glColor3f(1.f,.39f,.08f);
                        else if(h<lo-1.e-7)glColor3f(.18f,.49f,1.f);
                        else if(m.role=="partial")glColor3f(.12f,.69f,.78f);
                        else glColor3f(.83f,.85f,.88f);
                        for(int side=0;side<4;++side){
                            size_t x=first+side,y=first+(side+1)%4;
                            Point p=corner(x),q=corner(y),r=corner(x+4),s=corner(y+4);
                            glVertex3dv(blend(p,r,u).data());glVertex3dv(blend(q,s,u).data());
                            glVertex3dv(blend(q,s,v).data());glVertex3dv(blend(p,r,v).data());
                        }
                    }
                }
                base+=m.targets.size();
            }
            glEnd();glPopAttrib();glEndList();
        }
        glCallList(depositedFieldList);drawReturnOverlay();drawHeightTargets();
    }

    void drawWallFrontiers(Renderer& renderer, bool actual, bool contoursOnly) {
        drawGhostInputMesh(view, scene());
        if (actual) {
            for (const auto& move : moves) {
                if (move.role != "partial") continue;
                for (size_t j = 1; j < move.targets.size(); ++j) {
                    const auto& t = move.targets[j];
                    if (t.role != "outer" && t.role != "seam_outer") continue;
                    renderer.drawLine(position(move.targets[j - 1].p), position(t.p),
                                      Color(.40f,.48f,.54f,1), 1);
                }
            }
        }
        if (!actual) {
            for (const auto& [insertion, segment] : wallPreview.demandContours) {
                const auto color = insertion == 1 ? Color(.30f,.66f,.72f,1) :
                                   insertion == 2 ? Color(.91f,.34f,.07f,1) : Color(.68f,.19f,.49f,1);
                renderer.drawLine(position(segment[0]), position(segment[1]), color, 1);
            }
        }
        if (contoursOnly) return;
        for (size_t level = 0; level < wallPreview.levels.size(); ++level) {
            const auto& traces = actual ? wallPreview.levels[level].accepted : wallPreview.levels[level].planned;
            const Color tint = level == 0 ? Color(0,.52f,.68f,1) :
                               level == 1 ? Color(.91f,.34f,.07f,1) : Color(.68f,.19f,.49f,1);
            for (size_t k = 1; k < traces.size(); ++k) {
                for (int arm = 0; arm < 2; ++arm) {
                    if (!traces[k][arm]) continue;
                    const auto point = position(*traces[k][arm]);
                    if (actual) renderer.drawPoint(point, tint, 4);
                    if (traces[k - 1][arm])
                        renderer.drawLine(position(*traces[k - 1][arm]), point, tint, 3);
                }
            }
        }
    }

    void drawHeightTargets(){
        if(!heightList){
            heightList=glGenLists(1);if(!heightList)return;
            targetCount=lowCount=highCount=unmeasuredCount=0;glNewList(heightList,GL_COMPILE);
            glPushAttrib(GL_CURRENT_BIT|GL_ENABLE_BIT|GL_POINT_BIT);
            glDisable(GL_LIGHTING);glDisable(GL_DEPTH_TEST);glPointSize(4);glBegin(GL_POINTS);
            for(const auto& m:moves){
              size_t unseen=0;
              for(size_t i=0;i<m.targets.size();++i){
                const auto& t=m.targets[i];
                ++targetCount;
                const bool noHit=unseen<m.unsupported.size() && m.unsupported[unseen]==i;
                if (noHit) {++unseen; ++unmeasuredCount;}
                const bool low=t.height<input.Settings.LayerSpacing-1e-7;
                const bool high=t.height>2.*input.Settings.LayerSpacing+1e-7;
                if (!noHit || m.matchedHeight) {lowCount+=low;highCount+=high;}
                if (noHit) glColor3f(.9f,0,.54f);
                else if (low) glColor3f(0,.55f,1);
                else if (high) glColor3f(1,.25f,0);
                else continue;
                glVertex3dv(t.p.data());
              }
            }
            glEnd();glPopAttrib();glEndList();
        }
        glCallList(heightList);
    }
    GLuint beadDisplayList=0;
    void clearLayerFields(){
        faceInspector.clear();
        cachedLayer=-1;layerFields.clear();useClock=0;view.fieldPreview.clear();
    }
    void clearBeadDisplay(){
        clearLayerFields();
        if(heightList){glDeleteLists(heightList,1);heightList=0;}targetCount=lowCount=highCount=0;
        if(beadDisplayList)glDeleteLists(beadDisplayList,1);
        beadDisplayList=0;
        if (wallFieldList) glDeleteLists(wallFieldList,1);
        wallFieldList=0;
        if(depositedFieldList)glDeleteLists(depositedFieldList,1);
        depositedFieldList=0;
    }
    void drawBeads(){
        if(!beadDisplayList){
            zFnMesh mesh(beads);
            zPointArray vertices;zIntArray indices,counts;
            mesh.getVertexPositions(vertices);mesh.getPolygonData(indices,counts);
            if(indices.empty())return;
            std::vector<GLfloat> positions;positions.reserve(vertices.size()*3);
            for(const auto& p:vertices)positions.insert(positions.end(),{p.x,p.y,p.z});
            beadDisplayList=glGenLists(1);
            if(!beadDisplayList)throw std::runtime_error("Could not cache print mesh display");
            // PrintMesh emits quads. OpenGL copies the indexed client data
            // into the list at compilation, so subsequent draws only replay it.
            glPushClientAttrib(GL_CLIENT_VERTEX_ARRAY_BIT);
            glEnableClientState(GL_VERTEX_ARRAY);glDisableClientState(GL_COLOR_ARRAY);
            glVertexPointer(3,GL_FLOAT,0,positions.data());
            glNewList(beadDisplayList,GL_COMPILE);
            glPushAttrib(GL_CURRENT_BIT|GL_POLYGON_BIT|GL_ENABLE_BIT|GL_LINE_BIT);
            glDisable(GL_LIGHTING);
            glColor3f(.65f,.65f,.65f);
            glEnable(GL_POLYGON_OFFSET_FILL);glPolygonOffset(1,1);
            glDrawElements(GL_QUADS,static_cast<GLsizei>(indices.size()),GL_UNSIGNED_INT,indices.data());
            glDisable(GL_POLYGON_OFFSET_FILL);
            glPolygonMode(GL_FRONT_AND_BACK,GL_LINE);glLineWidth(1);glColor3f(.05f,.05f,.05f);
            glDrawElements(GL_QUADS,static_cast<GLsizei>(indices.size()),GL_UNSIGNED_INT,indices.data());
            glPopAttrib();glEndList();glPopClientAttrib();
        }
        glCallList(beadDisplayList);
        // Mark centreline spans without contact on the last main bead.
        glPushAttrib(GL_CURRENT_BIT|GL_LINE_BIT|GL_ENABLE_BIT);glDisable(GL_LIGHTING);glDisable(GL_DEPTH_TEST);
        glColor3f(.9f,.15f,.08f);glLineWidth(2.f);glBegin(GL_LINES);
        for(const auto& m:moves)for(auto j:m.unsupported)if(j){
            for(size_t i:{j-1,j}){const auto& t=m.targets[i];Point p=t.p-t.height*t.axis;glVertex3d(p.x(),p.y(),p.z());}}
        glEnd();glPopAttrib();
    }
    // Opposite braced seam arms belong to one insertion interval. Each keeps
    // its original travel break and its own sampled path / minimap edges.
    std::pair<int,int> inspectionRange(int i)const{
        if(i<0||i>=int(moves.size()))return {i,i};
        // Show brace runs with the half wall or, if absent, the receiving wall.
        auto brace=[&](int j){const auto& m=moves[j];return m.role=="partial"&&!m.targets.empty()&&m.targets.front().role=="brace_partial";};
        int a=i,b=i,n=int(moves.size());
        if(brace(i)){
            while(a>0&&brace(a-1))--a;
            while(b+1<n&&brace(b+1))++b;
            if(a>0&&moves[a-1].role=="partial")--a;
            else if(b+1<n)++b;
        }else if(moves[i].role=="partial"){
            while(b+1<n&&brace(b+1))++b;
        }else{
            while(a>0&&brace(a-1))--a;
            if(a>0&&moves[a-1].role=="partial")a=i;
        }
        if(moves[a].seamArm==1&&a>0&&moves[a-1].seamArm==0)--a;
        if(moves[b].seamArm==0&&b+1<n&&moves[b+1].seamArm==1){
            ++b;while(b+1<n&&brace(b+1))++b;
        }
        return {a,b};

    }
    const LayerFields& cacheLayer(int index){
        auto [first,last]=inspectionRange(index);index=first;
        if(auto it=layerFields.find(index);it!=layerFields.end()){
            if(cachedLayer!=index)view.fieldPreview.selectLayerGrid(it->second.grid);
            cachedLayer=index;it->second.used=++useClock;
            return it->second;
        }
        LayerFields fields;
        auto& projectedRaw=fields.raw;
        auto& projectedSamples=fields.samples;
        Course course=raw.at(first+1);for(int j=first+1;j<=last;++j){const auto& other=raw.at(j+1);course.insert(course.end(),other.begin(),other.end());}
        Eigen::Vector2d lo=course.front().points.front().head<2>(),hi=lo;
        auto snapshot=[&](const Line& pts,const std::string& role){
            InspectorPath snap;
            for(const auto& p:pts){
                int i=int(snap.Points.size());snap.Points.emplace_back(p.x(),p.y(),0);
                snap.TrackIds.push_back(role=="outer"||role.ends_with("_outer"));
                if(i){snap.EdgeConnects.push_back(i-1);snap.EdgeConnects.push_back(i);}
                lo=lo.cwiseMin(p.head<2>());hi=hi.cwiseMax(p.head<2>());
            }
            return snap;
        };
        for(const auto& stroke:course)projectedRaw.push_back(snapshot(stroke.points,stroke.role));
        for(const auto& move:moves)if(move.layer>=first&&move.layer<=last){Line pts;for(const auto& t:move.targets)pts.push_back(t.p);projectedSamples.push_back(snapshot(pts,move.role));}
        lo.array()-=35;hi.array()+=35;
        // The HUD is at most 440 pixels across. Sample only its visible
        // resolution, leaving the solve grid and 3D paths untouched.
        const double cell=std::max(double(input.Settings.FieldCellSize),(hi-lo).maxCoeff()/439.);
        const int nx=std::clamp(int(std::ceil((hi.x()-lo.x())/cell))+1,2,440);
        const int ny=std::clamp(int(std::ceil((hi.y()-lo.y())/cell))+1,2,440);
        const zPoint start(lo.x(),lo.y(),0),end(hi.x(),hi.y(),0);
        const zPoint step((end.x-start.x)/(nx-1),(end.y-start.y)/(ny-1),0);
        zPointArray points;points.reserve(size_t(nx)*ny);
        for(int x=0;x<nx;++x)for(int y=0;y<ny;++y)
            points.emplace_back(start.x+x*step.x,start.y+y*step.y,0);
        fields.grid=alice2::slicing::fieldGridSnapshot(std::move(points),nx,ny);
        const auto& positions=fields.grid.Positions;
        fields.path.resize(positions.size());fields.width.resize(positions.size());
        const CourseMinimap map(course);
        // Keep the UI responsive without taking over the machine.
        const int samples=int(positions.size());
#ifdef _OPENMP
#pragma omp parallel for num_threads(2) schedule(static) if(samples>65536)
#endif
        for(int i=0;i<samples;++i){
            const auto [distance,width]=map.sample(positions[i].x,positions[i].y);
            fields.path[i]=distance;fields.width[i]=width;
        }
        view.widthPalette={zTsField::printedWidth(input.Settings.BracingWidth,false,input.Settings.DoubleBoundary,input.Settings.OverlapWidth),
                           zTsField::printedWidth(input.Settings.BoundaryWidth.front(),true,input.Settings.DoubleBoundary,input.Settings.OverlapWidth)};
        if(layerFields.size()>=6){
            auto oldest=std::min_element(layerFields.begin(),layerFields.end(),
                [](const auto& a,const auto& b){return a.second.used<b.second.used;});
            layerFields.erase(oldest);
        }
        fields.used=++useClock;
        view.fieldPreview.selectLayerGrid(fields.grid);
        cachedLayer=index;
        return layerFields.emplace(index,std::move(fields)).first->second;
    }
    void paths(int index,bool samples,bool rawView,bool roles){
        const auto color=[&](const std::string& role){
            if(role=="brace_partial")glColor3f(.05f,.65f,.4f);
            else if(roles&&role.find("brace")!=std::string::npos)glColor3f(1,.45f,0);
            else if(role=="outer"||role.ends_with("_outer"))glColor3f(1,.4f,.75f);
            else glColor3f(.1f,.35f,.95f);
        };
        auto [first,last]=inspectionRange(index);
        glPushAttrib(GL_CURRENT_BIT|GL_LINE_BIT|GL_POINT_BIT|GL_DEPTH_BUFFER_BIT|GL_ENABLE_BIT);
        if(index>=0){glDisable(GL_DEPTH_TEST);glDepthMask(GL_FALSE);glDisable(GL_LIGHTING);}
        glLineWidth(3);
        glBegin(GL_LINES);
        if(rawView){
            for(int j=first;j<=last;++j)for(const auto& s:raw.at(j+1)){
                color(s.role);
                for(size_t i=1;i<s.points.size();++i){
                    glVertex3dv(s.points[i-1].data());glVertex3dv(s.points[i].data());
                }
            }
        }else for(const auto& m:moves)if(index<0||(m.layer>=first&&m.layer<=last)){
            if(roles&&bodyFieldChart&&!m.faceRuns.empty()){
                for(size_t j=0;j+1<m.targets.size();++j){
                    const auto& t=m.targets[j];
                    const auto c=categoryColor(t.outgoingInnerOwner?t.outgoingInnerOwner:t.outgoingFaceTag);glColor3ubv(c.data());
                    glVertex3dv(t.p.data());glVertex3dv(m.targets[j+1].p.data());
                }
                continue;
            }
            for(size_t i=1;i<m.targets.size();++i){
                color(m.targets[i].role);
                glVertex3dv(m.targets[i-1].p.data());glVertex3dv(m.targets[i].p.data());
            }
        }
        glEnd();
        if(samples){
            const bool colored=roles&&bodyFieldChart;
            glDepthFunc(GL_LEQUAL);glPointSize(colored?4.f:index<0?5.f:2.f);glColor3f(0,0,0);glBegin(GL_POINTS);
            for(const auto& m:moves)if(index<0||(m.layer>=first&&m.layer<=last))
                for(const auto& t:m.targets){
                    if(colored){const auto c=categoryColor(t.outgoingInnerOwner?t.outgoingInnerOwner:t.outgoingFaceTag);glColor3ubv(c.data());}
                    glVertex3dv(t.p.data());
                }
            glEnd();
        }
        if(index>=0 && bodyFieldChart && mode==displayModeCount(method)-1){
            glPointSize(9.f);glColor3ub(255,217,0);glBegin(GL_POINTS);
            for(int j=first;j<=last;++j){
                const auto& move=moves.at(j);
                for(const auto& t:move.targets)
                    if(t.faceTagFeature||t.innerFeature)glVertex3dv(t.p.data());
            }
            glEnd();
        }
        glPopAttrib();
    }
    bool guidanceView()const{
        if(!ready||heightMode||method<0||moves.empty()||wallRails.empty())return false;
        int count=displayModeCount(method);
        return (mode>=2&&mode<count-5) || (mode>=count&&!wallPreview.empty());
    }
    void drawWallEdges()const{
        glPushAttrib(GL_CURRENT_BIT|GL_ENABLE_BIT|GL_LINE_BIT|GL_DEPTH_BUFFER_BIT|GL_COLOR_BUFFER_BIT);
        glDisable(GL_LIGHTING);glEnable(GL_BLEND);glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);glDepthFunc(GL_LEQUAL);
        glLineWidth(1.f);glColor4ub(34,57,78,125);glBegin(GL_LINES);
        for(size_t i=0;i<wallRails.size();++i){
            const auto& a=wallRails[i];const auto& b=wallRails[(i+1)%wallRails.size()];
            if(a.size()!=b.size())continue;
            for(size_t j=0;j<a.size();++j){glVertex3dv(a[j].data());glVertex3dv(b[j].data());}
        }
        glEnd();glLineWidth(2.f);glColor4ub(25,50,73,220);
        for(const auto& rail:wallRails){
            glBegin(GL_LINE_STRIP);for(const auto& p:rail)glVertex3dv(p.data());glEnd();
        }
        glLineWidth(2.5f);glColor4ub(111,40,160,245);glBegin(GL_LINES);
        for(const auto& row:wallFolds)for(const auto& line:row){
            glVertex3dv(line.front().data());glVertex3dv(line.back().data());
        }
        glEnd();glPopAttrib();
    }
    int isoStart(int count)const{return count+(wallPreview.empty()?0:wallViewCount);}
  void cacheHeatSurface() {
    const auto &tet = view.slicer->getTetVolume();
    view.heatEdges={};
    using Edge = std::pair<int,int>;
    std::array<std::set<Edge>,2> edges;
    for (int side = 0; side < 2; ++side) {
      const auto &faces = side ? tet.HeatSurface.Triangles : tet.Surface.Triangles;
      for (const auto &v : faces)
        for (int i = 0; i < 3; ++i)
          edges[side].insert(std::minmax(v[i],v[(i+1)%3]));
    }
    for (int side = 0; side < 2; ++side)
      for (const auto &e : edges[side])
        view.heatEdges[side].push_back({e.first,e.second,view.slicerChoice == kSlicerHeat && !edges[1-side].count(e)});
  }

  void drawHeatSurface(Renderer &renderer, bool after) {
    const auto &tet = view.slicer->getTetVolume();
    const auto &points = tet.Surface.Positions;
    const auto &edges = view.heatEdges[after];
    const Color changed = after ? Color(0.0f,0.62f,0.34f,1) : Color(0.94f,0.31f,0.04f,1);
    const auto point = [&](int i) { return Vec3(points[i].x,points[i].y,points[i].z); };
    const auto xyz = [](const Eigen::Vector3d &v) { return Vec3(float(v.x()),float(v.y()),float(v.z())); };
    for (const auto &e : edges) {
      if (after && e.changed) {
        const auto &path = tet.HeatSurface.Paths.at({e.a,e.b});
        for (size_t i = 1; i < path.size(); ++i)
          renderer.drawLine(xyz(path[i-1]), xyz(path[i]), changed, 3.5f);
      } else {
        renderer.drawLine(point(e.a), point(e.b), e.changed ? changed : Color(0.27f,0.34f,0.45f,1),
                          e.changed ? 3.5f : 1.0f);
      }
    }
  }
    void drawQuadInput(Renderer& r,bool remeshed){
        auto wire=[&](zObjMesh& mesh,Color color){
            zPointArray points;zIntArray ids,sizes;
            zFnMesh fn(mesh);fn.getVertexPositions(points);fn.getPolygonData(ids,sizes);
            auto vertex=[&](size_t i){const auto& p=points.at(ids.at(i));return Vec3(p.x,p.y,p.z);};
            size_t off=0;
            for(int n:sizes){
                for(int j=0;j<n;++j)r.drawLine(vertex(off+j),vertex(off+(j+1)%n),color,1.f);
                off+=n;
            }
        };
        wire(remeshed?input.Block:topologyBlock,Color(.21,.30,.40,1));
        const Color top(.82,.32,.11,1);
        if(remeshed)wire(extension,top);
        else{
            const auto& data=geometry.at("centralTop");
            const auto a=readLine(data.at("contact")),b=readLine(data.at("free"));
            for(size_t i=0;i<a.size();++i){
                size_t j=(i+1)%a.size();
                r.drawLine(position(a[i]),position(a[j]),top,2.f);
                r.drawLine(position(b[i]),position(b[j]),top,2.f);
                r.drawLine(position(a[i]),position(b[i]),top,2.f);
            }
        }
    }
    int quadViews()const{return geometry.contains("extensionRailIds")?2:0;}
    void renderView(Renderer& r){
        if(!ready)return;
        int count=displayModeCount(method);
        if(heightMode&&!moves.empty()){drawBeads();drawHeightTargets();return;}
        if(method<0||mode==0){drawInputPreview(view,scene());return;}
        if(quadViews() && mode>=isoStart(count)){drawQuadInput(r,mode>isoStart(count));return;}
        if (mode >= count && !wallPreview.empty()) {
            if (mode == count) drawWallGapField();
            else if(mode==count+4)drawDepositedField();
            else drawWallFrontiers(r, mode == count + 3, mode == count + 1);
            return;
        }
        if(mode==1){drawInputColored(view,scene());drawBracingGraph(view,scene());return;}
        if(moves.empty())return;
        if(mode<count-5){
            if(method==kSlicerTopology){if(mode==2)drawVLoops(view,scene());else drawSectionMeshes(view,scene());}
            else if(mode==2 || (method==kSlicerHeat && mode==3))drawHeatSurface(r,mode==3);
            else if(mode==3+(method==kSlicerHeat))drawTetWireframe(view,scene());
            else if(mode==5+(method==kSlicerHeat)){drawFailedTraces(view,scene(),r);drawTopSuccessTraces(view,scene(),r);}
            else for(const auto& ring:sections)for(size_t i=0;i<ring.size();++i)r.drawLine(position(ring[i]),position(ring[(i+1)%ring.size()]),Color(.1,.3,.9,1),1);
            return;
        }
        if(mode==count-4){
            if(r.getSceneRenderMode()==SceneRenderMode::Regular)drawBeads();
            else{
                zDisplayMeshSetting style;style.showEdges=style.showFaces=true;
                style.showVertices=false;style.faceColor=Color(.65,.65,.65,1);scene().draw(beads,style);
            }
            return;
        }
        const bool overview=mode==count-5,rawView=mode==count-2,roles=mode==count-1;
        int index=overview?0:layer;drawGhostInputMesh(view,scene());paths(overview?-1:index,!rawView,rawView,roles);
        if(showAxes&&mode==count-3){auto [a,b]=inspectionRange(index);
            for(int j=a;j<=b;++j)for(const auto& t:moves.at(j).targets){
                Point tip=t.p+25.*t.axis;r.drawLine(position(t.p),position(tip),Color(0,.55f,.55f,1),1);
            }
        }
        if(mode>=count-3&&bodyFieldChart){
            const auto& m=moves.at(index);
            faceInspector.select(index,m);
            const double f=faceInspector.fractions[faceInspector.selected];
            const auto& tile=faceInspector.get(index,f,input.Settings.FieldCellSize,m,raw.at(index+1),[&](){
                if(m.role=="extension" || m.role=="extension_partial")return frontierUSD::UpperFeatureField(geometry,m,input).chart();
                return bodyFieldChart?bodyFieldChart(index,f):frontierUSD::FaceFieldChart{};
            });
            faceInspector.draw(r,tile,m,rawView,roles);
            return;
        }
        const auto& fields=cacheLayer(index);
        std::string label=std::string(rawView?"Raw course":overview?"TCP path":"Sampled path")+" (layer "+std::to_string(index)+", XY)";
        view.drawFieldMinimap(r,grid,fields.path,fields.width,label.c_str(),rawView?&fields.raw:&fields.samples,!rawView,cachedLayer);
        if(roles)r.drawString(method==kSlicerTopology ?
            "Brace width: orange | Inner: blue | Outer: pink | Face-tag changes: green" :
            "Brace width: orange | Inner: blue | Outer: pink",10,114);
    }
public:
    std::string getName() const override{return "Braced corner | Global";}
#include "AssemblyPreview.h"
    void setup() override{
        scene().setBackgroundColor(Color(1,1,1,1));scene().setShowGrid(false);scene().setShowAxes(false);
        if(const char* root=std::getenv("ALICE_ASSEMBLY_ROOT")){
            assemblyRoot=root;
            loadAssembly(std::filesystem::exists(assemblyRoot/"Topology"/"Assembly_original.usdc")?1:0);
            return;
        }
        view.ui=std::make_unique<SimpleUI>(ISketch::input());view.ui->setTheme(SimpleUI::UITheme::Dark);
        view.ui->addButtonGroup({"Draw frontiers (u)"},{10,661},220,26,0,penAction);
        view.ui->addSliderInt("Frontier smoothness",{10,307},176,0,100,smoothSetting);
        view.ui->addSliderInt("Allow below min (%)",{10,349},176,0,20,allowPercent);
        view.ui->addButtonGroup({"Apply","Strict"},{10,370},106,26,8,frontierAction);
        view.ui->addButtonGroup({"Import USD"},{10,440},220,26,0,importAction);
        view.ui->addButtonGroup({"Harmonic","Topology","Heat"},{10,480},106,26,8,method);
        seamPreview=true;

        if(const char* h=std::getenv("ALICE_SHOW_HEIGHT"))heightMode=std::string(h)=="1";

        view.ui->addToggle("Outside height domain (H)",{10,242,220,30},heightMode);
        view.ui->addButtonGroup({"Export toolpath USDA"},{10,520},220,26,0,exportAction);
        view.ui->addToggle("Original input location",{10,555,220,26},inputLocation);

        try{
            wchar_t exe[32768];auto n=GetModuleFileNameW(nullptr,exe,32768);folder=std::filesystem::path(std::wstring(exe,n)).parent_path()/"stacked-input";
            const char* asset=std::getenv("ALICE_STACKED_INPUT");if(asset)load(std::filesystem::path(asset));else status="Import a V3 StackedJob USD";
            if(const char* m=std::getenv("ALICE_STACKED_METHOD"))method=std::string(m)=="heat"?kSlicerHeat:std::string(m)=="harmonic"?0:1;
        }catch(const std::exception& e){status=e.what();std::cerr<<status<<std::endl;if(std::getenv("ALICE_BRACE_TEST"))std::exit(2);}
    }
    void cleanup() override{clearBeadDisplay();}
    void update(float) override{
        if(!assemblyRoot.empty()){
            if(assemblyTask.valid() && assemblyTask.wait_for(std::chrono::milliseconds(0))==std::future_status::ready){
                try{assemblyMessage="Saved "+assemblyTask.get();}
                catch(const std::exception& e){assemblyMessage=e.what();}
            }
            return;
        }
        try{
            applyLocation();
            if(penAction==0){penAction=-1;togglePen();}
            if(editor.commit){
                editor.commit=false;
                const auto previous=drawings[method];
                drawings[method]=editor.applied();
                editor.open=false;
                run(isFieldSlicer(method));
                if(editor.draft.braceCurves){
                    if(moves.empty()){
                        const std::string message=status;
                        drawings[method]=previous;
                        run(isFieldSlicer(method));
                        editor.open=true;editor.hint=message;
                        return;
                    }
                    const auto saved=*drawings[method].braceCurves;
                    for(auto& other:drawings)other.braceCurves=saved;
                    previews={};
                    saveBraceDrawing(saved);
                }
                if(!wallPreview.empty()){heightMode=false;mode=displayModeCount(method)+3;}
                return;
            }
            if(editor.open)return;
            if(importAction==0){importAction=-1;auto file=dialog(false);if(!file.empty())load(file);}
            if(shownExtension!=localExtension){shownExtension=localExtension;lastMethod=-1;}
            if(shownSeamPreview!=seamPreview){shownSeamPreview=seamPreview;lastMethod=-1;}
            if(frontierAction>=0){
                if(frontierAction==1){allowPercent=0;smoothSetting=0;}
                frontierAction=-1;
                if(ready&&seamPreview&&!printExtension&&input.Settings.DoubleBoundary&&method>=0){
                    int saved=mode;run(isFieldSlicer(method));
                    if(!wallPreview.empty())mode=saved;
                }else status="Choose a double-wall main block and a slicing method.";
            }
            if(method!=lastMethod){
                if(ready && method>=0){
                    stashPreview(lastMethod);
                    clearBeadDisplay();
                    view.invalidateResults();
                    if(!restorePreview())run(isFieldSlicer(method));
                }
                lastMethod=method;
            }
            if(exportAction==0){
                exportAction=-1;
                if(moves.empty()){status="Slice before exporting.";return;}
                auto file=dialog(true);
                if(!file.empty())exportToolpath(file);
            }
        }catch(const std::exception& e){status=e.what();}
    }
    bool onMousePress(int b,int s,int x,int y) override{if(editor.open){
            if(b>=0 && b<=2)ISketch::input().setMouseButton(b==0?MouseButton::Left:b==1?MouseButton::Right:MouseButton::Middle,KeyState::Released);
            editor.press(b,s,x,y);return true;
        }return view.ui && view.ui->onMousePress(b,s,x,y);}
    bool onMouseMove(int x,int y) override{if(inspect){mapMouseX=x;mapMouseY=y;return false;}if(editor.open){editor.move(x,y);return true;}return view.ui && view.ui->onMouseMove(x,y);}
    bool onKeyPress(unsigned char key,int,int) override{
        if(!assemblyRoot.empty()){
            if(inspectKey(key))return true;
            if(key=='r'||key=='R')computeAssembly();
            if(key=='h'||key=='H')loadAssembly(0);
            if(key=='t'||key=='T')loadAssembly(1);
            if(key=='a'||key=='A')assemblyBlock=-1;
            if(key==']')selectAssemblyBlock(1);
            if(key=='[')selectAssemblyBlock(-1);
            return true;
        }
        if(key=='u'||key=='U'){togglePen(key=='U');return true;}
        if(editor.open){editor.key(key);showWallEdges=editor.showEdges;return true;}
        if(method<0)return false;
        if(key=='f'||key=='F'){showWallEdges=!showWallEdges;return true;}
        int count=displayModeCount(method);
        if((key=='['||key==']')&&bodyFieldChart&&mode>=count-3&&mode<count&&!moves.empty()){
            faceInspector.select(layer,moves.at(layer));faceInspector.step(key==']');return true;
        }
        if((key=='n'||key=='N')&&!moves.empty()){showAxes=!showAxes;heightMode=false;mode=count-3;return true;}
        if(key=='h'||key=='H'){heightMode=!heightMode;return true;}
        if((key=='b'||key=='B')&&seamPreview&&!moves.empty()){
            for(size_t i=1;i<=moves.size();++i){
                size_t j=(size_t(inspectionRange(layer).second)+i)%moves.size();
                if(containsBrace(moves[j])){layer=inspectionRange(int(j)).first;heightMode=false;mode=count-3;return true;}
            }
            status="No brace partials in this preview.";return true;
        }
        if((key=='t'||key=='T')&&seamPreview){
            for(size_t j=moves.size();j;--j)if((moves[j-1].role=="partial"&&!isBracePartial(moves[j-1]))||moves[j-1].role=="wall_refinement"){layer=inspectionRange(int(j-1)).first;heightMode=false;mode=count-3;return true;}
        }
        if((key=='p'||key=='P')&&seamPreview&&!moves.empty()){
            size_t first=size_t(std::max(0,inspectionRange(layer).second));
            for(size_t i=1;i<=moves.size();++i){size_t j=(first+i)%moves.size();
                if(moves[j].role=="partial"&&!isBracePartial(moves[j])){layer=inspectionRange(int(j)).first;heightMode=false;mode=count-3;return true;}}
            status="No seam partial passed the sampled height check.";return true;
        }

        if(key=='k'||key=='K'){
            int mesh=count-4,idx=heightMode?mesh+1:mode+(mode>mesh);
            const int cycleSize=isoStart(count)+1+quadViews();
            idx=(idx+cycleSize+(key=='k'?1:-1))%cycleSize;heightMode=idx==mesh+1;
            mode=idx<=mesh?idx:idx-1;return true;
        }
        if((key==201||key==203)&&mode>=count-3&&mode<count&&!moves.empty()){auto [a,b]=inspectionRange(layer);layer=inspectionRange(std::clamp(key==201?b+1:a-1,0,moves.back().layer)).first;return true;}
        return false;
    }
    void draw(Renderer& r,Camera&) override{
        if(!assemblyRoot.empty()){drawAssembly(r);return;}
        if(editor.open){editor.draw(r,method);return;}
        glMatrixMode(GL_MODELVIEW);glPushMatrix();
        if(inputLocation)glMultMatrixd(displayFrame.matrix().data());
        renderView(r);if(showWallEdges&&guidanceView())drawWallEdges();if(ready)drawSlotAnchor(view,scene(),r);
        glMatrixMode(GL_MODELVIEW);glPopMatrix();r.setColor(Color(.08,.09,.12,1));r.drawString(getName(),10,28);
        int count=displayModeCount(method);
        std::string name=displayModeName(method,mode);
        const bool wallView = mode >= count && mode<isoStart(count) && !wallPreview.empty();
        if(quadViews() && mode>=isoStart(count))name=mode==isoStart(count)?"Original body and extension":"QuadRemesh body and extension";
        if(quadViews() && mode==1)name="QuadRemesh body | FaceTags";
        const int cycleSize=isoStart(count)+1+quadViews();
        if (wallView) name = wallViewName(mode - count);
        const bool drawn=wallPreview.drawing.complete();
        if(wallView && drawn && mode>=count+2)
            name=mode==count+2?"Drawn frontiers and isolines":mode==count+3?"Drawn frontiers and partial paths":"Deposited heights";
        if(isFieldSlicer(method)&&mode==4+(method==kSlicerHeat))name="Wall sections";
        if(method>=0&&mode==count-1)name=bodyFieldChart?"FaceTag ownership and feature points":"Width ownership per layer";
        if(method>=0&&mode==count-2)name="Raw course per layer";
        if(heightMode&&!moves.empty())r.drawString("Target heights on print mesh | All courses | H to close",10,50);
        else r.drawString("'k'/'K' cycle display ("+std::to_string(mode+1+(mode>count-4))+"/"+std::to_string(cycleSize)+"): "+name+" | H: height domain",10,50);
        if(guidanceView())r.drawString(!showWallEdges?"F  Wall edges off":wallFolds.empty()?"F  Wall edges on":"F  Wall edges on   |   Purple  3D creases",10,158);
        if(!heightMode&&bodyFieldChart&&mode==count-1)
            r.drawString("Yellow: 2D wall and brace field transitions | Up/down: layer",10,114);
        r.drawString(status,10,70);if(!heightMode&&method>=0&&mode>=count-3&&mode<count){auto [a,b]=inspectionRange(layer);r.drawString(a!=b?"Up/down: strokes "+std::to_string(a)+" through "+std::to_string(b)+" | separate extrusion moves":"Up/down: layer "+std::to_string(layer)+(layer>=0&&size_t(layer)<moves.size()&&containsBrace(moves[layer])?" | Brace partial":""),10,92);}
        if(mode>=count-3 && mode<count && layer>=0 && size_t(layer)<moves.size() && !moves[layer].trimReview.empty())
            r.drawString("Brace pairs, max height error in mm (keep/skip): "+moves[layer].trimReview,10,138);
        if(mode>=count-3 && mode<count && layer>=0 && size_t(layer)<moves.size() && !moves[layer].localReview.empty())
            r.drawString(moves[layer].localReview,10,158);
        if(seamPreview && method>=0)r.drawString("Preview only | N: TCP axes | P: wall pair | B: brace partial | u: body divisions | U: extension | T: highest wall pair",10,184);
        if(heightMode&&!moves.empty()){
            auto number=[](double v){std::ostringstream out;out<<v;return out.str();};r.drawString("Blue <"+number(input.Settings.LayerSpacing)+" mm: "+std::to_string(lowCount)+" | Orange >"+number(2.*input.Settings.LayerSpacing)+" mm: "+std::to_string(highCount)+" | Total: "+std::to_string(targetCount),10,209);
        }
        if (wallView && !heightMode && drawn){
            r.drawString("Exact spline preview | Height and support are diagnostic | H for out-of-range points",10,114);
        }else if (wallView && !heightMode) {
            if (mode == count)
                r.drawString("Before | Cyan: both high | Orange: both 3x+ | Plum: farther return | Green: nearer return",10,114);
            else if (mode == count + 1)
                r.drawString("Raw paired wall gaps | Cyan: 2x nominal | Orange: 3x | Purple: higher",10,114);
            else if (mode == count + 2)
                r.drawString("Thin: height contours | Thick: constrained return plan | Gaps: no feasible pair",10,114);
            else if(mode==count+4){
                r.drawString("After | Cyan: partial | Navy: actual returns | Orange: high | Blue: low",10,114);
                r.drawString("Below "+std::to_string(lowCount)+" | Above "+std::to_string(highCount)+" | Total "+std::to_string(targetCount),10,136);
            }else
                r.drawString("Dots: accepted return locations | Breaks: no accepted return | Grey: outer partial paths",10,114);
        }
        if(showAxes&&!heightMode&&mode==count-3)r.drawString("TCP axes | cyan, 25 mm | N to hide | Up/down to step",10,114);
        if(seamPreview&&!wallPreview.empty()){
            std::ostringstream msg;msg<<std::fixed<<std::setprecision(2)<<"Floor "<<input.Settings.LayerSpacing*(1.-allowPercent/100.)<<" mm";
            if(smoothSetting!=appliedSmooth||allowPercent!=appliedAllowance)msg<<" * Apply";
            r.drawString(msg.str(),10,418);
        }
        view.ui->draw(r);
    }
