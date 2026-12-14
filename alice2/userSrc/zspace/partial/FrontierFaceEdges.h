    // Chart coordinates are independent of the viewport and the spline knots.
    struct EdgePoint {double mm,t,half;};
    struct EdgeSegment {EdgePoint a,b;};
    std::vector<EdgeSegment> panelEdges,crossEdges,creaseEdges;
    bool showEdges=true;

    static void edgeSpan(std::vector<EdgeSegment>& dst,EdgePoint a,EdgePoint b){
        // The unroll is cut opposite the reference seam. Split a crossing
        // into two edge fragments instead of drawing across the whole chart.
        if(a.half<=0 || b.half<=0)return;
        double u=a.mm/a.half,v=b.mm/b.half;
        if(std::abs(v-u)<=1.){dst.push_back({a,b});return;}
        double sign=u>0?1.:-1.;
        double f=(sign-u)/(v+2.*sign-u);
        double half=a.half+f*(b.half-a.half),t=a.t+f*(b.t-a.t);
        dst.push_back({a,{sign*half,t,half}});
        dst.push_back({{-sign*half,t,half},b});
    }
    void buildFaceEdges(const seamCourses::WallFrontierPreview& p,
                        const Rings& sections,const Rings& rails,const std::vector<Rings>& folds){
        const size_t n=rows.size(),m=rails.size();
        if(n<2 || m<3 || sections.size()<n || p.railColumns.size()!=m)return;
        std::vector<std::vector<EdgePoint>> grid(m);
        for(size_t i=0;i<n;++i){
            if(sections[i].size()!=m)return;
            RouteMeasure rim(p.chartRims[i]);
            for(size_t j=0;j<m;++j){
                const Point& corner=p.height[i].at(p.railColumns[j]).lower;
                double mm=std::remainder(rim.nearest(corner),rim.total());
                grid[j].push_back({mm,Drawing::row(i+1,n),rows[i].half});
                if(i)edgeSpan(panelEdges,grid[j][i-1],grid[j][i]);
            }
        }
        for(size_t i=0;i+1<n && i<folds.size();++i){
            RouteMeasure a(p.chartRims[i]),b(p.chartRims[i+1]);
            for(const auto& line:folds[i]){
                const double u=std::remainder(a.nearest(line.front()),a.total());
                const double v=std::remainder(b.nearest(line.back()),b.total());
                edgeSpan(creaseEdges,{u,Drawing::row(i+1,n),rows[i].half},
                                     {v,Drawing::row(i+2,n),rows[i+1].half});
            }
        }
        // Locate the original mesh vertices between the selected full
        // sections by distance along each rail. Harmonic sections can
        // intersect neighbouring rails at different fractions of a face.
        std::vector<std::vector<EdgePoint>> nodes(m);
        for(size_t j=0;j<m;++j){
            if(rails[j].size()<2)continue;
            RouteMeasure rail(rails[j]);
            std::vector<double> at;
            for(size_t i=0;i<n;++i)at.push_back(rail.nearest(sections[i][j]));
            if(!std::is_sorted(at.begin(),at.end()))continue;
            for(double station:rail.at){
                auto it=std::upper_bound(at.begin(),at.end(),station);
                if(it==at.begin()){nodes[j].push_back(grid[j].front());continue;}
                if(it==at.end()){nodes[j].push_back(grid[j].back());continue;}
                size_t k=size_t(it-at.begin());
                double f=(station-at[k-1])/(at[k]-at[k-1]);
                auto a=grid[j][k-1],b=grid[j][k];
                double half=a.half+f*(b.half-a.half);
                double u=a.mm/a.half,v=b.mm/b.half;
                double mm=std::remainder(u+f*std::remainder(v-u,2.),2.)*half;
                nodes[j].push_back({mm,a.t+f*(b.t-a.t),half});
            }
        }
        for(size_t j=0;j<m;++j){
            auto& a=nodes[j];auto& b=nodes[(j+1)%m];
            if(a.size()!=b.size())continue;
            for(size_t k=0;k<a.size();++k)edgeSpan(crossEdges,a[k],b[k]);
        }
    }
    void drawFaceEdges()const{
        glPushAttrib(GL_ENABLE_BIT|GL_LINE_BIT|GL_COLOR_BUFFER_BIT|GL_CURRENT_BIT);
        glEnable(GL_BLEND);glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
        glEnable(GL_LINE_SMOOTH);
        auto render=[&](const std::vector<EdgeSegment>& lines,float width,int alpha){
            glLineWidth(width);if(&lines==&creaseEdges)glColor4ub(111,40,160,alpha);else glColor4ub(25,50,73,alpha);
            glBegin(GL_LINES);
            for(const auto& s:lines){
                glVertex2d(mid+s.a.mm*scale,yAt(s.a.t));
                glVertex2d(mid+s.b.mm*scale,yAt(s.b.t));
            }
            glEnd();
        };
        render(crossEdges,1.f,103);
        render(panelEdges,1.5f,182);
        render(creaseEdges,2.5f,240);
        glPopAttrib();
    }
