#pragma once

struct FrontierEditor {
    using Drawing=seamCourses::FrontierDrawing;
    struct Sample {double s,in,out;};
    struct Row {
        std::array<std::array<std::optional<double>,2>,2> returns{};
        std::optional<std::array<double,2>> support;
        double half=0;
        std::vector<double> roots;
        std::vector<Sample> samples;

        double gap(double x)const{
            if(samples.empty() || std::abs(x)>half)return NAN;
            double u=x<0?2*half+x:x;
            auto it=std::lower_bound(samples.begin(),samples.end(),u,[](auto a,double b){return a.s<b;});
            if(it==samples.end())it--;
            Sample b=*it,a=it==samples.begin()?b:*(it-1);
            double f=b.s>a.s?(u-a.s)/(b.s-a.s):0;
            double h=a.in+f*(b.in-a.in),g=a.out+f*(b.out-a.out);
            return std::isfinite(h)&&std::isfinite(g)?std::min(h,g):NAN;
        }
    };
    std::vector<Row> rows;
    #include "FrontierFaceEdges.h"
    Drawing draft;
    std::optional<seamCourses::BraceCurveSet> inputCurves;
    int editLevel=0;
    std::vector<Drawing> history;
    bool open=false,commit=false,manual=false;
    double extent=0,target=1,mid=600,scale=1,top=124,bottom=680;
    int drag=-1,side=0,mx=-1,my=-1;
    std::string hint;
    bool extensionMode=false;
    Drawing bodyDrawing;
    Drawing applied()const{
        if(!extensionMode)return draft;
        Drawing body=bodyDrawing;body.braceCurves->extension=draft.braceCurves->json();return body;
    }
    void beginExtension(const Drawing& body,const std::vector<centralTop::ExtensionRow>& chart,double nominal){
        *this=FrontierEditor{};bodyDrawing=body;extensionMode=true;target=nominal;
        seamCourses::BraceCurveSet curves;
        for(size_t i=0;i<chart.size();++i){
            const auto& section=chart[i];auto& row=rows.emplace_back();
            extent=std::max(extent,row.half=section.half);
            for(size_t level=0;level<section.reaches.size()&&level<2;++level){
                const auto& pair=section.reaches[level];
                if(pair[0]<=0 || pair[1]<=0)continue;
                for(int side=0;side<2;++side)curves.levels[level][side].push_back({Drawing::row(i+1,chart.size()),pair[side]});
            }
        }
        curves.supportReturn=curves.levels[0][0].empty();
        inputCurves=curves;
        draft.braceCurves=body.braceCurves->extension.is_null()?curves:seamCourses::BraceCurveSet::read(body.braceCurves->extension);
        open=extent>0;
    }
    bool fixedFar()const{return !extensionMode && draft.braceCurves&&draft.braceCurves->supportReturn;}
    void selectLevel(int level){
        editLevel=fixedFar()?1:level;
        drag=-1;
        if(fixedFar()&&level==0)hint="Division 2 follows the extension support. Edit division 3.";
    }
    void begin(const seamCourses::WallFrontierPreview& p,double nominal,const Rings& sections,const Rings& rails,const std::vector<Rings>& folds){
        *this=FrontierEditor{};
        if(p.height.empty() || p.chartRims.size()!=p.height.size())return;
        target=nominal;draft=p.drawing;manual=draft.complete();
        selectLevel(fixedFar()?1:0);
        for(size_t i=0;i<p.height.size();++i){
            rows.emplace_back();auto& row=rows.back();
            RouteMeasure rim(p.chartRims[i]);row.half=.5*rim.total();
            if(i<p.braceStations.size())row.roots=p.braceStations[i];
            if(i<p.supportStations.size())row.support=p.supportStations[i];
            for(size_t level=0;level<std::min(size_t(2),p.levels.size());++level){
                const auto& marks=p.levels[level].accepted;
                if(i+1>=marks.size())continue;
                for(size_t arm=0;arm<2;++arm)if(marks[i+1][arm]){
                    const double u=rim.nearest(*marks[i+1][arm]);
                    row.returns[level][arm]=u<=row.half?u:u-2*row.half;
                }
            }
            extent=std::max(extent,row.half);
            for(auto& v:p.height[i])row.samples.push_back({rim.nearest(v.lower),v.inner,v.outer});
            std::sort(row.samples.begin(),row.samples.end(),[](auto a,auto b){return a.s<b.s;});
        }
        open=extent>0;
        if(open)buildFaceEdges(p,sections,rails,folds);
    }
    double yAt(double t)const{return bottom-t*(bottom-top);}
    double xAt(int a,double mm)const{return mid+(a?1:-1)*mm*scale;}
    double param(double y)const{return std::clamp((bottom-y)/(bottom-top),0.,1.);}
    size_t index(double t)const{return size_t(std::round(t*(rows.size()-1)));}
    double halfAt(double t)const{
        double s=std::clamp(t,0.,1.)*(rows.size()-1);
        size_t i=size_t(s);
        return rows[i].half+(s-i)*(rows[std::min(i+1,rows.size()-1)].half-rows[i].half);
    }
    template<class Fn> void editSide(int a,Fn fn){
        if(draft.braceCurves)fn(draft.braceCurves->levels[editLevel][a]);
        else fn(draft.curves[a]);
    }
    double knotMM(const Drawing::Knot& k)const{return k.mm;}
    double knotMM(const seamCourses::BraceCurveSet::Knot& k)const{return k.fraction*halfAt(k.t);}
    double storedReach(double t,double mm)const{return draft.braceCurves?mm/halfAt(t):mm;}
    void undo(){drag=-1;if(!history.empty()){draft=history.back();history.pop_back();}if(fixedFar())editLevel=1;hint.clear();}
    void apply(){
        if(draft.braceCurves){
            if(extensionMode)draft.braceCurves->supportReturn=draft.braceCurves->levels[0][0].empty() && draft.braceCurves->levels[0][1].empty();
            if(!extensionMode && !fixedFar()&&draft.braceCurves->levels[0][0].empty()&&draft.braceCurves->levels[0][1].empty()){
                draft.braceCurves->supportReturn=true;selectLevel(1);
            }
            try{draft.braceCurves->validate();}
            catch(const std::exception& e){hint=e.what();return;}
            if(fixedFar() && draft.braceCurves->hasThird()){
                for(size_t i=0;i<rows.size();++i)if(rows[i].support){
                    const double t=Drawing::row(i+1,rows.size());
                    for(int side=0;side<2;++side)if(std::isfinite(rows[i].support->at(side)) &&
                            draft.braceCurves->fraction(1,side,t)*rows[i].half>=rows[i].support->at(side)){
                        hint="Division 3 reaches the support on interval "+std::to_string(i+1)+". Move it closer to the seam.";
                        return;
                    }
                }
            }
        }else if(!draft.complete()){hint="Place at least two points on each side.";return;}
        commit=true;
    }
    void key(unsigned char c){
        if(draft.braceCurves&&(c=='j'||c=='J'||c=='l'||c=='L'))selectLevel(c=='l'||c=='L');
        if(c=='z'||c=='Z')undo();
        if(c=='f'||c=='F')showEdges=!showEdges;
        if(c==32)apply();
    }
    void move(int x,int y){
        mx=x;my=y;
        if(drag<0)return;
        editSide(side,[&](auto& c){
        double t=std::clamp(param(y),drag?c[drag-1].t+1e-6:0.,
                           drag+1<int(c.size())?c[drag+1].t-1e-6:1.);
        c[drag]={t,storedReach(t,std::clamp((side?1:-1)*(x-mid)/scale,0.,halfAt(t)))};
        });
    }
    void press(int b,int state,int x,int y){
        if(b!=0 && b!=1)return;
        drag=-1;mx=x;my=y;
        if(state!=0 || commit)return;
        hint.clear();
        if(draft.braceCurves&&b==0&&y>=bottom+8&&y<=bottom+38&&x>=mid-125&&x<=mid+125){
            selectLevel(x>=mid);return;
        }
        if(y>=16 && y<=48 && b==0){
            int action=int(x-(2*mid-493))/94;
            if(x<2*mid-493 || action>4)return;
            if(action==0)undo();
            if(action==1){
                history.push_back(draft);
                if(draft.braceCurves){
                    draft.braceCurves->levels[editLevel]={};
                    if(extensionMode)hint="Return removed. Apply to slice the extension.";
                    else if(editLevel==0){
                        draft.braceCurves->supportReturn=true;selectLevel(1);
                        hint="Division 2 now follows the extension support. Apply to slice.";
                    }else hint="Division 3 removed. Apply to slice with division 2 only.";
                }
                else draft={};
            }
            if(action==2){
                if(draft.braceCurves){history.push_back(draft);draft.braceCurves=inputCurves;selectLevel(fixedFar()?1:0);hint="Input curves restored. Apply to use them.";}
                else{draft={};commit=true;}
            }
            if(action==3)open=false;
            if(action==4)apply();
            return;
        }
        if(y<top-8 || y>bottom+8)return;
        side=x>=mid;
        double t=param(y),mm=std::abs(x-mid)/scale;
        editSide(side,[&](auto& c){
        for(int j=0;j<int(c.size());++j){
            if(std::hypot(xAt(side,knotMM(c[j]))-x,yAt(c[j].t)-y)>10.)continue;
            history.push_back(draft);
            if(b==1)c.erase(c.begin()+j);else drag=j;
            return;
        }
        if(b!=0 || mm>halfAt(t))return;
        history.push_back(draft);
        for(int j=0;j<int(c.size());++j)if(std::abs(yAt(c[j].t)-yAt(t))<4){
            c[j]={c[j].t,storedReach(c[j].t,mm)};drag=j;return;
        }
        auto it=std::lower_bound(c.begin(),c.end(),t,[](auto p,double v){return p.t<v;});
        drag=int(it-c.begin());c.insert(it,{t,storedReach(t,mm)});
        });
    }
    static std::string fmt(double x){
        std::ostringstream os;os<<std::fixed<<std::setprecision(2)<<x;return os.str();
    }
    void draw(Renderer& r,int method){
        GLint vp[4];glGetIntegerv(GL_VIEWPORT,vp);
        int w=vp[2],h=vp[3];mid=w*.5;bottom=std::max(top+10.,h-94.);
        scale=std::max(1.,mid-63.)/extent;
        glPushAttrib(GL_ALL_ATTRIB_BITS);glDisable(GL_DEPTH_TEST);glDisable(GL_LIGHTING);
        glDisable(GL_CULL_FACE);glDisable(GL_TEXTURE_2D);glPolygonMode(GL_FRONT_AND_BACK,GL_FILL);
        glMatrixMode(GL_PROJECTION);glPushMatrix();glLoadIdentity();glOrtho(0,w,h,0,-1,1);
        glMatrixMode(GL_MODELVIEW);glPushMatrix();glLoadIdentity();
        auto color=[](unsigned c){glColor3ub(c>>16,(c>>8)&255,c&255);};
        auto rect=[&](double x,double y,double x1,double y1,unsigned c){
            color(c);glBegin(GL_QUADS);glVertex2d(x,y);glVertex2d(x1,y);glVertex2d(x1,y1);glVertex2d(x,y1);glEnd();
        };
        auto ink=[&](double g)->unsigned{
            if(!std::isfinite(g))return 0x695b72;
            if(g<target)return 0x7297ef;
            if(g<=2*target)return 0xcbd7e3;
            if(g<=3*target)return 0x27b8bc;
            return 0xffaf51;
        };
        rect(0,0,w,h,0xffffff);
        for(int j=0;j<5;++j){int x=w-493+j*94;rect(x,16,x+86,48,j==4?0x91e3d5:0xe3eaf1);}
        if(!extensionMode)for(int j=0;j<4;++j)rect(24+166*j,78,37+166*j,90,ink(target*(.5+j)));
        double dy=rows.size()==1?bottom-top:(bottom-top)/(rows.size()-1);
        glBegin(GL_QUADS);
        for(size_t i=0;i<rows.size();++i){
            const auto& row=rows[i];double y=yAt(Drawing::row(i+1,rows.size()));
            double y0=std::max(top-4,y-dy*.5),y1=std::min(bottom+4,y+dy*.5);
            int n=std::max(1,int(std::ceil(row.half*scale)));
            for(int j=-n;j<n;++j){
                double dx=scale*row.half/n;
                double u=(j+.5)*row.half/n;
                color(extensionMode?0xe1e8ed:ink(row.gap(u)));
                double l=mid+j*dx;
                glVertex2d(l,y0);glVertex2d(l+dx,y0);
                glVertex2d(l+dx,y1);glVertex2d(l,y1);
            }
        }
        glEnd();
        if(showEdges)drawFaceEdges();
        for(size_t i=0;i<rows.size();++i)for(double u:rows[i].roots){
            double x=mid+u*scale,y=yAt(Drawing::row(i+1,rows.size()));
            rect(x-1.6,y-1.6,x+1.6,y+1.6,0x155445);
        }
        for(double y=top;y<=bottom;y+=10)rect(mid-1,y,mid+1,y+6,0x11283c);
        for(size_t level=0;level<2;++level){
            if(fixedFar() && level==0)continue;
            color(level?0x258739:0x812664);glLineWidth(3);
            glBegin(GL_LINES);
            for(size_t i=1;i<rows.size();++i)for(size_t arm=0;arm<2;++arm){
                const auto& a=rows[i-1].returns[level][arm];
                const auto& b=rows[i].returns[level][arm];
                if(!a||!b)continue;
                glVertex2d(mid+*a*scale,yAt(Drawing::row(i,rows.size())));
                glVertex2d(mid+*b*scale,yAt(Drawing::row(i+1,rows.size())));
            }
            glEnd();
        }
        if(draft.braceCurves){
            if(fixedFar()){
                glLineWidth(2);color(0x9f266f);glBegin(GL_LINES);
                for(size_t i=1;i<rows.size();++i)if(rows[i-1].support&&rows[i].support){
                    for(int side=0;side<2;++side){
                        if(!std::isfinite(rows[i-1].support->at(side))||!std::isfinite(rows[i].support->at(side)))continue;
                        glVertex2d(xAt(side,rows[i-1].support->at(side)),yAt(Drawing::row(i,rows.size())));
                        glVertex2d(xAt(side,rows[i].support->at(side)),yAt(Drawing::row(i+1,rows.size())));
                    }
                }
                glEnd();
            }
            for(int level=fixedFar()?1:0;level<2;++level)for(int a=0;a<2;++a){
                const auto& curve=draft.braceCurves->levels[level][a];
                const unsigned col=level?0x198246:0x9f266f;
                if(curve.size()>1){
                    glLineWidth(level==editLevel?3.f:1.5f);color(col);glBegin(GL_LINE_STRIP);
                    for(int j=0;j<=512;++j){
                        const double t=j/512.;
                        glVertex2d(xAt(a,halfAt(t)*draft.braceCurves->fraction(level,a,t)),yAt(t));
                    }
                    glEnd();
                }
                for(const auto& k:curve){
                    const double x=xAt(a,knotMM(k)),y=yAt(k.t);
                    const double s=level==editLevel?6.:3.;
                    rect(x-s,y-s,x+s,y+s,col);
                    if(level==editLevel)rect(x-3,y-3,x+3,y+3,0xffffff);
                }
            }
            for(int level=0;level<2;++level){
                const double x=mid-125+125*level;
                rect(x,bottom+8,x+124,bottom+38,level==editLevel?(level?0xa4e7ac:0xf1bddd):0xe3eaf1);
            }
        }else for(int a=0;a<2;++a){
            auto& curve=draft.curves[a];unsigned col=a?0x952f99:0xb32c34;
            if(curve.size()>1){
                glLineWidth(3);color(col);glBegin(GL_LINE_STRIP);
                for(int j=0;j<=512;++j){
                    double t=j/512.;glVertex2d(xAt(a,draft.reach(a,t)),yAt(t));
                }
                glEnd();
            }
            for(auto k:curve){
                double x=xAt(a,k.mm),y=yAt(k.t);
                rect(x-6,y-6,x+6,y+6,col);rect(x-3,y-3,x+3,y+3,0xffffff);
            }
        }
        glPopMatrix();glMatrixMode(GL_PROJECTION);glPopMatrix();glMatrixMode(GL_MODELVIEW);glPopAttrib();
        r.setColor(Color(.07,.13,.21,1));
        r.drawString(std::string("FRONTIERS   /   ")+(method==kSlicerHeat?"Heat":method?"Topology":"Harmonic")+"   /   "+
            (extensionMode?"Extension divisions":draft.braceCurves?"Body divisions":manual?"Drawn":"Auto"),24,37);
        const char* labels[]={"Undo","Clear",draft.braceCurves?"Reset":"Auto","Cancel","Apply"};
        for(int j=0;j<5;++j)r.drawString(labels[j],w-472+94*j,37);
        r.drawString(extensionMode?"J or L to select a division  |  Place two points per side  |  Clear to disable  |  Apply to slice":fixedFar()?"Edit division 3  |  Click to add  |  Drag to adjust  |  Right-click to remove  |  Apply to slice and save":
            draft.braceCurves?"J or L to select  |  Clear farther to use support  |  Click to add  |  Drag to adjust  |  Right-click to remove":
            "Click to add  |  Drag to adjust  |  Right-click to remove  |  Two or more points per side  |  U to close",24,64);
        std::string names[]={"< "+fmt(target),fmt(target)+" - "+fmt(2*target),"> "+fmt(2*target),"> "+fmt(3*target)};
        if(!extensionMode)for(int j=0;j<4;++j)r.drawString(names[j]+" mm",44+166*j,90);
        if(!extensionMode)r.drawString(showEdges?"F  Wall edges on":"F  Wall edges off",w-194,90);
        r.drawString("SEAM",mid-19,113);
        r.drawString(extensionMode?"Free":std::to_string(rows.size()),14,top+4);r.drawString(extensionMode?"Contact":"1",14,bottom+4);
        for(int a=0;a<2;++a)editSide(a,[&](const auto& c){
            r.drawString(std::string(a?"Right  /  ":"Left  /  ")+std::to_string(c.size())+" knots",a?w-195:24,h-65);
        });
        if(draft.braceCurves){
            r.drawString(fixedFar()?"Fixed (2)":"J  Farther (2)",mid-119,bottom+29);
            r.drawString("L  Nearer (3)",mid+6,bottom+29);
        }
        std::string info=extensionMode?"Horizontal distance from the extension seam. Bottom is contact, top is free.":"Move over the wall to read the smaller of the two track gaps";
        if(my>=top&&my<=bottom){
            size_t i=index(param(my));double x=(mx-mid)/scale,g=rows[i].gap(x);
            if(std::isfinite(g))info="Interval "+std::to_string(i+1)+"   /   "+fmt(x)+" mm from seam   /   Gap "+fmt(g)+" mm";
        }
        r.drawString(hint.empty()?info:hint,24,h-39);
        if(!extensionMode)r.drawString(std::string(fixedFar()?"Plum: fixed extension support   Green: drawn division 3":
                        "Plum: farther return   Green: nearer return")+"   Dots: brace junctions   F: wall edges",24,h-15);
    }
};
