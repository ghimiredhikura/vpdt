#include "stdafx.h"
#include "Engine.h"
using namespace cv;
using namespace std;

CROISelection CROISelection::preset(const fs::path& file){
    CROISelection r;
    CString n(file.filename().c_str()); n.MakeLower();
    r.archive=(n==L"daylight.avi"||n==L"night.avi") && fs::is_regular_file(file) &&
        (fs::file_size(file)==58785020||fs::file_size(file)==86856056);
    r.waiting=n.Find(L"standbyarea_")==0;
    r.mode(n==L"night.avi"||r.waiting);
    r.zones[Road]={{0,0},{425,0},{425,239},{0,239}};
    if(r.archive){
        // Coordinates in the camera pane. Boxes and text are burned into the recordings.
        r.zones[Walk]={{99,100},{269,96},{360,220},{48,220}};
        r.zones[Mask]={{0,219},{425,239},{235,0},{425,25}};
        r.zones[Light]=r.night?Points{{145,4},{158,42}}:Points{{147,7},{161,40}};
    } else if(r.waiting) {
        r.zones[Walk]={{91,18},{194,13},{260,237},{7,236}};
        r.zones[Road]=r.zones[Walk];
    } else if(n.Find(L"crossroad_")==0){
        r.zones[Walk]={{1,237},{1,159},{251,21},{396,22},{349,238}};
    }
    return r;
}
void CROISelection::validate() const{
    for(int i=0;i<7;i++){
        auto& z=zones[i];if(z.empty())continue;
        for(auto p:z)if(!Rect(0,0,X,Y).contains(p))throw runtime_error("Point outside image.");
        if(i==Walk||i==Road){
            if(z.size()<3||abs(contourArea(z))<45)throw runtime_error("Select at least three corners of a larger zone.");
        }else{
            if(z.size()%2||(i<Mask && z.size()!=2))throw runtime_error("Select two points.");
            for(size_t j=0;j<z.size();j+=2){
                if(norm(z[j]-z[j+1])<4||((i==Light||i>=Mask)&&Rect(z[j],z[j+1]).area()<12))
                    throw runtime_error("Choose a larger region.");
            }
        }
    }
}
void CROISelection::load(const fs::path& path){
    auto next=*this; next.zones={};
    ifstream in(path);
    int id, count=0; double x,y;
    // VPDT text records: region id, normalized x, normalized y.
    while(in>>ws&&!in.eof()){
        if(!(in>>id>>x>>y)||++count>512||id<0||id>6||!(x>=0&&x<=1&&y>=0&&y<=1))
            throw runtime_error("Invalid ROI file.");
        next.zones[id].emplace_back(cvRound(x*(X-1)),cvRound(y*(Y-1)));
    }
    if(!count)throw runtime_error("ROI file is empty. Current regions preserved.");
    next.validate(); *this=next;
}
void CROISelection::save(const fs::path& path) const{
    ofstream out(path);
    for(int i=0;i<7;i++) for(auto p:zones[i])out<<i<<'\t'<<double(p.x)/(X-1)<<'\t'<<double(p.y)/(Y-1)<<'\n';
    out.close();if(!out)throw runtime_error("Could not write ROI file.");
}
bool CROISelection::inside(int i,Point p)const{
    return zones[i].empty()||pointPolygonTest(zones[i],p,false)>=0;
}
int CROISelection::dpFindLocation(Point p)const{
    if(!zones[Walk].empty() && inside(Walk,p))
        return !zones[PedLine].empty()&&p.y<min(zones[PedLine][0].y,zones[PedLine][1].y)?4:2;
    if(p.x<X/2)return 0;
    return !zones[VehicleLine].empty()&&p.y<min(zones[VehicleLine][0].y,zones[VehicleLine][1].y)?3:1;
}
bool CROISelection::across(int id,Point a,Point b)const{
    auto& z=zones[id]; if(z.empty())return true;
    auto c=z[0],d=z[1];
    double u=(d-c).cross(a-c),v=(d-c).cross(b-c);
    return u!=0 && u*v<=0 && (b-a).cross(c-a)*(b-a).cross(d-a)<=0;
}
void CROISelection::draw(Mat& image,int selected)const{
    Scalar colors[]={{40,205,255},{205,232,65},{233,151,43},{10,157,255},{78,230,70},{116,102,254},{245,90,214}};
    for(int i=0;i<7;i++){
        auto z=zones[i]; if(z.empty()||i==selected)continue;
        for(auto& p:z)p=scaleUp(p);
        if(i==Walk||i==Road)polylines(image,z,true,colors[i],2,LINE_AA);
        else for(size_t j=0;j+1<z.size();j+=2){
            if(i==PedLine||i==VehicleLine)line(image,z[j],z[j+1],colors[i],2,LINE_AA);
            else rectangle(image,z[j],z[j+1],colors[i],2,LINE_AA);
        }
    }
}
