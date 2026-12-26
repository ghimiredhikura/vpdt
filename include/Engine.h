#pragma once
#include "reader.hpp"
namespace fs=std::filesystem;
constexpr int X=426, Y=240;
using Points=std::vector<cv::Point>;
enum Region {Light, Walk, Road, VehicleLine, PedLine, Mask, Shadow};
struct CROISelection {
    std::array<Points,7> zones;
    bool night=false, archive=false, waiting=false;
    int edge=20,ncc=75;
    void mode(bool dark){night=dark;edge=dark?35:20;ncc=dark?60:75;}
    static CROISelection preset(const fs::path&);
    void load(const fs::path&);
    void save(const fs::path&) const;
    void validate() const;
    int dpFindLocation(cv::Point) const;
    bool inside(int,cv::Point) const;
    bool across(int,cv::Point,cv::Point) const;
    void draw(cv::Mat&,int selected=-1) const;
};
struct Object {
    int id=-1,cntID=0,entryFlag=0,curPosFlag=0,entryPtCount[5]{},ped0veh1[2]{},ruleId=0;
    double mDist=0,mAngle=-1;
    cv::Rect rOld,rNew;
    Points pTrace;
    cv::Point2f velocity{};
    int misses=0,hits=0;
    bool alert=false;
};
struct CRectangleTracking {
    int next=1;
    std::vector<Object> mTObj;
    double dpRectangleOverlappingPercentage(cv::Rect,cv::Rect);
    void dpDoTracking(const std::vector<cv::Rect>&,const CROISelection&,const cv::Mat&);
    void dpResultVerification2(const cv::Mat&);
};
struct CTrafficLight {
    int last=2, streak=0;
    int dpTrafficSignalDetection(const cv::Mat&);
};
struct Pixel {
    cv::Vec3f mean[2]{};
    float var[2]{100,100},weight[2]{1,0};
};
struct Engine {
    CROISelection roi;
    CRectangleTracking tracker;
    CTrafficLight lamp;
    cv::Mat previousGray,activity,current,bg,foreground,refined,masked,edges,alpha,area,shadow,overlay,signal;
    // Reuse background statistics until the next model update.
    cv::Mat bgGray, bgGradient, bgFloat, bgMean, bgVariance;
    bool backgroundChanged=true;
    std::vector<Pixel> model;
    int frame=0,light=2,ped=0,veh=0,alerts=0,warning[2]{};
    bool detect=true,learn=true,show=false,nativeTracks=false;
    explicit Engine(CROISelection);
    void GenerateBG_3D_GMM();
    void dpForgroundDetection();
    void process(const cv::Mat&,bool render=true);
    void annotate(const cv::Mat&, bool forExport=false);
    void save(const fs::path&) const;
};
int BatchCommand();
inline cv::Point foot(cv::Rect b){return {b.x+b.width/2,b.br().y-1};}
inline cv::Point center(cv::Rect b){return b.tl()+cv::Point(b.width/2,b.height/2);}
inline cv::Point scaleUp(cv::Point p){return {p.x*960/X,p.y*540/Y};}
inline cv::Rect zoom(cv::Rect r){return {scaleUp(r.tl()),scaleUp(r.br())};}
