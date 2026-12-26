#include "stdafx.h"
#include "Engine.h"
#include "BgGrayProcessing.h"
using namespace std;
using namespace cv;
static void check(bool value,const char* what){if(!value)throw runtime_error(what);}
static void tests(){
    // Exercise the full pipeline with a known lamp, moving target and stop line.
    for(int mode=0;mode<5;mode++){
        CROISelection cfg;
        cfg.zones[Light]={{5,5},{20,20}};
        cfg.zones[PedLine]={{55,133},{350,133}};
        cfg.zones[VehicleLine]={{175,50},{175,200}};
        cfg.archive=mode==4;
        Engine sim(cfg);bool vehicle=mode==1;
        for(int i=0;i<52;i++){
            Mat src(540,960,CV_8UC3,Scalar::all(117));
            rectangle(src,zoom({5,5,15,15}),mode==2?Scalar::all(40):vehicle||mode==3?Scalar(0,220,0):Scalar(0,0,220),FILLED);
            if(i>=12){
                Rect box=vehicle?Rect(10+4*(i-12),95,75,30):Rect(187,40+3*(i-12),18,53);
                rectangle(src,zoom(box),Scalar(13,22,33),FILLED);
                rectangle(src,zoom({box.x+4,box.y+5,8,12}),Scalar(240,200,180),FILLED);
            }
            sim.process(src,false);
        }
        if(sim.alerts!=int(mode<2))throw runtime_error("Unexpected alert count on mode "+to_string(mode)+" got "+to_string(sim.alerts)+" ped "+to_string(sim.ped)+" veh "+to_string(sim.veh));
    }
    CTrafficLight light;
    for(int k:{0,1,2}){
        Mat m(28,20,CV_8UC3,k==2?Scalar::all(10):k?Scalar(0,0,185):Scalar(60,210,10));
        for(int j=0;j<3;j++)check(light.dpTrafficSignalDetection(m)==(j<2?2:k),"light");
    }
    CROISelection r;r.zones[PedLine]={{20,50},{60,50}};
    check(r.across(PedLine,{33,45},{33,55})&&!r.across(PedLine,{80,30},{80,60}),"finite line");
    CRectangleTracking t; Mat e(Y,X,CV_32F,Scalar(42));
    for(int i=0;i<15;i++){
        vector<Rect> boxes={{40+i*2,60,17,45},{120-i*2,40,19,42}};
        if(i==9||i==10)boxes.erase(boxes.begin());
        t.dpDoTracking(boxes,r,e);
    }
    check(t.mTObj.size()==2&&t.mTObj[0].cntID==1&&t.mTObj[1].cntID==2,"gap and identity");
}
static double now(){return getTickCount()/getTickFrequency();}
static void benchmark(ofstream& log,const vector<Mat>& frames){
    CBgGrayProcessing original;
    original.Initialize(nullptr,X,Y,.015);
    vector<double> values(X*Y,.015);vector<double*> rows;
    for(int i=0;i<Y;i++)rows.push_back(values.data()+i*X);
    Engine fast(CROISelection{});
    double old=0,packed=0;
    for(auto& im:frames){
        auto header=cvIplImage(im);
        double t=now();original.GenerateBG_3D_GMM(&header,rows.data());old+=now()-t;
        fast.current=im;t=now();fast.GenerateBG_3D_GMM();packed+=now()-t;fast.frame++;
    }
    log<<"GMM updates "<<frames.size()<<" original_ms "<<old*1e3/frames.size()<<" packed_ms "<<packed*1e3/frames.size()<<endl;
}
int BatchCommand(){
    int n=0;auto a=CommandLineToArgvW(GetCommandLineW(),&n);
    vector<wstring> args(a,a+n);LocalFree(a);
    if(n<2)return -1;
    if(n==2 && args[1]==L"--self-test"){
        try{tests();return 0;}catch(const std::exception&){return 1;}
    }
    bool exportFrames=args[1]==L"--export";
    if(!exportFrames&&args[1]!=L"--test")return 2;
    if(n!=5)return 2;
    fs::path input=args[2],out=args[3];
    ofstream log;
    try{
        check(fs::create_directories(out),"Choose a new output folder.");
        log.open(out/"test.log");check(bool(log),"Cannot create log.");
        if(!exportFrames){tests();log<<"signal, line, crossing alerts, gap and identity checks passed"<<endl;}
        Engine engine(CROISelection::preset(input));
        engine.roi.save(out/"preset.txt");auto restored=engine.roi;restored.load(out/"preset.txt");
        check(restored.zones==engine.roi.zones,"ROI round trip");
        junction::Reader reader(input,0,engine.roi.archive,true);
        int limit=stoi(args[4]);check(limit>=0,"Expected a nonnegative sample limit.");
        Mat source;vector<Mat> benchmarkFrames;
        double start=now(),proc=0;int people=0,cars=0,red=0,green=0;
        while((!limit||engine.frame<limit)&&reader.next(source)){
            double t=now();
            engine.process(source);
            proc+=now()-t;
            if(exportFrames){
                auto suffix=to_string(engine.frame)+".png";
                junction::saveImage(out/("view-"+suffix),engine.overlay);
                junction::saveImage(out/("background-"+suffix),engine.bg);
                junction::saveImage(out/("foreground-"+suffix),engine.foreground);
                junction::saveImage(out/("mask-"+suffix),engine.refined);
            }else if(engine.frame<=32)benchmarkFrames.push_back(engine.current.clone());
            red+=engine.light==1;green+=engine.light==0;
            people+=engine.ped>0;cars+=engine.veh>0;
            if(engine.frame==85||engine.frame==1870)engine.save(out/to_string(engine.frame));
            if(engine.frame%600==0)log<<"processed "<<engine.frame<<endl;
        }
        check(engine.frame>0,"No frames.");
        log<<"frames "<<engine.frame<<" wall_seconds "<<now()-start<<" engine_ms "<<1000*proc/engine.frame
           <<" pedestrian_frames "<<people<<" vehicle_frames "<<cars<<" red "<<red<<" green "<<green<<" alerts "<<engine.alerts<<endl;
        check(!engine.roi.archive||!engine.alerts,"Demo triggered an alert.");
        engine.save(out/"end");
        if(!benchmarkFrames.empty())benchmark(log,benchmarkFrames);
        log<<"PASS"<<endl;return 0;
    }catch(const exception& ex){log<<"FAILED "<<ex.what()<<endl;return 1;}
}
