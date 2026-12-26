#include "stdafx.h"
#include "Engine.h"
using namespace cv;
using namespace std;
using junction::saveImage;

Engine::Engine(CROISelection r):roi(r),model(X*Y){
    roi.validate();
    bg=Mat::zeros(Y,X,CV_8UC3);alpha=Mat(Y,X,CV_32F,Scalar(.015));
    area=Mat::zeros(Y,X,CV_8U);shadow=area.clone();
    for(int id:{Walk,Road})if(!roi.zones[id].empty())fillPoly(area,vector<Points>{roi.zones[id]},Scalar(255));
    if(!countNonZero(area))area.setTo(255);
    dilate(area,area,getStructuringElement(MORPH_RECT,{13,29}));
    for(int id:{Light,Mask,Shadow}){
        auto& z=roi.zones[id];
        for(size_t j=0;j<z.size();j+=2)(id==Shadow?shadow:area)(Rect(z[j],z[j+1])).setTo(id==Shadow?255:0);
    }
}

// VPDT's two-component color model, packed by pixel. One isotropic variance
// per component replaces three equal variances. No per-pixel heap allocations.
void Engine::GenerateBG_3D_GMM(){
    backgroundChanged=true;
    parallel_for_(Range(0,Y),[&](const Range& rows){
        for(int y=rows.start;y<rows.end;y++){
            auto in=current.ptr<Vec3b>(y);auto result=bg.ptr<Vec3b>(y);
            auto rates=alpha.ptr<float>(y);
            for(int x=0;x<X;x++){
                auto& m=model[y*X+x];Vec3f v=in[x];
                if(!frame){m.mean[0]=v;result[x]=in[x];continue;}
                float a=rates[x],best=-1;int k=-1;
                for(int i=0;i<2;i++){
                    if(!m.weight[i])continue;
                    Vec3f delta=v-m.mean[i];float d=delta.dot(delta)/m.var[i];
                    if(d>27.f)continue;
                    float likelihood=m.weight[i]*expf(-.5f*d)/(m.var[i]*sqrtf(m.var[i]));
                    if(likelihood>best){best=likelihood;k=i;}
                }
                if(k<0){
                    k=m.weight[0]<m.weight[1]?0:1;
                    m.mean[k]=v;m.var[k]=144;m.weight[k]=a;
                }else{
                    auto delta=v-m.mean[k];
                    float step=std::min(.25f,a/std::max(a,m.weight[k]));
                    m.mean[k]+=delta*step;
                    m.var[k]=clamp(m.var[k]+step*(delta.dot(delta)/3-m.var[k]),16.f,900.f);
                    m.weight[k]+=a*(1-m.weight[k]);
                }
                m.weight[1-k]=1-m.weight[k];
                float f[2];
                for(int i=0;i<2;i++)f[i]=m.weight[i]/(1+expf(3.f-96.3f*m.weight[i]/sqrtf(3*m.var[i])));
                result[x]=Vec3b((m.mean[0]*f[0]+m.mean[1]*f[1])/(f[0]+f[1]));
            }
        }
    });
}

static Mat gradient(const Mat& g){
    Mat dx,dy,m;Sobel(g,dx,CV_32F,1,0);Sobel(g,dy,CV_32F,0,1);magnitude(dx,dy,m);return m;
}
static Mat mean9(const Mat& x){Mat m;blur(x,m,{9,9});return m;}
void Engine::dpForgroundDetection(){
    Mat g,change,raw,edgeDiff;
    cvtColor(current,g,COLOR_BGR2GRAY);
    if(backgroundChanged){
        cvtColor(bg,bgGray,COLOR_BGR2GRAY);
        bgGradient=gradient(bgGray);
        bgGray.convertTo(bgFloat,CV_32F);
        bgMean=mean9(bgFloat);
        bgVariance=mean9(bgFloat.mul(bgFloat))-bgMean.mul(bgMean);
        backgroundChanged=false;
    }
    const auto& b=bgGray;
    // Temporal support distinguishes a moving object from a stationary ghost
    // left by a vehicle present in the initial background.
    if(previousGray.empty())activity=Mat::zeros(g.size(),CV_8UC1);
    else{
        Mat delta;absdiff(previousGray,g,delta);
        subtract(activity,Scalar(1),activity);
        activity.setTo(4,delta>14);
    }
    previousGray=g;
    absdiff(g,b,change);raw=(change>=(roi.night?16:12))&area;
    absdiff(gradient(g),bgGradient,edgeDiff);blur(edgeDiff,edges,{7,7});
    Mat x;g.convertTo(x,CV_32F);
    Mat mx=mean9(x),vx=mean9(x.mul(x))-mx.mul(mx);
    Mat cov=mean9(x.mul(bgFloat))-mx.mul(bgMean),den;
    sqrt(abs(vx.mul(bgVariance)),den);
    refined=raw & (((edges>=roi.edge) & ((cov<=den*(roi.ncc*.01)) | (den<12) | (bgVariance<1))) | ((change>67) & (g<b*.40)));
    if(!roi.zones[Shadow].empty())refined.setTo(0,shadow & (g<b) & (cov>den*.35));
    foreground=Mat::zeros(Y,X,CV_8UC3);
    foreground.setTo(Scalar(61,166,62),raw);foreground.setTo(Scalar::all(255),refined);
    medianBlur(refined,refined,3);
    morphologyEx(refined,refined,MORPH_CLOSE,getStructuringElement(MORPH_RECT,{3,5}));
    morphologyEx(refined,refined,MORPH_OPEN,getStructuringElement(MORPH_RECT,{2,roi.night?4:7}));
    bitwise_and(refined,area,refined);
}
// Split loosely joined upright components only at a thin bridge with
// substantial support on both sides. Limit recursion in crowded frames.
static void split(const Mat& mask,Rect box,vector<Rect>& boxes,int depth=0){
    int w=box.width,h=box.height;
    if(h<10 || w<4 || box.area()<99 || box.area()>X*Y*.42) return;
    if(depth<2 && w>=90 && h>=78 && w>h && w<h*2){
        Mat profile;reduce(mask(box),profile,1,REDUCE_SUM,CV_32S);
        int best=INT_MAX,cut=0;
        for(int y=h/3;y<2*h/3;y++){
            int value=profile.at<int>(y,0);
            if(value<best){best=value;cut=y;}
        }
        if(best<w*255*.57){
            Rect a(box.x,box.y,w,cut),b(box.x,box.y+cut,w,h-cut);
            a=boundingRect(mask(a))+a.tl();b=boundingRect(mask(b))+b.tl();
            if(a.width>1.35*a.height && b.width>1.35*b.height && a.area()>900 && b.area()>900){
                split(mask,a,boxes,depth+1);split(mask,b,boxes,depth+1);return;
            }
        }
    }
    if(depth<2 && h>w*2 && h>=33){
        Mat rows; reduce(mask(box),rows,1,REDUCE_SUM,CV_32S);
        for(int y=h/4;y<3*h/4;++y) {
            if(rows.at<int>(y,0)>w*.14*255)continue;
            Rect top(box.x,box.y,w,y),bottom(box.x,box.y+y,w,h-y);
            auto a=boundingRect(mask(top))+top.tl(), b=boundingRect(mask(bottom))+bottom.tl();
            if(a.area()>96 && b.area()>96 && a.width>=8 && b.width>=8){
                split(mask,a,boxes,depth+1); split(mask,b,boxes,depth+1);return;
            }
        }
    }
    if(depth<2 && w>=15 && w>=h*.56 && w<h*1.65 && h>=21){
        Mat profile; reduce(mask(box),profile,0,REDUCE_SUM,CV_32S);
        int cut=0,best=INT_MAX;
        for(int x=w/4;x<w-w/4;++x){
            int n=profile.at<int>(0,x)+profile.at<int>(0,x+1);
            if(n<best){cut=x+1;best=n;}
        }
        if(best<.50*h*255 && cut>5 && w-cut>5){
            Rect l(box.x,box.y,cut,h),r(box.x+cut,box.y,w-cut,h);
            auto a=boundingRect(mask(l))+l.tl(), b=boundingRect(mask(r))+r.tl();
            if(a.height>.62*h && b.height>.62*h && a.area()>93 && b.area()>93){
                split(mask,a,boxes,depth+1); split(mask,b,boxes,depth+1);return;
            }
        }
    }
    boxes.push_back(box);
}

void Engine::process(const Mat& frameIn,bool render){
    resize(frameIn,current,{X,Y},0,0,INTER_AREA);
    if(!frame || (learn && frame%3==0)){
        alpha.setTo(frame<18?.11:.029);
        for(auto& o:tracker.mTObj) if(o.hits>3 && o.mDist>6 && o.hits<120 && countNonZero(activity(o.rNew))>o.rNew.area()/12) alpha(o.rNew).setTo(.0001);
        GenerateBG_3D_GMM();
    }
    frame++;ped=veh=0;
    for(int& w:warning)if(w>0)--w;
    auto& z=roi.zones[Light];
    signal=z.empty()?Mat():frameIn(zoom(Rect(z[0],z[1])));
    light=lamp.dpTrafficSignalDetection(signal);
    dpForgroundDetection();
    vector<Rect> boxes;
    if(detect&&frame>5){
        vector<Points> contours;
        findContours(refined,contours,RETR_EXTERNAL,CHAIN_APPROX_SIMPLE);
        for(auto& c:contours)if(contourArea(c)>52)split(refined,boundingRect(c),boxes);
        boxes.erase(remove_if(boxes.begin(),boxes.end(),[&](Rect r){
            return countNonZero(activity(r))<std::max(6,r.area()/24);
        }),boxes.end());
    }
    if(detect)tracker.dpDoTracking(boxes,roi,edges);
    for(auto& t:tracker.mTObj){
        if(t.misses||t.id<1)continue;
        bool person=t.id==2;
        if(person)ped++;else veh++;
        if(!roi.archive&&!t.alert&&light==int(person)&&
           roi.across(person?PedLine:VehicleLine,foot(t.rOld),foot(t.rNew))){
            t.alert=true;alerts++;warning[person]=15;
        }
    }
    if(render)annotate(frameIn);
}

void Engine::annotate(const Mat& src, bool forExport){
    masked=Mat::zeros(Y,X,CV_8UC3);current.copyTo(masked,area);
    // The desktop viewer draws directly on its back buffer. Only rasterize
    // camera tracks here for batch output and explicit image exports.
    if(nativeTracks&&!roi.archive&&!forExport)return;
    src.copyTo(overlay);
    if(show)roi.draw(overlay);
    vector<Rect> labels;
    for(auto& t:tracker.mTObj){
        if(t.misses||t.id<1)continue;
        if(roi.archive){
            // Keep the two generations of boxes separate.
            rectangle(masked,t.rNew,t.id==2?Scalar(105,245,101):Scalar(70,166,255),1);
            continue;
        }
        auto r=zoom(t.rNew);
        Scalar col=t.id==2?Scalar(105,245,101):Scalar(70,166,255);
        Points trail;for(auto p:t.pTrace)trail.push_back(scaleUp(p));
        polylines(overlay,trail,false,col,1,LINE_AA);
        rectangle(overlay,r,col,2,LINE_AA);
        string text=string(t.id==2?"P":"V")+to_string(t.cntID);
        Rect label(clamp(r.x,0,896),std::max(0,r.y-24),60,23);
        for(int k=0;k<5;k++){
            if(none_of(labels.begin(),labels.end(),[&](Rect b){return (b&label).area()>0;}))break;
            if(label.y>=24)label.y-=24;else label.x=clamp(label.x+62,0,896);
        }
        labels.push_back(label);rectangle(overlay,label,col,FILLED);
        putText(overlay,text,label.tl()+Point(4,17),FONT_HERSHEY_SIMPLEX,.55,{18,38,31},1,LINE_AA);
    }
}
void Engine::save(const fs::path& dir)const{
    fs::create_directories(dir);
    saveImage(dir/"view.png",overlay);saveImage(dir/"foreground.png",foreground);
    saveImage(dir/"refined.png",refined);saveImage(dir/"background.png",bg);saveImage(dir/"region.png",masked);
    roi.save(dir/"roi.txt");
    ofstream log(dir/"tracks.csv");
    log<<"sample,id,class,x426,y240,width,height,signal,review_flag,source\n";
    for(auto& t:tracker.mTObj)if(!t.misses&&t.id>0)
        log<<frame<<','<<t.cntID<<','<<(t.id==2?"pedestrian":"vehicle")<<','<<t.rNew.x<<','<<t.rNew.y<<','
           <<t.rNew.width<<','<<t.rNew.height<<','<<(light==2?"unknown":light?"red":"green")<<','<<t.alert<<','
           <<(roi.archive?"annotated_demo":"camera")<<'\n';
    if(!log)throw runtime_error("Could not write track data.");
}
