#include "stdafx.h"
#include "Engine.h"
using namespace cv;
int CTrafficLight::dpTrafficSignalDetection(const Mat& img){
    // Original channel dominance test with a brightness floor and an explicit unknown state.
    int red=0,green=0;
    for(int i=0;i<img.rows;i++){
        auto row=img.ptr<Vec3b>(i);
        for(int j=0;j<img.cols;j++){
            int b=row[j][0],g=row[j][1],r=row[j][2];
            red+=r>105&&r>.8*(b+g)&&r>1.35*g;
            green+=g>95&&g>.8*(r+b)&&g>1.35*r;
        }
    }
    int minimum=std::max(5,int(img.total()/100));
    int observed=green>=minimum&&green>2*red?0:red>=minimum&&red>2*green?1:2;
    streak=observed==last?streak+1:1;last=observed;
    return streak>=3?last:2;
}
