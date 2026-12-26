#include "stdafx.h"
#include "Engine.h"
using namespace std;
using namespace cv;
double CRectangleTracking::dpRectangleOverlappingPercentage(cv::Rect rOld , cv::Rect rNew)
{
	double minx1, miny1, maxx1, maxy1, minx2, miny2, maxx2, maxy2;

	minx1 = (double)rOld.x;	maxx1 = double(rOld.x+rOld.width);
	miny1 = (double)rOld.y;	maxy1 = double(rOld.y+rOld.height);

	minx2 = (double)rNew.x;	maxx2 = double(rNew.x+rNew.width);
	miny2 = (double)rNew.y;	maxy2 = double(rNew.y+rNew.height);

	double overlap;

	if ( minx1 > maxx2 )
		overlap = 0.0f;
	else if ( maxx1 < minx2 )
		overlap = 0.0f;
	else if ( miny1 > maxy2 )
		overlap = 0.0f;
	else if ( maxy1 < miny2 )
		overlap = 0.0f;
	else
	{
		// calculate overlap area
		double x_overlap = min( maxx2, maxx1 )-max( minx2, minx1 );
		double y_overlap = min( maxy2, maxy1 )-max( miny2, miny1 );
		overlap = x_overlap*y_overlap;
	}

	double area1 = (maxx1-minx1)*(maxy1-miny1);
	double area2 = (maxx2-minx2)*(maxy2-miny2);

	/*double area_norm = (area1+area2)/(2.0f*area1);
	// convert to a percentage
	double per_overlap = overlap/area_norm;
	//return overlap/area1;	*/

	return double(overlap/area2);
}



void CRectangleTracking::dpDoTracking(const vector<Rect>& boxes,const CROISelection& roi,const Mat& edges){
    // Preserve VPDT's overlap and size gate. Match each old ID at most once.
    struct Pair {double score;size_t old,now;};
    vector<Pair> pairs;
    for(size_t j=0;j<mTObj.size();j++){
        auto& o=mTObj[j];
        Rect prev=o.rNew+Point(o.velocity*float(o.misses+1));
        for(size_t i=0;i<boxes.size();i++){
            auto r=boxes[i];
            double ratio=double(prev.area())/r.area();
            if(ratio<.30||ratio>3.)continue;
            double overlap=dpRectangleOverlappingPercentage(prev,r);
            double dist=norm(center(prev)-center(r));
            double gate=std::max(10.,.44*std::max(r.width,r.height))+o.misses*3;
            if(overlap>.45||dist<gate)
                pairs.push_back({overlap+1.-dist/gate-.3*abs(log(ratio))-.12*o.misses,j,i});
        }
    }
    sort(pairs.begin(),pairs.end(),[](auto a,auto b){return a.score>b.score;});
    vector<int> match(boxes.size(),-1);vector<bool> taken(mTObj.size());
    for(auto p:pairs)if(!taken[p.old]&&match[p.now]<0&&p.score>.05){
        taken[p.old]=true;match[p.now]=int(p.old);
    }
    vector<Object> lost,current;
    for(size_t j=0;j<mTObj.size();j++)if(!taken[j]&&mTObj[j].hits>=3&&++mTObj[j].misses<=4)
        lost.push_back(std::move(mTObj[j]));
    for(size_t i=0;i<boxes.size();i++){
        Object o;
        if(match[i]>=0)o=std::move(mTObj[match[i]]);
        else {o.rNew=boxes[i];o.cntID=next++;}
        o.rOld=o.rNew;o.rNew=boxes[i];
        Point p=center(o.rNew);
        o.velocity=.55f*o.velocity+.45f*Point2f(p-center(o.rOld))/float(o.misses+1);
        o.misses=0;o.hits++;
        if(o.pTrace.size()>=90)o.pTrace.erase(o.pTrace.begin());
        o.pTrace.push_back(p);
        Point d=p-o.pTrace.front();
        o.mDist=norm(d);o.mAngle=abs(atan2(double(d.y),double(d.x))*180/CV_PI);
        o.curPosFlag=roi.dpFindLocation(foot(o.rNew));
        o.entryPtCount[o.curPosFlag]++;
        if(o.hits==1)o.entryFlag=o.curPosFlag;
        current.push_back(std::move(o));
    }
    mTObj.swap(current);
    dpResultVerification2(edges);
    for(auto& o:mTObj){
        double aspect=double(o.rNew.width)/o.rNew.height;
        if(o.hits<4||o.mDist<3) o.id=-1;
        else if(aspect<.78&&roi.inside(Walk,foot(o.rNew))&&o.rNew.height>=13)o.id=2;
        else if(aspect>1.35&&o.mDist>6&&o.rNew.width>22&&(o.mAngle<36||o.mAngle>144))o.id=1;
        else if(aspect>1.25&&o.id==2)o.id=-1;
        if(o.id==1 && (aspect<.94 || o.rNew.width<18 || roi.waiting))o.id=-1;
        if((o.id==1&&!roi.inside(Road,foot(o.rNew)))||(o.id==2&&!roi.inside(Walk,foot(o.rNew))))o.id=-1;
    }
    for(auto& o:lost)mTObj.push_back(std::move(o));
}
