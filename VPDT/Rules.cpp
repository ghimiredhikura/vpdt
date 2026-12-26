#include "stdafx.h"
#include "Engine.h"
// VPDT V5, original 17 decision rules on the 426 x 240 processing grid.
constexpr int DownSampleFact=3, rThresh=2000;
void CRectangleTracking::dpResultVerification2(const cv::Mat& edges)
{
	size_t i, j;
	int histCount[20] = {};
	for(i = 0; i < mTObj.size(); i++)
	{
		//for(j = 0; j < 18; j++)
		//	TRACE("%d. %d\t", j, histCount[j]);
		//TRACE("\n");

		const Object& o = mTObj[i];
		double boxarea = o.rNew.width*o.rNew.height;
		double ratio = double(o.rNew.height)/double(o.rNew.width);

		int chkbox = 0;
		for(j = 0; j < mTObj.size(); j++)
		{
			int a = mTObj[j].rNew.width*mTObj[j].rNew.height;
			if( a > chkbox) chkbox = a;
		}

		if( (mTObj[i].ped0veh1[0] > 10 || mTObj[i].ped0veh1[1] > 10) && (mTObj[i].ped0veh1[0] < 100 || mTObj[i].ped0veh1[1] < 100) )
		{
			histCount[0]++;
		}
		else
		{
			if(boxarea > rThresh/DownSampleFact*40 || ((o.entryFlag != 2 && o.entryFlag != 4) && o.mDist > 5 &&
				(o.mAngle < 10 || o.mAngle > 145)))
			{
				mTObj[i].ruleId = 1;
				mTObj[i].id = 1; // vehicle: 1, pedestrian: 2, ambiguous: -1
				histCount[1]++;
			}

			else if(chkbox > rThresh/DownSampleFact*30 && boxarea < rThresh/DownSampleFact*4 && (o.curPosFlag == 4 || o.curPosFlag == 2))
			{
				mTObj[i].ruleId = 2;
				mTObj[i].id = -1;
				histCount[2]++;
			}
			else if(o.entryFlag == 3 && o.mDist > 10 && o.entryPtCount[4] == 0 && o.curPosFlag == 3)
			{
				mTObj[i].ruleId = 3;
				mTObj[i].id = 1;
				histCount[3]++;
			}
			else if((o.curPosFlag == 4 || o.curPosFlag == 2) && o.mDist > 5 && o.mAngle > 15 && o.mAngle < 130)
			{
				mTObj[i].ruleId = 4;
				mTObj[i].id = 2;
				histCount[4]++;
			}
			else if(boxarea < rThresh/DownSampleFact*13.5 && o.entryFlag != 2 && o.mAngle > 10 && o.mAngle < 145 && (o.curPosFlag != 2 && o.curPosFlag != 4))
			{
				mTObj[i].ruleId = 5;
				mTObj[i].id = -1;
				histCount[5]++;
			}
			else if(boxarea > rThresh/DownSampleFact*10 && o.pTrace.size() > 25 && (o.mAngle < 10 || o.mAngle > 145) && o.entryFlag != 2 && o.entryFlag != 4)
			{
				mTObj[i].ruleId = 6;
				mTObj[i].id = 1;
				histCount[6]++;
			}
			else if(chkbox < rThresh/DownSampleFact*16 && boxarea < rThresh/DownSampleFact*3.5 && (o.curPosFlag == 2 || o.curPosFlag == 4) && ratio > 0.7 && o.pTrace.size() > 1  && o.mAngle > 15 && o.mAngle < 130)
			{
				double ed = cv::mean(edges(o.rNew))[0];
				if(ed > 10)	{
					mTObj[i].ruleId = 7;
					mTObj[i].id = 2;
					histCount[7]++;
				}
				else {
					mTObj[i].ruleId = 8;
					mTObj[i].id = -1;
					histCount[8]++;
				}
			}

			else if(boxarea < rThresh/DownSampleFact*13.5 && o.mAngle > 30 && o.mAngle < 120 && o.mDist > 8
				&& (o.entryFlag == 4 || o.entryFlag == 2) && o.entryPtCount[0] == 0 && o.entryPtCount[1] == 0 &&
				o.entryPtCount[3] == 0 && (o.curPosFlag == 2 || o.curPosFlag == 4))
			{
				mTObj[i].ruleId = 9;
				mTObj[i].id = 2; // 2: pedestrian
				histCount[9]++;
			}

			else if(boxarea > rThresh/DownSampleFact*6 && (o.mAngle < 10 || o.mAngle > 145) && o.mDist > 20 && (o.entryFlag != 2 && o.entryFlag != 4))
			{
				mTObj[i].ruleId = 10;
				mTObj[i].id = 1;
				histCount[10]++;
			}
			else if(boxarea > rThresh/DownSampleFact*6 && (o.mAngle < 20 || o.mAngle > 145) && o.mDist > 50)
			{
				mTObj[i].ruleId = 11;
				mTObj[i].id = 1;
				histCount[11]++;
			}
			else if(boxarea < rThresh/DownSampleFact*6 && o.mAngle > 20 && o.mAngle < 135 && o.mDist > 5 && (o.entryFlag == 2 || o.entryFlag == 4) && ratio > 0.6 && (o.curPosFlag == 2 || o.curPosFlag == 4))
			{
				mTObj[i].ruleId = 12;
				mTObj[i].id = 2;
				histCount[12]++;
			}
			else if(boxarea > rThresh/DownSampleFact*6 && boxarea < rThresh/DownSampleFact*16 && o.mAngle > 25 && o.mAngle < 130 && o.mDist > 15 && (o.entryFlag == 2 || o.entryFlag == 4) && ratio > 0.6 && (o.curPosFlag == 2 || o.curPosFlag == 4))
			{
				mTObj[i].ruleId = 13;
				mTObj[i].id = 2;
				histCount[13]++;
			}
			else if(boxarea > rThresh/DownSampleFact*10 && ratio < 0.4 && (o.mAngle < 30 || o.mAngle > 145) && o.mDist > 20 && o.entryFlag != 4)
			{
				mTObj[i].ruleId = 14;
				mTObj[i].id = 1;
				histCount[14]++;
			}
			else if(boxarea > rThresh/DownSampleFact*16 && (o.mAngle < 30 || o.mAngle > 145) && (o.entryFlag != 2 && o.entryFlag != 4))
			{
				mTObj[i].ruleId = 15;
				mTObj[i].id = 1;
				histCount[15]++;
			}
			else
			{
				mTObj[i].ruleId = 16;
				mTObj[i].id = -1;
				histCount[16]++;
			}
		}

		if(ratio <= 0.6 && boxarea <= rThresh/DownSampleFact*5 && mTObj[i].id == 2)
		{
			mTObj[i].ruleId = 17;
			mTObj[i].id = -1;
			histCount[17]++;
		}

		if(mTObj[i].id == 2) mTObj[i].ped0veh1[0]++;
		else if(mTObj[i].id == 1) mTObj[i].ped0veh1[1]++;

    }
}
