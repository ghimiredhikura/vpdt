// BgGrayProcessing.cpp: implementation of the CBgGrayProcessing class.
//
//////////////////////////////////////////////////////////////////////

#include "stdafx.h"
#include "BgGrayProcessing.h"
#include <math.h>

#ifdef _DEBUG
#undef THIS_FILE
static char THIS_FILE[]=__FILE__;
#define new DEBUG_NEW
#endif

//////////////////////////////////////////////////////////////////////
// Construction/Destruction
//////////////////////////////////////////////////////////////////////

#define BG_CLASS_NUM		2
#define BG_V0				30.0
#define BG_V0_2				900.0
#define BG_A				96.3
#define BG_B				3.0
#define BG_DEMEN			3

//////////////////////////////////////////////////////////////////////
// Construction/Destruction
//////////////////////////////////////////////////////////////////////

CBgGrayProcessing::CBgGrayProcessing()
{
	m_X = NULL;
	m_H = NULL;
	m_MA = m_CG = NULL;
	m_WA= m_C = NULL;
	m_P = m_Q = NULL;
	//m_CaptureImg = 0;
	m_BGImage = 0;
}

CBgGrayProcessing::~CBgGrayProcessing()
{
//	WriteGMMParameters(m_strGmmFileName);

	MemoryFree();
}

void CBgGrayProcessing::InitMemory()
{
	int i,j;

	m_X = new BYTE[BG_DEMEN];
	m_H = new int [256];

	for (i=0; i<256; i++)
		m_H[i] = 0;

	m_MA = new double**[m_nHeight*m_nWidth];
	m_CG = new double**[m_nHeight*m_nWidth];
	m_WA = new double*[m_nHeight*m_nWidth];
	m_C = new double*[m_nHeight*m_nWidth];
	m_P = new double[BG_CLASS_NUM];
	m_Q = new double[BG_CLASS_NUM];

	for (i=0; i<m_nHeight*m_nWidth; i++)
	{
		m_MA[i] = new double*[BG_CLASS_NUM];
		m_CG[i] = new double*[BG_CLASS_NUM];

		m_WA[i] = new double[BG_CLASS_NUM];
		m_C[i] = new double[BG_CLASS_NUM];

		for (j=0; j<BG_CLASS_NUM; j++)
		{
			m_MA[i][j] = new double[BG_DEMEN];
			m_CG[i][j] = new double[BG_DEMEN];
		}
	}

	m_pbRgnFlag = new BOOL * [m_nHeight];
	for (i=0; i<m_nHeight; i++)
	{
		m_pbRgnFlag[i] = new BOOL [m_nWidth];
	}

	m_BGImage = cvCreateImage(cvSize(m_nWidth, m_nHeight), IPL_DEPTH_8U, 3);
	cvSetZero(m_BGImage);
}

void CBgGrayProcessing::MemoryFree()
{
	int i,j;

	if(m_CG != NULL)
	{
		for (i=0; i<m_nHeight*m_nWidth; i++)
		{
			delete[] m_WA[i]; delete[] m_C[i];

			for (j=0; j<BG_CLASS_NUM; j++)
			{
				delete[] m_MA[i][j];
				delete[] m_CG[i][j];
			}
			delete[] m_MA[i]; delete[] m_CG[i];
		}
		delete[] m_WA; delete[] m_C; delete[] m_P; delete[] m_Q;
		delete[] m_MA; delete[] m_CG; delete[] m_X;
		delete[] m_H;


		for (i=0; i<m_nHeight; i++)
		{
			delete [] m_pbRgnFlag[i];
		}
		delete [] m_pbRgnFlag;
	}
	if(m_BGImage)cvReleaseImage(&m_BGImage);
	//if(m_CaptureImg) cvReleaseImage(&m_CaptureImg);
}

//GMM 초기 파라메터값 설정
void CBgGrayProcessing::InitParameterGMM()
{
	int nOffSet;

	int i, j, a, b;

	for (i=0; i<m_nHeight; i++)
	for (j=0; j<m_nWidth; j++)
	{

		if (m_pbRgnFlag[i][j])
		{
			nOffSet = m_nWidth*i + j;
			for (a=0; a<BG_CLASS_NUM; a++)
			{
				m_WA[nOffSet][a] = 0.0;
				m_C[nOffSet][a] = 0.0;

				for (b=0; b<BG_DEMEN; b++)
				{
					m_MA[nOffSet][a][b] = (255./(BG_CLASS_NUM-1))*(i);
					m_CG[nOffSet][a][b] = BG_V0_2;
				}
			}
		}
	}
}

void CBgGrayProcessing::GMMCoreRoutine(IplImage *m_CaptureImg, double **dAdapAlpha)
{
	int i, j;
	int		nOffSet;
	double	WSum;//, PBx;

	for (i=0; i<m_nHeight; i++)
	{
		for (j=0; j<m_nWidth; j++)
		{
			if (m_pbRgnFlag[i][j])
			{
				nOffSet = m_nWidth*i + j;
				m_X[0] = ((uchar *)(m_CaptureImg->imageData + i*m_CaptureImg->widthStep))[j*3];
				m_X[1] = ((uchar *)(m_CaptureImg->imageData + i*m_CaptureImg->widthStep))[j*3+1];
				m_X[2] = ((uchar *)(m_CaptureImg->imageData + i*m_CaptureImg->widthStep))[j*3+2];

				GetProbabilityGMM(WSum, nOffSet);

				if (WSum > 0.){
					WinnerTakeAll();// Winner-Take-All
					if(dAdapAlpha[i][j]==0.00001){
						int test;
						test=0;
					}
					UpdateMatchParameters(nOffSet, WSum, dAdapAlpha[i][j]);
				}
				else
					UpdateNoMatch(nOffSet, dAdapAlpha[i][j]);

				NormalizeWeight(nOffSet);
			}
		}
	}
}

void CBgGrayProcessing::GetProbabilityGMM(double &WSum, int &nOffSet)
{
	int i, j;
	double G, sd, sum;
	double Ts = 3.0;
	double XMM[3];
	WSum = 0.;

	for (i=0; i<BG_CLASS_NUM; i++)
	{
		sum = 0.;
		for (j=0; j<BG_DEMEN; j++)
		{
			XMM[j] = m_X[j]-m_MA[nOffSet][i][j];
			sum += m_CG[nOffSet][i][j];
		}

		sd = sqrt((XMM[0]*XMM[0])+(XMM[1]*XMM[1])+(XMM[2]*XMM[2]))/sqrt(sum);

		if (sd < Ts)
		{
			CalculateParameter3D(XMM, G, i, nOffSet);
			m_P[i] = m_WA[nOffSet][i]*G;
		}
		else
			m_P[i] = 0.;

		WSum += m_P[i];
	}
}

void CBgGrayProcessing::CalculateParameter3D(double *XMM, double &G, int index, int &nOffSet)
{
	double det2, sigma2, exp2;

	det2 = 1.;
	exp2 = 0.;

	for (int a=0; a<BG_DEMEN; a++)
	{
		det2 = det2*m_CG[nOffSet][index][a];
		exp2 = exp2 + XMM[a]*XMM[a]/m_CG[nOffSet][index][a];
	}

	//double temp1, temp2;
	//temp1=2.*PI;
	//temp2=(double)BG_DEMEN/2.;
	//sigma2 = 1./(pow(2.*PI, (double)BG_DEMEN/2.)*sqrt(det2));

	//sigma2 = 1./(pow(6.2831853071795862, 1.5)*sqrt(det2));
	sigma2 = 1./(15.74960995*sqrt(det2));

	G = sigma2*exp(-exp2/2.);
}

void CBgGrayProcessing::WinnerTakeAll()
{
	//int max_index;
	double max=0;
	int i;
	max = m_P[0];
	for ( i=0; i<BG_CLASS_NUM; i++)
	{
		if (m_P[i] >= max)
		{
			max = m_P[i];
			max_index = i;
		}
	}

	//////////////////////////////////////////////////////////////////////////
	for (i=0; i<BG_CLASS_NUM; i++)
		m_Q[i] = (i == max_index) ? 1.0 : 0.0;
	/*/////////////////////////////////////////////////////////////////////////
	// TEST [6/5/2008 sinis]
	for (i=0; i<BG_CLASS_NUM; i++)
	{
		max += m_P[i];
	}
	for (i=0; i<BG_CLASS_NUM; i++)
	{
		m_Q[i] = m_P[i]/max;
	}
	/////////////////////////////////////////////////////////////////////////*/
}

void CBgGrayProcessing::UpdateMatchParameters(int &nOffSet, double &WSum, double dAdapAlpha)
{
	double IP;
	double N[2];
	int i;
	for (i=0; i<BG_CLASS_NUM; i++)
	{
		m_WA[nOffSet][i] = (1.-dAdapAlpha)*m_WA[nOffSet][i]+dAdapAlpha*m_Q[i];

		if (m_Q[i] > 0.)
		{
			m_C[nOffSet][i] = m_C[nOffSet][i] + m_Q[i];
			N[i] = m_Q[i]*((1.-dAdapAlpha)/m_C[nOffSet][i] + dAdapAlpha);
			//IP = pow(m_X[0]-m_MA[nOffSet][i][0],2)+pow(m_X[1]-m_MA[nOffSet][i][1],2)+pow(m_X[2]-m_MA[nOffSet][i][2],2);

			//////////////////////////////////////////////////////////////////////////
			IP = ((m_X[0]-m_MA[nOffSet][i][0])*(m_X[0]-m_MA[nOffSet][i][0]))+
				 ((m_X[1]-m_MA[nOffSet][i][1])*(m_X[1]-m_MA[nOffSet][i][1]))+
				 ((m_X[2]-m_MA[nOffSet][i][2])*(m_X[2]-m_MA[nOffSet][i][2]));

			for (int j=0; j<BG_DEMEN; j++)
			{
				m_MA[nOffSet][i][j] = (1.-N[i])*m_MA[nOffSet][i][j]+N[i]*m_X[j];
				m_CG[nOffSet][i][j] = (1.-N[i])*m_CG[nOffSet][i][j]+N[i]*IP;
			}
		}
	}
}

void CBgGrayProcessing::UpdateNoMatch(int &nOffSet, double dAdapAlpha)
{
	int min_index;
	double min;
	int i;
	for (i=0; i<BG_CLASS_NUM; i++)
		m_WA[nOffSet][i] = (1.-dAdapAlpha)*m_WA[nOffSet][i];

	min = m_WA[nOffSet][0];

	for (i=0; i<BG_CLASS_NUM; i++)
	{
		if (m_WA[nOffSet][i] <= min)
		{
			min = m_WA[nOffSet][i];
			min_index = i;
		}
	}

	for (i=0; i<BG_CLASS_NUM; i++)
	{
		if (i==min_index)
		{
			m_WA[nOffSet][i] = dAdapAlpha;
			for (int j=0; j<BG_DEMEN; j++)
			{
				m_MA[nOffSet][i][j] = m_X[j];
				m_CG[nOffSet][i][j] = BG_V0_2;
			}
			m_C[nOffSet][i] = 1.;
		}
	}
}

void CBgGrayProcessing::NormalizeWeight(int &nOffSet)
{
	double WSum;
	WSum = 0.;
	int i;
	for (i=0; i<BG_CLASS_NUM; i++)
		WSum += m_WA[nOffSet][i];

	for (i=0; i<BG_CLASS_NUM; i++)
		m_WA[nOffSet][i] = m_WA[nOffSet][i]/WSum;
}

//임의의 시간 간격당 Background image얻을 때 사용.
void CBgGrayProcessing::GenerateBG_3D_GMM(IplImage *img, double **dAdapAlpha)
{
	//m_CaptureImg = cvCloneImage(img);
//TCHECK TCHECK_S
	GMMCoreRoutine(img, dAdapAlpha);
//TCHECK_E("---#1");
//TCHECK_S
	Get_ColorBG_GMM(dAdapAlpha);
//TCHECK_E("---#2");

	//	CStringA name;
//	name.Format("(%f)_DecisionGMM_%06d.bmp", m_Alpha, nFrameNum);
//	m_DecisionImg.SaveBMP(name);
}

void CBgGrayProcessing::Get_DecisionImg_GMM(int &nOffSet, double &PBx)
{
	double PBG, PX, SD, fw, G;
	double XMM[3];

	PBG= PX = 0.;
	int i, a;
	for (i=0; i<BG_CLASS_NUM; i++)
	{
		for (a=0; a<BG_DEMEN; a++)
			XMM[a] = m_X[a] - m_MA[nOffSet][i][a];

		SD = 0;

		for (a=0; a<BG_DEMEN; a++)
			SD += m_CG[nOffSet][i][a];

		CalculateParameter3D(XMM, G, i, nOffSet);
		PX = PX + m_WA[nOffSet][i]*G;
		fw = 1. / ( 1. + exp( (-BG_A*m_WA[nOffSet][i])/sqrt(SD) + BG_B ) );
		PBG = PBG + m_WA[nOffSet][i] * G * fw;
	}

	PBx = PBG/PX;
}

void CBgGrayProcessing::Get_ColorBG_GMM(double **dAdapAlpha)
{
	double norms;
	double exb[3];
	double fw, PBG,temp1;
	int nOffSet, a, b, i, j, k;

	for (i=0; i<m_nHeight; i++)
	{
		for (j=0; j<m_nWidth; j++)
		{
			if (m_pbRgnFlag[i][j])
			{
				nOffSet = m_nWidth*i + j;
				PBG = 0.;

				memset(exb, 0, sizeof(double)*BG_DEMEN);
				//for (a=0; a<BG_DEMEN; a++)
				//	exb[a] = 0.;

				for (a=0; a<BG_CLASS_NUM; a++)
				{
					norms = 0.;

					for (b=0; b<BG_DEMEN; b++)
						norms += m_CG[nOffSet][a][b];

					temp1 = (-BG_A * m_WA[nOffSet][a]) / sqrt(norms) + BG_B;
					fw = 1./(1.+exp(temp1));
					PBG += (m_WA[nOffSet][a] * fw);

					for (b=0; b<BG_DEMEN; b++)
						exb[b] = exb[b] + (m_WA[nOffSet][a] * fw * (m_MA[nOffSet][a][b]) );
				}

				((uchar *)(m_BGImage->imageData + i*m_BGImage->widthStep))[j*3] = uchar((exb[0]/PBG)>255?255:(exb[0]/PBG));
				((uchar *)(m_BGImage->imageData + i*m_BGImage->widthStep))[j*3+1] = uchar((exb[1]/PBG)>255?255:(exb[1]/PBG));
				((uchar *)(m_BGImage->imageData + i*m_BGImage->widthStep))[j*3+2] = uchar((exb[2]/PBG)>255?255:(exb[2]/PBG));
			}
		}
	}
}

//added by p.e.j (2006.1.6)
void CBgGrayProcessing::WriteGMMParameters(CStringA strName/*=""*/)
{
	if (strName == "")
	{
		strName = m_strGmmFileName;
	}

	FILE *fp;
	fp = fopen(strName,"w");

	if (fp==NULL)
	{
		return;
	}

	int a, b, index;
	int i, j;
	for (i=0; i<m_nHeight; i++)
	for (j=0; j<m_nWidth; j++)
	{
		if (m_pbRgnFlag[i][j])
		{
			index = m_nWidth*i + j;

			for(a=0; a<BG_CLASS_NUM; a++)
			{
				fprintf(fp,"%d %d ",i, j);
				fprintf(fp,"%f %f ", m_C[index][a], m_WA[index][a]);

				for(b=0; b<BG_DEMEN; b++)
					fprintf(fp,"%f ",m_MA[index][a][b]);

				for(b=0; b<BG_DEMEN; b++)
					fprintf(fp,"%f ",m_CG[index][a][b]);

				fprintf(fp,"\n");
			}
		}
	}
	fclose(fp);

	AfxMessageBox(L"Write completely!!");
}

//added by p.e.j (2006.1.6)
void CBgGrayProcessing::ReadGMMParameters(CStringA strName)
{
	InitParameterGMM();

	FILE *fp;
	fp = fopen(strName, "r");

	if (fp==NULL)
	{
		return;
	}

	int a, b, index, t1,t2;
	double c, w, mm, mc;
	int i, j;
	for (i=0; i<m_nHeight; i++)
	for (j=0; j<m_nWidth; j++)
	{
		if (m_pbRgnFlag[i][j])
		{
			index = m_nWidth*i + j;

			for(a=0; a<BG_CLASS_NUM; a++)
			{
				fscanf(fp,"%d %d %lf %lf",&t1, &t2, &c, &w);
				m_C[index][a] = c;
				m_WA[index][a] = w;
				for(b=0; b<BG_DEMEN; b++)
				{
					fscanf(fp,"%lf ",&mm);
					m_MA[index][a][b] = mm;
				}

				for(b=0; b<BG_DEMEN; b++)
				{
					fscanf(fp,"%lf ",&mc);
					m_CG[index][a][b] = mc;
				}

				fscanf(fp,"\n");
			}
		}
	}

	fclose(fp);
//	AfxMessageBox(L"Completely Read GMM Parameters !!");
}

//////////////////////////////////////////////////////////////////////////
//  [4/27/2008 sinis]

//void CBgGrayProcessing::Initialize(unsigned char **pRgnFlag , int nWidth, int nHeight, double dAlpha, CStringA strFileName /*=""*/)
void CBgGrayProcessing::Initialize(IplImage *rgnImg, int nWidth, int nHeight, double dAlpha, CStringA strFileName /*=""*/)
{
	m_strGmmFileName = strFileName;

	// 커지면 짧은구간 작아지면 긴 구간 0.002 - 500 프레임
	m_Alpha = dAlpha;

	MemoryFree();

	m_nHeight = nHeight;
	m_nWidth = nWidth;

	InitMemory();

	int i,j;

	for (i=0; i<nHeight; i++)
	for (j=0; j<nWidth;  j++)
	{
		//if(rgnImg->GetPixelGray(j,i)==255){
		//	m_pbRgnFlag[i][j] = FALSE;
		//}else{
			m_pbRgnFlag[i][j] = TRUE;
		//}
	}

	InitParameterGMM();
}

void CBgGrayProcessing::GetGMMParameter(int x, int y, double param[])
{
	int nOffset = m_nWidth*y + x;
	static int nFrame=0;
	nFrame++;

	/*/////////////////////////////////////////////////////////////////////////
	// FrameNum Color SelectedClass 평균1 분산1 평균2 분산2
	TRACE("%05d R Class 1 -> 평균:%lf, 분산:%lf.	Class 2 -> 평균:%lf, 분산:%lf.\n", nFrame, m_MA[nOffset][0][0], m_CG[nOffset][0][0], m_MA[nOffset][1][0], m_CG[nOffset][1][0]);
	TRACE("%05d G Class 1 -> 평균:%lf, 분산:%lf.	Class 2 -> 평균:%lf, 분산:%lf.\n", nFrame, m_MA[nOffset][0][1], m_CG[nOffset][0][1], m_MA[nOffset][1][1], m_CG[nOffset][1][1]);
	TRACE("%05d B Class 1 -> 평균:%lf, 분산:%lf.	Class 2 -> 평균:%lf, 분산:%lf.\n", nFrame, m_MA[nOffset][0][2], m_CG[nOffset][0][2], m_MA[nOffset][1][2], m_CG[nOffset][1][2]);
	/*/////////////////////////////////////////////////////////////////////////
	TRACE("%d R %d %lf %lf %lf %lf\n", nFrame, max_index, m_MA[nOffset][0][0], m_CG[nOffset][0][0], m_MA[nOffset][1][0], m_CG[nOffset][1][0]);
	TRACE("%d G %d %lf %lf %lf %lf\n", nFrame, max_index, m_MA[nOffset][0][1], m_CG[nOffset][0][1], m_MA[nOffset][1][1], m_CG[nOffset][1][1]);
	TRACE("%d B %d %lf %lf %lf %lf\n", nFrame, max_index, m_MA[nOffset][0][2], m_CG[nOffset][0][2], m_MA[nOffset][1][2], m_CG[nOffset][1][2]);
	/////////////////////////////////////////////////////////////////////////*/

	param[0]=0;	// 평균
	param[0]=0;	// 평균
	param[0]=0;	// 평균

}
