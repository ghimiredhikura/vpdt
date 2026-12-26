// BgGrayProcessing.h: interface for the CBgGrayProcessing class.
//
//////////////////////////////////////////////////////////////////////

#if !defined(AFX_BGGRAYPROCESSING_H__04A1BD71_D61E_4300_A914_D607FDB4DB67__INCLUDED_)
#define AFX_BGGRAYPROCESSING_H__04A1BD71_D61E_4300_A914_D607FDB4DB67__INCLUDED_

#if _MSC_VER > 1000
#pragma once
#endif // _MSC_VER > 1000

class CBgGrayProcessing
{
public:
	CBgGrayProcessing();
	virtual ~CBgGrayProcessing();

	//void Initialize(unsigned char **pRgnFlag , int nWidth, int nHeight, double dAlpha, CStringA strFileName = "");
	void Initialize(IplImage *rgnImg, int nWidth, int nHeight, double dAlpha, CStringA strFileName = "");
	void GetGMMParameter(int x, int y, double param[]);
	void GenerateBG_3D_GMM(IplImage *img, double **dAdapAlpha);

	void	ReadGMMParameters(CStringA strName);
	void	WriteGMMParameters(CStringA strName = "");

	void	SetInitGMMParameters(int nFrameNum, IplImage *img);

	IplImage	*m_BGImage;
	//IplImage	*m_DecisionImg;

	BOOL	**m_pbRgnFlag;
	double		m_Alpha;
	CStringA		m_strGmmFileName;


protected:
	void MemoryFree();
	void InitMemory();
	void GMMCoreRoutine(IplImage *m_CaptureImg, double **dAdapAlpha);
	void Get_ColorBG_GMM(double **dAdapAlpha);

	void NormalizeWeight(int &nOffSet);
	void UpdateNoMatch(int &nOffSet, double dAdapAlpha);
	void UpdateMatchParameters(int &nOffSet, double &WSum, double dAdapAlpha);
	void WinnerTakeAll();
	void CalculateParameter3D(double *XMM, double &G, int i, int &nOffSet);
	void GetProbabilityGMM(double &WSum, int &nOffSet);
	void InitParameterGMM();
	void Get_DecisionImg_GMM(int &nOffSet, double &PBx);

	//IplImage	*m_CaptureImg;

	int			m_nWidth;		// 검지구간의 가로
	int			m_nHeight;		// 검지구간의 세로

	int			m_nStartFrame;
	int			m_nDimen;

	int			*m_H;
	BYTE		*m_X;
	double		*m_P, *m_Q;
	double		***m_MA, ***m_CG, **m_WA, **m_C;

	int max_index;
};

#endif // !defined(AFX_BGGRAYPROCESSING_H__04A1BD71_D61E_4300_A914_D607FDB4DB67__INCLUDED_)
