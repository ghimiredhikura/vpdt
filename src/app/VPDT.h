
// VPDT.h : main header file for the PROJECT_NAME application
//

#pragma once

#ifndef __AFXWIN_H__
	#error "include 'stdafx.h' before including this file for PCH"
#endif

#include "resource.h"		// main symbols


// CVPDTApp:
// See VPDT.cpp for the implementation of this class
//

class CVPDTApp : public CWinApp
{
public:
	CVPDTApp();
	int m_result=0;
	int ExitInstance() override { CWinApp::ExitInstance(); return m_result; }

// Overrides
public:
	virtual BOOL InitInstance();

// Implementation

	DECLARE_MESSAGE_MAP()
};

extern CVPDTApp theApp;
