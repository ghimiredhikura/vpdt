#pragma once
#include "Engine.h"
#include "DisplayTracks.h"
#include <functional>
int BatchCommand();
class CVPDTDlg final:public CDialogEx {
    CFont body,bold,brand,small;
    CBrush white;
    CSliderCtrl edge,ncc;
    std::unique_ptr<junction::Reader> video;
    std::unique_ptr<Engine> engine;
    std::vector<fs::path> files;
    fs::path file;
    cv::Mat raw;
    display::Replay replay;
    CRect pane;
    Points pending;
    CString note;
    bool playing=false,ready=false,half=true,ended=false;
    int selection=-1,large=0,screenW=0,screenH=0;
    double ms=0;
    void layout();
    void open(const fs::path&,CROISelection);
    void action(int);
    void step();
    void pause();
    void update();
    void refresh();
    void finish();
    void cancel();
    void click(CPoint);
    void guard(const std::function<void()>&);
    void render(CDC&,int);
public:
    CVPDTDlg():CDialogEx(IDD_VPDT_DIALOG){}
    BOOL OnInitDialog() override;
    BOOL PreTranslateMessage(MSG*) override;
    BOOL OnCommand(WPARAM,LPARAM) override;
    void OnOK() override {}
    void OnCancel() override;
    afx_msg void OnPaint();
    afx_msg void OnTimer(UINT_PTR);
    afx_msg void OnSize(UINT,int,int);
    afx_msg void OnGetMinMaxInfo(MINMAXINFO*);
    afx_msg void OnDrawItem(int,LPDRAWITEMSTRUCT);
    afx_msg HBRUSH OnCtlColor(CDC*,CWnd*,UINT);
    afx_msg BOOL OnEraseBkgnd(CDC*){return TRUE;}
    afx_msg void OnHScroll(UINT,UINT,CScrollBar*);
    DECLARE_MESSAGE_MAP()
};
