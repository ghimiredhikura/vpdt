#include "stdafx.h"
#include "VPDT.h"
#include "VPDTDlg.h"
using namespace std;
using namespace cv;
using junction::executableDir;
namespace {
constexpr COLORREF ink=RGB(19,42,61),muted=RGB(73,96,112),sea=RGB(0,110,102),
    surface=RGB(239,244,247),whiteInk=RGB(255,255,255),navy=RGB(17,42,62);
constexpr int pics[]={IDC_STATIC_PIC0,IDC_STATIC_PIC1,IDC_STATIC_PIC2,IDC_STATIC_PIC4,IDC_STATIC_PIC6};
constexpr int tools[]={IDC_RADIO_TL,IDC_RADIO3,IDC_RADIO4,IDC_RADIO5,IDC_RADIO6,IDC_RADIO7,IDC_CHECK_MSHADOW};
const wchar_t* names[]={L"Camera",L"Foreground",L"Refined mask",L"Background",L"Analysis region"};
void label(CDC& d,CRect r,CString s,CFont& font,COLORREF c,UINT flags=DT_LEFT){
    auto old=d.SelectObject(&font);d.SetBkMode(TRANSPARENT);d.SetTextColor(c);
    d.DrawText(s,r,DT_SINGLELINE|DT_VCENTER|DT_NOPREFIX|DT_END_ELLIPSIS|flags);
    d.SelectObject(old);
}
CRect fit(CRect a,int w=960,int h=540){
    double f=std::min(double(a.Width())/w,double(a.Height())/h);
    CSize sz(cvRound(w*f),cvRound(h*f));
    return CRect(a.CenterPoint()-CSize(sz.cx/2,sz.cy/2),sz);
}
void image(CDC& dc,CRect r,const Mat& m){
    dc.FillSolidRect(r,RGB(17,31,42));if(m.empty())return;
    auto dst=fit(r,m.cols,m.rows);
    Mat bgr,padded;
    if(m.channels()==1)cvtColor(m,bgr,COLOR_GRAY2BGR);else bgr=m;
    int pad=(4-bgr.cols%4)%4;
    if(pad||!bgr.isContinuous())copyMakeBorder(bgr,padded,0,0,0,pad,BORDER_CONSTANT|BORDER_ISOLATED);
    else padded=bgr;
    BITMAPINFO info{};auto& h=info.bmiHeader;
    h.biSize=sizeof(h);h.biPlanes=1;h.biBitCount=24;h.biWidth=padded.cols;h.biHeight=-padded.rows;
    dc.SetStretchBltMode(HALFTONE);dc.SetBrushOrg(0,0);
    StretchDIBits(dc.GetSafeHdc(),dst.left,dst.top,dst.Width(),dst.Height(),0,0,bgr.cols,bgr.rows,
        padded.data,&info,DIB_RGB_COLORS,SRCCOPY);
}
}
BEGIN_MESSAGE_MAP(CVPDTDlg,CDialogEx)
    ON_WM_PAINT()
    ON_WM_TIMER()
    ON_WM_SIZE()
    ON_WM_GETMINMAXINFO()
    ON_WM_DRAWITEM()
    ON_WM_CTLCOLOR()
    ON_WM_ERASEBKGND()
    ON_WM_HSCROLL()
END_MESSAGE_MAP()

BOOL CVPDTDlg::OnInitDialog(){
    CDialogEx::OnInitDialog();
    auto icon=AfxGetApp()->LoadIcon(IDR_MAINFRAME);SetIcon(icon,TRUE);SetIcon(icon,FALSE);
    white.CreateSolidBrush(whiteInk);
    auto font=[](CFont& f,int h,int weight){f.CreateFont(-h,0,0,0,weight,FALSE,FALSE,FALSE,
        DEFAULT_CHARSET,OUT_DEFAULT_PRECIS,CLIP_DEFAULT_PRECIS,CLEARTYPE_QUALITY,DEFAULT_PITCH,L"Segoe UI");};
    font(body,15,400);font(bold,15,600);font(brand,25,700);font(small,13,600);
    for(auto child=GetWindow(GW_CHILD);child;child=child->GetNextWindow())child->SetFont(&body);
    edge.SubclassDlgItem(IDC_SLIDER_FGTH,this);ncc.SubclassDlgItem(IDC_SLIDER_NCC,this);
    edge.SetRange(1,100);ncc.SetRange(20,95);
    CheckDlgButton(IDC_CHECK_SKIP,BST_CHECKED);CheckDlgButton(IDC_CHECK1,BST_CHECKED);CheckDlgButton(IDC_CHECK2,BST_CHECKED);
    CRect area;SystemParametersInfo(SPI_GETWORKAREA,0,&area,0);
    SetWindowPos(nullptr,0,0,std::min(1390L,area.Width()-22L),std::min(932L,area.Height()-22L),SWP_NOMOVE|SWP_NOZORDER);
    CenterWindow();ready=true;layout();
    auto sample=executableDir().parent_path()/L"Samples";
    auto combo=(CComboBox*)GetDlgItem(IDC_PRESET);
    if(fs::is_directory(sample)){
        for(auto& entry:fs::directory_iterator(sample)){
            if(!entry.is_regular_file())continue;
            CString ext(entry.path().extension().c_str());ext.MakeLower();
            if(ext!=L".mp4"&&ext!=L".avi"&&ext!=L".mov"&&ext!=L".mkv"&&ext!=L".webm")continue;
            files.push_back(entry.path());
        }
        sort(files.begin(),files.end());
        for(auto& path:files)combo->AddString(path.filename().c_str());
    }
    if(files.empty()){
        combo->AddString(L"Choose a video");
        combo->EnableWindow(FALSE);
        note=L"Open a fixed-camera clip to start. To populate the video list, place clips in Samples before launch.";
    }else guard([&]{open(files[0],CROISelection::preset(files[0]));});
    combo->SetCurSel(0);
    return TRUE;
}
void CVPDTDlg::layout(){
    CRect r;GetClientRect(r);int w=screenW=r.Width(),h=screenH=r.Height();
    if(w<960||h<675)return;
    auto put=[&](int id,int x,int y,int cx,int cy){GetDlgItem(id)->MoveWindow(x,y,cx,cy,FALSE);};
    put(IDC_PRESET,306,14,209,220);
    put(IDC_BUTTON_OPEN,526,11,105,34); put(IDC_PLAY,651,11,77,34);
    put(IDC_STEP,735,11,65,34);put(IDC_RESTART,807,11,76,34);
    put(IDC_BUTTON_SAVE_IMAGE,w-199,11,115,34);put(IDOK,w-76,11,60,34);
    auto left=[&](int id,int x,int y,int cx){put(id,x,y,cx,23);};
    left(IDC_RADIO_TL,28,114,125);left(IDC_RADIO3,158,114,125);
    left(IDC_RADIO4,28,141,125);left(IDC_RADIO7,158,141,125);
    left(IDC_RADIO5,28,168,125);left(IDC_RADIO6,158,168,125);
    left(IDC_CHECK_MSHADOW,28,195,240);
    left(IDC_SHOW,28,222,220);
    put(IDC_BUTTON_LOAD_ROI,28,254,80,29);put(IDC_SAVE_ROI,114,254,80,29);put(IDC_RESET,200,254,70,29);
    left(IDC_RADIO_TIME,28,341,120);left(IDC_RADIO10,158,341,115);
    left(IDC_CHECK1,28,369,244);left(IDC_CHECK2,28,396,248);left(IDC_CHECK_SKIP,28,423,244);
    put(IDC_SLIDER_FGTH,24,478,248,23);put(IDC_SLIDER_NCC,24,530,248,23);
    int bottom=h-45,sy=bottom-91;
    put(IDC_STATIC_PIC3,28,sy+21,36,32);put(IDC_STATIC_PIC5,70,sy+21,200,32);
    put(IDC_STATIC_PIC7,28,sy+59,118,26);put(IDC_STATIC_PIC8,152,sy+59,118,26);
    int x=304,width=w-x-16,tw=(width-24)/4;
    int th=std::min(tw*9/16,(bottom-157)/5);
    pane=CRect(x,106,x+width,bottom-th-34);
    GetDlgItem(pics[0])->MoveWindow(pane,FALSE);
    for(int j=0;j<4;j++)put(pics[j+1],x+j*(tw+8),bottom-th,tw,th);
    RedrawWindow(nullptr,nullptr,RDW_INVALIDATE|RDW_ALLCHILDREN);
}
void CVPDTDlg::OnSize(UINT t,int w,int h){CDialogEx::OnSize(t,w,h);if(ready&&t!=SIZE_MINIMIZED)layout();}
void CVPDTDlg::OnGetMinMaxInfo(MINMAXINFO* info){
    CDialogEx::OnGetMinMaxInfo(info);info->ptMinTrackSize={1130,762};
    // Allow a full HD client for off-screen recording on smaller desktops.
    info->ptMaxTrackSize.x=std::max(info->ptMaxTrackSize.x,2048L);
    info->ptMaxTrackSize.y=std::max(info->ptMaxTrackSize.y,1200L);
}
HBRUSH CVPDTDlg::OnCtlColor(CDC* dc,CWnd* wnd,UINT type){
    if(!ready)return CDialogEx::OnCtlColor(dc,wnd,type);
    dc->SetTextColor(ink);dc->SetBkColor(whiteInk);return (HBRUSH)white.GetSafeHandle();
}
void CVPDTDlg::OnPaint(){
    CPaintDC dc(this);if(!ready||IsIconic())return;
    int w=screenW,h=screenH,b=h-45;
    dc.FillSolidRect(0,0,w,h,surface);dc.FillSolidRect(0,0,w,57,navy);
    dc.FillSolidRect(0,54,289,3,RGB(49,200,180));
    label(dc,{18,0,104,54},L"VPDT",brand,whiteInk);
    label(dc,{103,0,298,54},L"Intersection monitoring",bold,RGB(199,225,232));
    dc.FillSolidRect(14,73,275,225,whiteInk);dc.FillSolidRect(14,308,275,b-298,whiteInk);
    auto section=[&](int y,CString s){label(dc,{28,y,270,y+21},s,small,sea);};
    section(84,L"REGIONS OF INTEREST");section(315,L"DETECTION");
    section(b-91,L"SIGNAL   /   WARNINGS");
    auto slider=[&](int y,CString name,CString value){
        label(dc,{28,y,211,y+23},name,body,ink);label(dc,{210,y,266,y+23},value,bold,sea,DT_RIGHT);
    };
    CString num;num.Format(L"%d",edge.GetPos());slider(454,L"Edge density",num);
    num.Format(L"%.2f",ncc.GetPos()/100.0);slider(506,L"NCC threshold",num);
    if(engine){
        auto& e=*engine;
        if(b>744){
            section(574,L"TRACKS");
            label(dc,{28,599,270,624},replay.camera.empty()?L"Pedestrian and vehicle tracks":L"Blue marks a candidate",body,ink);
            CString extra;
            if(e.roi.archive)extra=L"Live results in Analysis region";
            else if(e.roi.zones[Light].empty())extra=L"Set a signal to enable alerts";
            else extra.Format(L"%d alerts for review",e.alerts);
            label(dc,{28,622,274,646},extra,body,muted);
        }
        CString title=file.filename().c_str();
        if(e.roi.archive)title+=replay.camera.empty()||selection>=0||e.show?L"    /    Recorded overlays":L"    /    Archive tracks";
        if(large)title=names[large];
        label(dc,{304,65,w-453,101},title,bold,ink);
        CString stat;
        int s=(e.frame-1)/(half?12:24);
        stat.Format(L"%02d:%02d   Sample %d    %d ped.   %d veh.    %.1f ms",s/60,s%60,e.frame,e.ped,e.veh,ms);
        label(dc,{w-448,65,w-16,101},stat,bold,muted,DT_RIGHT);
    }
    int tw=(w-344)/4;
    for(int j=1;j<=4;j++){
        int x=304+(tw+8)*(j-1);
        label(dc,{x,pane.bottom+3,x+tw,pane.bottom+32},names[large==j?0:j],bold,muted);
    }
    CString msg=note;
    if(msg.IsEmpty()&&!replay.camera.empty()&&selection<0&&!engine->show)
        msg=L"Archive boxes redrawn in the viewer. Counts and panels recomputed. Warnings disabled.";
    if(msg.IsEmpty())msg=engine&&engine->roi.archive?L"Annotated recording. Original boxes are embedded. Counts and masks are recomputed. Warnings disabled.":
        L"Space   Play / pause       Right arrow   Step       Click a panel to enlarge it       Select a region to edit it";
    label(dc,{18,b+6,w-12,h-2},msg,body,sea);
}



void CVPDTDlg::OnDrawItem(int id,LPDRAWITEMSTRUCT di){
    CDC* dc=CDC::FromHandle(di->hDC); CRect a(di->rcItem);
    if(!ready){dc->FillSolidRect(a,whiteInk);return;}
    if(di->CtlType==ODT_BUTTON){
        bool primary=id==IDC_PLAY;
        bool dark=id==IDC_BUTTON_OPEN||id==IDC_STEP||id==IDC_RESTART||id==IDOK||id==IDC_BUTTON_SAVE_IMAGE;
        COLORREF bg=primary?RGB(59,213,183):dark?RGB(45,72,92):RGB(225,238,240);
        dc->FillSolidRect(a,di->itemState&ODS_SELECTED?RGB(33,144,139):bg);
        CString s;GetDlgItemText(id,s);label(*dc,a,s,bold,dark?whiteInk:ink,DT_CENTER);
        if(di->itemState&ODS_FOCUS){a.DeflateRect(3,3);dc->DrawFocusRect(a);}
        return;
    }
    if(!engine){
        dc->FillSolidRect(a,navy);
        if(id==IDC_STATIC_PIC0)label(*dc,a,L"Open video to begin",brand,whiteInk,DT_CENTER);
        return;
    }
    render(*dc,id);
}
void CVPDTDlg::render(CDC& dc,int id){
    auto& e=*engine;
    CRect a;GetDlgItem(id)->GetClientRect(a);
    if(id==IDC_STATIC_PIC3){image(dc,a,e.signal);return;}
    if(id==IDC_STATIC_PIC5||id==IDC_STATIC_PIC7||id==IDC_STATIC_PIC8){
        bool light=id==IDC_STATIC_PIC5;
        int status=light?e.light:(e.warning[id==IDC_STATIC_PIC8]?3:2);
        COLORREF colors[]={RGB(0,122,85),RGB(175,47,56),RGB(224,233,239),RGB(255,194,64)};
        dc.FillSolidRect(a,colors[status]);
        CString s=light?(status==2?(e.signal.empty()?L"Not configured":L"Unknown"):status?L"Red   /   Stop":L"Green   /   Walk"):
            (id==IDC_STATIC_PIC7?L"Vehicle":L"Pedestrian");
        if(status==3)s+=L"  !";
        label(dc,a,s,bold,status<2?whiteInk:ink,DT_CENTER);return;
    }
    int i=int(find(begin(pics),end(pics),id)-begin(pics));
    if(i>=5)return;
    if(i==large)i=0;else if(!i)i=large;
    Mat frames[]={e.overlay,e.foreground,e.refined,e.bg,e.masked};
    if(i==0&&selection>=0){
        Mat edit=raw.clone();e.roi.draw(edit,selection);
        Points pts;for(auto p:pending)pts.push_back(scaleUp(p));
        if(pts.size()>1)polylines(edit,pts,false,{42,221,255},2,LINE_AA);
        for(auto p:pts)circle(edit,p,5,{42,221,255},FILLED,LINE_AA);
        image(dc,a,edit);
    }else if(i==0 && (!e.roi.archive || (!replay.camera.empty()&&!e.show))){
        // Draw at the final viewport resolution. Composite offscreen so that
        // the unlabelled frame is never exposed between paint operations.
        CDC buffer; CBitmap bitmap;
        buffer.CreateCompatibleDC(&dc);
        bitmap.CreateCompatibleBitmap(&dc,a.Width(),a.Height());
        auto old=buffer.SelectObject(&bitmap);
        if(e.roi.archive){
            auto camera=replay.camera.rowRange(0,383); // omit the old FPS counter
            image(buffer,a,camera);
            display::tracks(buffer,fit(a,camera.cols,camera.rows),camera.size(),replay.boxes.at(e.frame));
        }else{
            Mat camera=raw;
            if(e.show){camera=raw.clone();e.roi.draw(camera);}
            image(buffer,a,camera);
            std::vector<display::Box> boxes;
            for(auto& t:e.tracker.mTObj)if(t.id>0&&!t.misses){
                auto viewport=fit(a);
                CPen pen(PS_SOLID,2,t.id==2?RGB(48,249,186):RGB(255,191,62));
                auto prev=buffer.SelectObject(&pen);
                bool first=true;
                for(auto p:t.pTrace){
                    CPoint point(viewport.left+MulDiv(p.x,viewport.Width(),X),viewport.top+MulDiv(p.y,viewport.Height(),Y));
                    if(first)buffer.MoveTo(point);else buffer.LineTo(point);
                    first=false;
                }
                buffer.SelectObject(prev);
                boxes.push_back({zoom(t.rNew),t.id==2?1:2,t.cntID});
            }
            display::tracks(buffer,fit(a),camera.size(),boxes);
        }
        dc.BitBlt(0,0,a.Width(),a.Height(),&buffer,0,0,SRCCOPY);
        buffer.SelectObject(old);
    }else image(dc,a,frames[i]);
}
void CVPDTDlg::guard(const function<void()>& f){
    try{f();}catch(const exception& ex){pause();note=CString(ex.what());update();}
}
void CVPDTDlg::update(){
    if(!ready)return;
    InvalidateRect(CRect(20,618,280,648),FALSE);
    InvalidateRect(CRect(304,61,screenW,105),FALSE);
    InvalidateRect(CRect(0,screenH-40,screenW,screenH),FALSE);
    InvalidateRect(CRect(304,pane.bottom,screenW,pane.bottom+32),FALSE);
    for(int id:pics)GetDlgItem(id)->Invalidate(FALSE);
    for(int id:{IDC_STATIC_PIC3,IDC_STATIC_PIC5,IDC_STATIC_PIC7,IDC_STATIC_PIC8})GetDlgItem(id)->Invalidate(FALSE);
}
void CVPDTDlg::pause(){
    KillTimer(1);playing=false;SetDlgItemText(IDC_PLAY,L"Play");
}
void CVPDTDlg::refresh(){
    if(engine){
        engine->show=IsDlgButtonChecked(IDC_SHOW)!=0;
        engine->annotate(raw);
    }
    update();
}
void CVPDTDlg::open(const fs::path& path,CROISelection config){
    pause();cancel();
    auto reader=make_unique<junction::Reader>(path,0,config.archive,half);
    auto model=make_unique<Engine>(config);
    model->nativeTracks=true;
    Mat first;
    if(!reader->next(first))throw runtime_error("Empty video.");
    model->detect=IsDlgButtonChecked(IDC_CHECK2)!=0;
    model->learn=IsDlgButtonChecked(IDC_CHECK1)!=0;
    model->process(first);
    video=std::move(reader);engine=std::move(model);raw=first;file=path;
    replay.open(path,config.archive&&half);
    replay.load(engine->frame);
    large=0;ms=0;ended=false;
    CheckDlgButton(IDC_RADIO_TIME,!config.night);CheckDlgButton(IDC_RADIO10,config.night);
    edge.SetPos(config.edge);ncc.SetPos(config.ncc);
    Invalidate(FALSE);refresh();
}
void CVPDTDlg::step(){
    if(!video||!engine||ended)return;
    if(!video->next(raw)){
        pause();ended=true;note=L"End of recording. Select Restart to play again.";update();return;
    }
    auto start=getTickCount();
    engine->process(raw);
    double t=1000.*(getTickCount()-start)/getTickFrequency();
    ms=ms?ms*.88+t*.12:t;
    replay.load(engine->frame);
    update();
}
void CVPDTDlg::OnTimer(UINT_PTR id){
    if(id==1&&playing)guard([&]{step();});
    else CDialogEx::OnTimer(id);
}
void CVPDTDlg::OnHScroll(UINT,UINT,CScrollBar*){
    if(!engine)return;
    engine->roi.edge=edge.GetPos();engine->roi.ncc=ncc.GetPos();
    InvalidateRect(CRect(18,451,275,554),FALSE);
}
void CVPDTDlg::cancel(){
    selection=-1;pending.clear();note.Empty();
    for(int id:tools)CheckDlgButton(id,BST_UNCHECKED);
    update();
}
void CVPDTDlg::finish(){
    if(selection<0)return;
    auto roi=engine->roi;
    if(selection==Mask||selection==Shadow)roi.zones[selection].insert(roi.zones[selection].end(),pending.begin(),pending.end());
    else roi.zones[selection]=pending;
    if(pending.empty())throw runtime_error("Pick points first. Esc cancels the edit.");
    try{roi.validate();}catch(...){pending.clear();throw;}
    open(file,roi);note=L"Region applied. Playback restarted to relearn the background.";update();
}
void CVPDTDlg::click(CPoint pt){
    if(!engine||selection<0)return;
    auto a=fit(pane);if(!a.PtInRect(pt))return;
    pending.emplace_back((pt.x-a.left)*X/a.Width(),(pt.y-a.top)*Y/a.Height());
    if(selection!=Walk&&selection!=Road&&pending.size()==2)finish();
    update();
}
void CVPDTDlg::OnCancel(){if(selection>=0)cancel();else{pause();CDialogEx::OnCancel();}}
BOOL CVPDTDlg::PreTranslateMessage(MSG* msg){
    if(ready&&selection>=0&&(msg->message==WM_LBUTTONDOWN||msg->message==WM_RBUTTONDOWN)&&
        (msg->hwnd==GetDlgItem(pics[0])->m_hWnd||msg->hwnd==m_hWnd)){
        CPoint p(msg->lParam);::MapWindowPoints(msg->hwnd,m_hWnd,&p,1);
        guard([&]{if(msg->message==WM_RBUTTONDOWN)finish();else click(p);});return TRUE;
    }
    if(ready&&msg->message==WM_KEYDOWN){
        if(selection>=0){
            if(msg->wParam==VK_RETURN){guard([&]{finish();});return TRUE;}
            if(msg->wParam==VK_BACK){if(!pending.empty())pending.pop_back();update();return TRUE;}
        }
        int id=GetFocus()?GetFocus()->GetDlgCtrlID():0;
        if(id!=IDC_PRESET&&id!=IDC_SLIDER_FGTH&&id!=IDC_SLIDER_NCC){
            if(msg->wParam==VK_RIGHT||msg->wParam==VK_SPACE){
                guard([&]{action(msg->wParam==VK_RIGHT?IDC_STEP:IDC_PLAY);});return TRUE;
            }
        }
    }
    return CDialogEx::PreTranslateMessage(msg);
}
BOOL CVPDTDlg::OnCommand(WPARAM w,LPARAM l){
    int id=LOWORD(w);
    if(ready&&((id==IDC_PRESET&&HIWORD(w)==CBN_SELCHANGE)||
        (id!=IDC_PRESET&&id>=1000&&HIWORD(w)==BN_CLICKED)||(id==IDOK&&l))){
        guard([&]{action(id);});return TRUE;
    }
    return CDialogEx::OnCommand(w,l);
}
void CVPDTDlg::action(int id){
    if(id==IDOK){pause();EndDialog(IDOK);return;}
    auto combo=(CComboBox*)GetDlgItem(IDC_PRESET);
    if(id==IDC_PRESET){
        int i=combo->GetCurSel();
        if(i>=0&&i<int(files.size()))open(files[i],CROISelection::preset(files[i]));
        GetDlgItem(IDC_PLAY)->SetFocus();
        return;
    }
    if(id==IDC_BUTTON_OPEN){
        pause();CFileDialog dlg(TRUE,nullptr,nullptr,OFN_FILEMUSTEXIST|OFN_NOCHANGEDIR,
            L"Video files|*.avi;*.mp4;*.mkv;*.mov;*.wmv;*.webm||",this);
        if(dlg.DoModal()==IDOK){
            fs::path path(dlg.GetPathName().GetString());
            open(path,CROISelection::preset(path));combo->SetCurSel(-1);
        }
        return;
    }
    if(!engine)return;
    if(id==IDC_STATIC_PIC0&&selection>=0)return;
    if(selection>=0)cancel();
    note.Empty();
    auto r=engine->roi;
    auto tool=find(begin(tools),end(tools),id);
    if(tool!=end(tools)){
        pause();large=0;selection=int(tool-begin(tools));
        for(int t:tools)CheckDlgButton(t,t==id);
        note=(selection==Walk||selection==Road)?L"Click polygon corners. Enter or right-click applies. Backspace undoes. Esc cancels.":
            L"Click two endpoints or opposite corners. Esc cancels.";
    }else if(id==IDC_PLAY){
        if(playing)pause();
        else{if(ended)open(file,r);SetTimer(1,half?83:42,nullptr);playing=true;SetDlgItemText(IDC_PLAY,L"Pause");}
    }else if(id==IDC_STEP){pause();step();}
    else if(id==IDC_RESTART)open(file,r);
    else if(id==IDC_RESET)open(file,CROISelection::preset(file));
    else if(id==IDC_CHECK_SKIP){half=IsDlgButtonChecked(id)!=0;open(file,r);}
    else if(id==IDC_RADIO_TIME||id==IDC_RADIO10){r.mode(id==IDC_RADIO10);open(file,r);}
    else if(id==IDC_CHECK1)engine->learn=IsDlgButtonChecked(id)!=0;
    else if(id==IDC_CHECK2){engine->detect=IsDlgButtonChecked(id)!=0;engine->tracker={};engine->ped=engine->veh=0;engine->warning[0]=engine->warning[1]=0;refresh();}
    else if(id==IDC_SHOW)refresh();
    else if(id==IDC_BUTTON_LOAD_ROI||id==IDC_SAVE_ROI){
        pause();bool load=id==IDC_BUTTON_LOAD_ROI;
        CFileDialog dlg(load,L"txt",load?nullptr:L"VPDT-regions.txt",OFN_NOCHANGEDIR|(load?OFN_FILEMUSTEXIST:OFN_OVERWRITEPROMPT),L"VPDT regions|*.txt||",this);
        if(dlg.DoModal()==IDOK){
            fs::path p(dlg.GetPathName().GetString());
            if(load){r.load(p);open(file,r);}else r.save(p);
        }
    }else if(id==IDC_BUTTON_SAVE_IMAGE){
        pause();
        auto path=executableDir()/L"captures"/to_wstring(chrono::system_clock::now().time_since_epoch().count());
        engine->annotate(raw,true);
        engine->save(path);note=L"Saved image, four panels, tracks and ROI to ";note+=path.c_str();
    }else for(int i=0;i<5;i++)if(id==pics[i])large=large==i?0:i;
    update();
}
