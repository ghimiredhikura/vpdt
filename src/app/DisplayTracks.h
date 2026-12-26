#pragma once
#include "Engine.h"
#include <map>

namespace display {
struct Box {
    cv::Rect bounds;
    int category; // 0 unclassified, 1 pedestrian, 2 vehicle
    int id = 0;
};

// The old screen recording already has rasterized text. An optional 12 Hz
// presentation layer pairs cleaned camera frames with recovered rectangles.
// Never substitute these frames or boxes for the input to Engine::process.
struct Replay {
    fs::path dir;
    std::map<int, std::vector<Box>> boxes;
    int sample = 0;
    cv::Mat camera;

    void open(const fs::path& video, bool enabled) {
        boxes.clear();
        camera.release();
        sample = 0;
        if (!enabled) return;
        dir = video;
        dir += L".replay";
        std::ifstream in(dir / L"boxes.txt");
        std::string line;
        while (std::getline(in,line)) {
            std::replace(line.begin(),line.end(),',',' ');
            std::istringstream row(line);
            int index;
            if (!(row >> index) || index < 1) continue;
            std::vector<Box> tracks;
            Box b;
            auto& r = b.bounds;
            while (row >> b.category >> r.x >> r.y >> r.width >> r.height) {
                if (b.category >= 0 && b.category <= 2 && r.x >= 0 && r.y >= 0 &&
                    r.width > 0 && r.height > 0 && r.x <= 774-r.width && r.y <= 383-r.height)
                    tracks.push_back(b);
            }
            boxes[index] = std::move(tracks);
        }
    }

    bool load(int index) {
        if (sample == index) return !camera.empty();
        sample = index;
        camera.release();
        if (!boxes.count(index)) return false;
        std::ifstream f(dir / (std::to_string(index)+".png"),std::ios::binary);
        if (!f) return false;
        std::vector<uchar> bytes((std::istreambuf_iterator<char>(f)),{});
        if (bytes.empty()) return false;
        auto frame = cv::imdecode(bytes,cv::IMREAD_COLOR);
        if (frame.size() != cv::Size(774,410)) return false;
        camera = frame;
        return true;
    }
};

inline void tracks(CDC& dc, CRect view, cv::Size size, const std::vector<Box>& data) {
    const COLORREF colors[] = {RGB(115,192,255),RGB(48,249,186),RGB(255,191,62)};
    const wchar_t* names[] = {L"Candidate",L"Pedestrian",L"Vehicle"};
    const COLORREF dark = RGB(10,30,48);
    int saved = dc.SaveDC();
    dc.IntersectClipRect(view);
    const int px = std::clamp(view.Width()/55,16,30);
    const int stroke = std::max(2,px/7);
    CFont font;
    font.CreateFont(-px,0,0,0,FW_BOLD,FALSE,FALSE,FALSE,DEFAULT_CHARSET,OUT_DEFAULT_PRECIS,
        CLIP_DEFAULT_PRECIS,ANTIALIASED_QUALITY,DEFAULT_PITCH,L"Segoe UI");
    dc.SelectObject(&font);
    dc.SetBkMode(TRANSPARENT);
    dc.SetTextColor(RGB(255,255,255));
    std::vector<CRect> bounds, used;
    auto project = [&](cv::Point p) {
        return CPoint(view.left+MulDiv(p.x,view.Width(),size.width),
                      view.top+MulDiv(p.y,view.Height(),size.height));
    };
    for (const auto& b : data) {
        CRect r(project(b.bounds.tl()),project(b.bounds.br()));
        bounds.push_back(r);
        for (int j=-1;j<=stroke;j++) {
            CRect line=r;
            line.DeflateRect(j,j);
            if (line.IsRectEmpty()) break;
            auto color=(j<0 || j==stroke)?dark:colors[b.category];
            dc.Draw3dRect(line,color,color);
        }
    }
    if (view.Width() >= 500) for (size_t i=0;i<data.size();++i) {
        const auto& b=data[i];
        CString text(names[b.category]);
        if (b.id) text.AppendFormat(L" %d",b.id);
        auto r=bounds[i];
        auto extent=dc.GetTextExtent(text);
        int w=extent.cx+px, h=extent.cy+px/3;
        // Try both ends of each edge. Never cover another label or a track.
        const CPoint starts[]={{r.left,r.top-h},{r.right-w,r.top-h},
            {r.left,r.bottom},{r.right-w,r.bottom},{r.left-w,r.top},{r.right,r.top}};
        for (auto p : starts) {
            CRect tag(CPoint(std::clamp(p.x,view.left,view.right-w),p.y), CSize(w,h));
            if (tag.top<view.top || tag.bottom>view.bottom) continue;
            auto overlaps=[&](const CRect& other){return !(tag & other).IsRectEmpty();};
            if (std::any_of(bounds.begin(),bounds.end(),overlaps) ||
                std::any_of(used.begin(),used.end(),overlaps)) continue;
            dc.FillSolidRect(tag,dark);
            dc.FillSolidRect(tag.left,tag.top,stroke+2,h,colors[b.category]);
            used.push_back(tag);
            tag.left+=stroke+2;
            dc.DrawText(text,tag,DT_SINGLELINE|DT_VCENTER|DT_CENTER|DT_NOPREFIX);
            break;
        }
    }
    dc.RestoreDC(saved);
}
}
