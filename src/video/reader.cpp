#include "stdafx.h"
#include "reader.hpp"
#include <fstream>
#include <opencv2/imgcodecs.hpp>
using namespace junction;
namespace junction {
fs::path executableDir(){
    wchar_t path[32768];
    auto len=GetModuleFileNameW(nullptr,path,32768);
    return fs::path(std::wstring(path,len)).parent_path();
}
Reader::Reader(const fs::path& file,double start, bool archive, bool half){
    const auto ffmpeg=executableDir()/L"ffmpeg.exe";
    if(!fs::is_regular_file(ffmpeg))throw std::runtime_error("Place ffmpeg.exe beside the program.");
    if(!fs::is_regular_file(file))throw std::runtime_error("Video file not found.");
    // Direct process launch, no shell or script interpolation.
    auto command=L"\""+ffmpeg.wstring()+L"\" -nostdin -v error -threads 2 -ss "+
        std::to_wstring(start)+L" -protocol_whitelist file,pipe -i \""+fs::absolute(file).wstring()+
        L"\" -an -sn -dn -filter_threads 1 -vf fps="+std::to_wstring(half?12:24)+
        (archive?L",crop=iw*0.776:ih*0.570:iw*0.218:ih*0.012":L"")+
        L",scale=960:540:flags=area -pix_fmt bgr24 -f rawvideo pipe:1";
    SECURITY_ATTRIBUTES sa{sizeof(sa),nullptr,TRUE};
    HANDLE writer=nullptr;
    if(!CreatePipe(&stream,&writer,&sa,1024*1024))throw std::runtime_error("Video pipe failed.");
    SetHandleInformation(stream,HANDLE_FLAG_INHERIT,0);
    HANDLE nullFile=CreateFileW(L"NUL",GENERIC_READ|GENERIC_WRITE,FILE_SHARE_READ|FILE_SHARE_WRITE,
        &sa,OPEN_EXISTING,0,nullptr);
    STARTUPINFOW si{}; si.cb=sizeof(si);si.dwFlags=STARTF_USESTDHANDLES;
    si.hStdOutput=writer;si.hStdError=nullFile;si.hStdInput=nullFile;
    PROCESS_INFORMATION pi{};
    BOOL ok=CreateProcessW(ffmpeg.c_str(),command.data(),nullptr,nullptr,TRUE,CREATE_NO_WINDOW,
                          nullptr,nullptr,&si,&pi);
    CloseHandle(writer); CloseHandle(nullFile);
    if(!ok){CloseHandle(stream);throw std::runtime_error("FFmpeg could not start.");}
    CloseHandle(pi.hThread);process=pi.hProcess;
}
Reader::~Reader(){
    CloseHandle(stream);
    if(WaitForSingleObject(process,300)==WAIT_TIMEOUT){
        TerminateProcess(process,1);WaitForSingleObject(process,1000);
    }
    CloseHandle(process);
}
bool Reader::next(cv::Mat& image){
    image.create(H,W,CV_8UC3);
    DWORD remaining=H*W*3;
    while(remaining){
        DWORD n=0;
        if(!ReadFile(stream,image.data+(H*W*3-remaining),remaining,&n,nullptr)||!n){
            DWORD code=1;
            WaitForSingleObject(process,1000);
            GetExitCodeProcess(process,&code);
            if(code!=0||remaining!=H*W*3) throw std::runtime_error("Could not decode the selected video.");
            return false;
        }
        remaining-=n;
    }
    return true;
}
void saveImage(const fs::path& file,const cv::Mat& frame){
    std::vector<uchar> bytes;
    if(!cv::imencode(".png",frame,bytes))throw std::runtime_error("PNG encoding failed.");
    std::ofstream out(file,std::ios::binary);
    out.write(reinterpret_cast<const char*>(bytes.data()),bytes.size());
    out.close();
    if(!out)throw std::runtime_error("Cannot save image.");
}
}
