# VPDT · Vehicle and Pedestrian Detection and Tracking

C++17 · OpenCV · Windows MFC · 2013–2016 research project

VPDT tracks pedestrians and vehicles at intersections. It combines background subtraction, motion tracking and pedestrian signal detection to flag crossings for review.

[Project overview](https://ghimiredeepak.com.np/case-studies/vpdt.html) · [नेपाली](https://ghimiredeepak.com.np/ne/case-studies/vpdt.html)

![VPDT tracking pedestrians and a car at a crossing](docs/interface.webp)

## Run

Install Visual Studio 2022 with C++ and x64 MFC. Place OpenCV 4.0.1 in `deps/opencv/build` and FFmpeg at `deps/ffmpeg.exe`. Open [VPDT.sln](VPDT.sln), select **Release | x64** and press F5. Use **Open video** to load a fixed-camera clip.

[Setup, controls and batch tests](docs/guide.md) · [Tracking pipeline](src/tracking/) · [Day and night demonstrations](https://ghimiredeepak.com.np/case-studies/vpdt.html#replay)

## Related paper

Deepak Ghimire, Sunghwan Jeong, Sang Hyun Park and Joonwhoan Lee. [Object tracking via background subtraction for monitoring illegal activity in crossroad](https://doi.org/10.1117/12.2242877). *Proceedings of SPIE*, 10011, 1001103, 2016.
