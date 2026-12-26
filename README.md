# VPDT · Vehicle and Pedestrian Detection and Tracking

C++17 · OpenCV · Windows MFC · 2013–2016 research project

VPDT follows people and vehicles in fixed-camera video. This edition ports the original VPDT V5 application to Visual Studio 2022. It retains the rule classifier and updates background modeling, track association and the review interface.

[Video results and processing pipeline](https://ghimiredeepak.com.np/case-studies/vpdt.html) · [नेपाली](https://ghimiredeepak.com.np/ne/case-studies/vpdt.html)

![VPDT tracking pedestrians and a car at a crossing](docs/interface.webp)

## Quick start

1. Install Visual Studio 2022 with MSVC v143, x64 MFC and a Windows SDK.
2. Place the OpenCV **4.0.1** Windows build at `deps/opencv/build` (containing `include` and `x64/vc15`) and a standalone FFmpeg executable at `deps/ffmpeg.exe`. Alternatively, set the MSBuild properties `OpenCVRoot` and `FFmpegExe` to the build directory and executable.
3. Open [VPDT.sln](VPDT.sln), select **Release | x64**, build and press F5. Choose **Open video** for your own 16:9 clip or put clips in `Samples/` before launch. Camera recordings and runtimes are excluded.

**Space** plays or pauses. **Right** steps one sample. Click a diagnostic panel to enlarge it. Draw pedestrian and vehicle polygons with the mouse, then press Enter. For the signal, masks and stop lines, pick two points. Save the regions to reuse them. **Save image** exports the image, diagnostic panels, regions and current tracks to `Release/captures/`.

## Display overlays

VPDT draws tracks and labels in the Windows viewer after fitting the image to the panel. Labels move to a free edge when boxes overlap. Small previews show outlines only. Image exports use the OpenCV renderer.

The [day and night replays](https://ghimiredeepak.com.np/case-studies/vpdt.html#replay) each show 20 seconds of the full application. The viewer redraws boxes recovered from the annotated recordings. Green indicates a pedestrian, amber a vehicle and blue an unclassified candidate. The original recordings still drive the counts and diagnostics.

At 12 samples/s the viewer can read a local `daylight.avi.replay/` or `Night.avi.replay/` folder beside the corresponding archive AVI. Each line of `boxes.txt` starts with a one-based sample number followed by space-separated `class,x,y,width,height` entries (0 candidate, 1 pedestrian, 2 vehicle). Matching 774 × 410 PNGs such as `1870.png` omit the old track annotations. The viewer crops the bottom 27 pixels containing timing text. Without these optional files it displays the original recording. Camera footage and derived frames are excluded from this repository.

## Inspect the pipeline

| Stage | Implementation |
| --- | --- |
| Learn the scene | [Two-component color model, local edge changes and shadow filtering](VPDT/VehicleTracking.cpp) |
| Track regions | [Overlap and velocity matching](VPDT/RectangleTracking.cpp) with up to four missed samples |
| Classify tracks | [VPDT decision rules](VPDT/Rules.cpp) using shape, motion and position |
| Review events | [Pedestrian signal](VPDT/TrafficLight.cpp) and [regions and line crossings](VPDT/ROISelection.cpp) |

Configure the pedestrian signal and both stop lines for event review. Without a stop line, a conflicting track can trigger a flag anywhere in its analysis zone. Unknown signals suppress flags. Shadows and overlapping people can fragment or merge tracks. A flag requires human review.

## Test and export

Run from the repository root in PowerShell. The first command checks synthetic crossings, signal changes and short gaps without camera data. Exit code 0 indicates success.

```powershell
(Start-Process .\Release\VPDT.exe -ArgumentList '--self-test' -Wait -PassThru).ExitCode
Start-Process .\Release\VPDT.exe -ArgumentList '--test Samples\clip.mp4 output\test 96' -Wait
Start-Process .\Release\VPDT.exe -ArgumentList '--export Samples\clip.mp4 output\frames 120' -Wait
```

Use a new output directory for each run. The limit counts 12 Hz samples. Zero processes the whole file. See `test.log` for timings. Export writes four PNG sequences per sample, including the overlay and masks. The 32-sample benchmark compares the scalar and packed background updates only. The two models differ in their variance representation.

## Related paper

Deepak Ghimire, Sunghwan Jeong, Sang Hyun Park and Joonwhoan Lee. [Object tracking via background subtraction for monitoring illegal activity in crossroad](https://doi.org/10.1117/12.2242877). *Proceedings of SPIE*, 10011, 1001103, 2016.
