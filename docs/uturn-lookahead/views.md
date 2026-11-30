# D455 camera stills through the J08 U-turns

These two centered drives used a 0.5 m lookahead and 14 blue cones on each outer semicircle. Each link opens a lossless 1280 × 720 PNG. Read the figures from left to right, then down. [Compare both ends with the angle slider](compare-views.html) · [East contact sheet](views-east.jpg) · [West contact sheet](views-west.jpg)

The rear axle enters the semicircle at the tangent on the incoming arm (0°), passes the nose at 90°, and reaches the outgoing tangent at 180°. Each still uses the nearest recorded exposure to the requested angular position. Heading is chassis yaw relative to the incoming arm. Pan is the physical camera angle relative to the chassis.

| Target around bend | East · left turn | West · right turn |
|---:|---|---|
| 0° | [Capture 337 · 11.20 s](views-east/000.png) | [Capture 337 · 11.20 s](views-west/000.png) |
| 20° | [Capture 345 · 11.47 s](views-east/020.png) | [Capture 345 · 11.47 s](views-west/020.png) |
| 40° | [Capture 354 · 11.77 s](views-east/040.png) | [Capture 353 · 11.73 s](views-west/040.png) |
| 60° | [Capture 362 · 12.03 s](views-east/060.png) | [Capture 361 · 12.00 s](views-west/060.png) |
| 80° | [Capture 371 · 12.33 s](views-east/080.png) | [Capture 369 · 12.27 s](views-west/080.png) |
| 100° | [Capture 379 · 12.60 s](views-east/100.png) | [Capture 377 · 12.53 s](views-west/100.png) |
| 120° | [Capture 388 · 12.90 s](views-east/120.png) | [Capture 385 · 12.80 s](views-west/120.png) |
| 140° | [Capture 396 · 13.17 s](views-east/140.png) | [Capture 394 · 13.10 s](views-west/140.png) |
| 160° | [Capture 404 · 13.43 s](views-east/160.png) | [Capture 402 · 13.37 s](views-west/160.png) |
| 180° | [Capture 413 · 13.73 s](views-east/180.png) | [Capture 411 · 13.67 s](views-west/180.png) |

The original runs retained RGB at captures 1, 410 and 820. The 20° samples above are Isaac Sim reconstructions at the recorded chassis pose and measured shaft angle for each exposure. Capture 410 supplies an original detector image from both runs, 13.63 s after startup. [East original · 173.7°](views-east/original-rgb-0410.png) · [West original · 178.3°](views-west/original-rgb-0410.png)

Across the six saved checkpoints, the replay differed by 0.21–0.64 RGB levels on average per channel on a 0–255 scale. At capture 410, the 99th-percentile channel difference was three levels at both ends. The manifests report the error at each checkpoint, achieved angles, capture times and camera calibration. [East manifest](views-east.json) · [West manifest](views-west.json) · [Replay script](../../autonomy/render_uturn_views.py)
