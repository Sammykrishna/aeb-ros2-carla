# A sharper camera

## Why

The recall measurement in [detector_recall.md](detector_recall.md) puts the camera's limit for a crossing child at about 25 m in clear weather. A 1.2 m child is 23 px tall there, on a 960 by 540 image with a 90 degree lens. More pixels on the child is the first thing to try, before any training.

## What others do

There are two ways to get more pixels on a far object, a narrower lens or a larger image. A [Mobileye patent](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10007854) describes the trade plainly: a narrow lens reaches further and misses what comes in from the side, and one answer is to carry both. Production front cameras have moved to wide lenses with more pixels, such as [Valeo's 100 degree, 1.7 megapixel camera](https://www.valeo.com/en/front-camera/). For the network, a [study of sliced inference](https://arxiv.org/abs/2611.12657) finds that one pass over a larger image beats cutting it into tiles, in accuracy and in time, as long as the network is trained at that size. Mine is not, so that result is a reason to test and not an answer.

I keep the 90 degree lens. A cyclist at 15 km/h on a collision course with a car at 20 km/h stays 37 degrees off the centre line, which a 60 degree lens never sees. None of my scenes has one, so a narrow lens would look better in my tests than it is.

## What I compare

All cameras sit in the same place and see the same simulator tick, so the comparison is paired.

| Name | Image | What the detector sees |
|---|---|---|
| 960 | 960 by 540 | whole image, today's setting |
| 1280 | 1280 by 720 | whole image |
| 1600 | 1600 by 900 | whole image |
| 1920 | 1920 by 1080 | whole image |
| 960 + crop | 1920 by 1080 | whole image shrunk to 960, plus the middle 960 by 540 at full detail |

The car drives at the child (30, 40 and 60 km/h) and at the parked car (50 km/h) without braking, in clear weather, rain, fog, night and low sun, and along the empty road in each. A detection counts only if it lies on the projected true box of the target, which is stricter than the earlier measurement. I also pass every box through the real fusion step with the same LiDAR scan, because a better box is worth nothing if fusion drops it. Three repeats each, with the starting gap shifted between them.

## Rules, written before any run

The covered range is the far edge of the last 5 m bin, counting outward from 10 m, up to which every bin has the target in at least 90 percent of frames.

1. **Not worse.** A candidate is out if its covered range is shorter than today's by 5 m or more for the child or the car in any weather, or if the share of empty road frames with a false detection rises by more than 0.5 points in any weather.
2. **Fast enough.** Measured live in the full pipeline, the 95th percentile from image stamp to fused object must stay under 50 ms, one simulator tick, and the share of late ticks may rise by at most 1 point over today's.
3. **Choice.** Among those left, the one with the longest covered range for the child in clear weather, pooled over the three speeds. If a cheaper one is within 5 m of it, the cheaper one.
4. **Worth it.** It must add at least 5 m for the child in clear weather over today's camera. Otherwise the camera stays.
5. **Closed loop.** The chosen camera then runs the child, car, weather and quiet scenes on seeds 30 to 39, and has to meet every mark in `config/regression.yaml` that today's camera meets on those same seeds.

**Amended after a smoke test of two runs, before the full recording.** Looking at the frames showed that the default weather is not clear at the Epic quality setting. Town04 comes with a fog density of 40, which the simulator draws only at Epic, so the same weather is clear at Low and hazy at Epic. I now record both and call them clear (Low, which the closed loop runs use) and haze (Epic). Rain, fog, night and low sun stay at Epic. The rules are unchanged, "any weather" now means all six, and "clear" means Low. The two smoke runs are not used. This also means that the car row called clear in [detector_recall.md](detector_recall.md), which comes from Epic recordings, was really haze.

What I expect: 1920 roughly doubles the 2D range for the child, to about 45 m, and fusion throws most of the gain away, because the child returns about one LiDAR point per frame and fusion asks for two. If so, the fusion step is the next thing to fix, with its own rules.

## Offline result

90 recorded runs, scored by `scripts/camera_compare.py` and read by `scripts/camera_report.py`. Covered range in metres of the camera box:

| | 960 | 1280 | 1600 | 1920 | 960 + crop |
|---|---|---|---|---|---|
| Child, clear | 25 | 25 | 25 | 30 | 35 |
| Child, haze | 20 | 25 | 25 | 30 | 30 |
| Child, rain | 15 | 20 | 20 | 25 | 25 |
| Child, low sun | 15 | 20 | 20 | 25 | 25 |
| Child, fog | 10 | 15 | 15 | 20 | 20 |
| Child, night | 10 | 15 | 20 | 20 | 25 |
| Car, clear | 45 | 50 | 25 | 30 | 75 |

Rule 1 removes 1600 and 1920, because the car in clear weather drops under 90 percent in the middle of its range (0.82 at 25 to 30 m for 1600 and at 30 to 35 m for 1920). Those car bins hold only about 11 frames, so one or two misses decide them. Rule 4 removes 1280, which adds nothing for the child in clear weather. That leaves the whole image plus the crop. It sees the same pixels as 1920 and does better with them, so for a network trained at 640 the size of the input matters and not only the pixels on the object.

After fusion the child's covered range is 10 m for every camera, as I expected.

Corrected later: that counts the camera path alone. The controller also gets the LiDAR clusters, and with both it already brakes for the child where perfect range would, see [fusion_child.md](fusion_child.md).

## Speed, first try

Ten live runs each (PED_cross_40 and CCRs_50_flat, seeds 20 to 24). The whole image plus the crop fails rule 2. The highest 95th percentile in a run was 57.7 ms at Low and 62.2 ms at Epic, against 27.0 and 25.7 ms today, and 26.5 percent of ticks were late at Epic against none.

Measured apart, the detector takes 16.6 ms for two views against 7.8 ms for one, and 10.0 ms at half precision. Drawing two 960 cameras, one wide and one narrow, takes as long as one at 1920, so that does not help. A freshly started Epic server draws at 70 ms a tick and settles to about 18 ms once the detector has run beside it, so timing has to be taken after that.

**One retry, written before running it.** Half precision, same seeds, same limits. Offline it has to match full precision, with recall within 0.05 in every 5 m bin that holds 40 or more frames. If the retry misses rule 2 today's camera stays.

## Speed, the retry

Offline, half precision gives the same verdict as full precision in 99.95 percent of 6252 frames, and no bin of 40 or more frames moves by more than 0.025, so it passes that check. Live, ten runs in each row:

| | Median delay | Highest 95th percentile in a run | Late ticks |
|---|---|---|---|
| 960, Low | 20.5 ms | 27.0 ms | 0.1 % |
| 960 + crop, Low | 41.5 ms | 57.7 ms | 0.5 % |
| 960 + crop, half precision, Low | 32.7 ms | 52.1 ms | 0.5 % |
| 960, Epic | 21.0 ms | 25.7 ms | 0.1 % |
| 960 + crop, Epic | 51.1 ms | 62.2 ms | 26.5 % |
| 960 + crop, half precision, Epic | 32.8 ms | 54.0 ms | 0.6 % |

Half precision cures the late ticks but not the tail of the delay. One of ten runs at Low and seven of ten at Epic are above 50 ms, by up to 4 ms. The rule is missed, so today's camera stays, and rule 5 was not run.

The Epic runs of the retry come from two server sessions, because a time limit of mine cut the first one short. The five child runs are from the first (50.7 to 54.0 ms) and the parked car runs from the second (33.9 to 52.4 ms), so the scene and the session cannot be told apart in that difference. The simulator also crashed once at the start of the Low runs, for a reason I did not find.

The sharper camera stays in the code, switched off. `image_width:=1920 centre_crop:=true half_precision:=true` turns it on.

What this does not say is that the sharper camera brakes worse. All 40 of its runs avoided the target. The simulator shares the graphics card with the detector here, which a car would not do, so the delay on this machine is a cautious number.
