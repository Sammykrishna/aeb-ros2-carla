# How often the detector sees what is there

## Why

Two things limit the car before the controller does anything: how early the camera detector finds the object, and what happens when it misses. The pedestrian work showed the child is fused at about 27 m but steadily only from about 19 m, and the weather runs crashed in fog and sometimes at night. I had assumed the detector was the cause and had not measured it against the true range.

## What I measure, and what each result decides, written before looking at any numbers

From the recorded runs I take every frame in which the target is in front of the car, with the true bumper gap from the simulator, and count how often the pipeline had it. Two counts: a 2D box from the detector (camera only), and a fused object (camera plus LiDAR). The difference shows where the LiDAR step loses an object the camera found. I do it in 5 m bins of true gap, for the car at 50 km/h and the crossing child at 20, 30, 40 and 60 km/h in clear weather, and for the car and the child at 30 km/h in rain, fog, night and low sun. The empty road in every weather gives the false detection rate per frame.

The range at which a detection is needed is `r_need(v) = v^2 / (2 * 4.05) + 0.6 * v + 3`, which is the stopping distance at the car's real deceleration, the 0.2 s response delay and about 0.4 s for the tracker to confirm, and the 3 m margin. The script prints it for each speed, and it comes to about 10, 17, 25 and 47 m at 20, 30, 40 and 60 km/h. A bin counts as covered when at least 90 percent of its frames have the object.

Decisions:

- If the clear weather recall is below 90 percent in either of the two 5 m bins that cover the 10 m from `r_need(v)` outward, for the child or the car, the camera detector is a bottleneck in clear weather, and fine-tuning on labelled simulator frames is worth trying, with the split by town and weather so the test scenes are held out.
- If clear weather is covered but a bad weather is not, the cause is the image, and a LiDAR only path is the better first lever, because the simulated LiDAR does not see the weather (it has no fog or rain attenuation, so this is optimistic and will be said so).
- If the fused count is clearly below the 2D count in some bin, the fusion step loses objects and I look there before either.
- If the empty road gives any false detection per frame above 0.1 percent in any weather, the confidence threshold cannot be lowered to buy range.

This measures the detector as the full pipeline sees it. It does not say what a different detector would do, and the classes are not checked, since each scene has one road user.

## What it showed

Corrected later: the car row called clear below comes from recordings at Epic quality, where Town04's default weather draws a haze, so it is a hazy result. In truly clear weather the car is covered to 45 m, see [camera_resolution.md](camera_resolution.md). The child rows called clear were recorded at Low and stand.

Recorded runs, 10 seeds each (20 for the clear weather child), counted from `scripts/detector_recall.py`, per 5 m bin of true bumper gap in `benchmarks/detector_recall.csv`. The weather bags are the older Epic quality ones, so only the pattern counts there. The clear weather child bags are from the current controller, which makes no difference to what the detector sees.

Where the share of frames with an object first falls under 90 percent:

| Target | 2D box, camera only | Fused, camera plus LiDAR | Range needed |
|---|---|---|---|
| Car at 50 km/h, clear | 40 to 45 m (0.93, then 0.73 at 45 to 50) | 40 to 45 m (0.87) | 35 to 45 m |
| Child, clear | 15 to 20 m at 20 km/h (0.86), 20 to 25 m at 30 (0.78), 25 to 30 m at 40 and 60 (0.74, 0.69) | 10 to 15 m at 20 (0.84), 40 (0.86) and 60 (0.86), 15 to 20 m at 30 (0.60) | 10 to 20 m at 20 km/h, 17 to 27 m at 30, 25 to 35 m at 40, 47 to 57 m at 60 |
| Car in rain, low sun, night, fog | 35 to 40, 25 to 30 and 25 to 30, 20 to 25 m | the same, within 0.02 | 35 to 45 m |
| Child in rain, low sun, night, fog at 30 km/h | 15 to 20, 15 to 20, 10 to 15, 10 to 15 m | the same | 17 to 27 m |

Reading the four rules I wrote down first:

1. **The camera is a bottleneck in clear weather for the child.** The 2D box has the child in 99 percent of the frames at 15 to 20 m, 78 percent at 20 to 25 m, 37 percent at 25 to 30 m and rarely beyond 30 m, whatever the speed. The car is fine to about 45 m. At 60 km/h the child would have to be seen at 47 to 57 m, where the box is there in 0 to 5 percent of frames. No setting of the controller can make up for that. The camera has a focal length of 480 px, so a 1.2 m child is 23 px tall at 25 m and 12 px at 47 m, and a 0.4 m wide one is 8 px and 4 px wide. This is a pixel count problem as much as a detector one, and a longer lens or a larger image would move it more than training would.
2. **Bad weather moves the camera's limit far inward.** The car, seen to 40 to 45 m in clear weather, is seen to 20 to 25 m in fog, with 0 percent beyond 30 m, and 25 to 30 m at night and in low sun. The simulated LiDAR does not see the weather at all, which flatters a LiDAR fallback and I will say so wherever I report it.
3. **The fusion step loses the child, and this is the biggest finding.** At 15 to 20 m the camera has the child in 99 percent of frames at 30 km/h and the fused object in 60 percent. At 20 to 25 m it is 78 against 26 percent, and at 25 to 30 m 37 against 4. At 40 km/h it is 95 against 50 at 15 to 20 m and 95 against 21 at 20 to 25. The camera sees the child and the LiDAR step does not return an object for it. For the car the loss is 0 to 8 points. So most of the range the child could have had is thrown away by the association with the point cloud, before any question of training a better detector. I look at this first, with raw point clouds.
4. **The empty road gives false detections only at night**, 1.4 percent of frames, 1.2 percent fused, none in clear weather, rain, fog or low sun. The controller never braked for them, so the persistence in the tracker handles it, but it rules out lowering the confidence threshold at night to buy range.

What this means for the order of work. The cheapest and largest gain is the fusion step for small objects, then a LiDAR only path that does not depend on the box at all, then the camera resolution and the detector. I record raw point clouds for a few runs of each scene to see what the LiDAR actually returns for the child inside the box.

## What came of it

The LiDAR only path in [lidar_fallback.md](lidar_fallback.md) is the answer to the weather rows. The fusion loss on the child is only half fixed: the pooled clusters beat the old fused object everywhere, but a single frame still has a LiDAR point on the child in only 52 to 84 percent of frames at 15 to 25 m. Fine-tuning the detector is not done. The camera box for the child falls from 0.99 at 15 to 20 m to 0.37 at 25 to 30 m, which is a pixel count limit of the 960 by 540 image at 90 degrees, and the next lever there is the camera itself.
