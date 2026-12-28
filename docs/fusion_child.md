# Is the fusion step worth fixing for the child?

Note added later: the answer below holds for the controller as it was, with a crossing limit of 30 m. With the limit at 40 m, missing LiDAR hits do decide some runs at 60 km/h, see [crossing_limit.md](crossing_limit.md).

## Rule, written before looking at the held-out recordings

On seeds 0 and 1 of `bags_lidar` neither candidate made the controller brake earlier for the child, and neither did perfect range. Before building anything I check that on recordings that had no part in it: seeds 2 and 3 of `bags_lidar`, and the 40 child runs of `bags_fb2` with their live objects.

A fusion fix is worth building only if perfect range, in the same controller, makes the median first brake at least 1 m earlier than today's objects in some child scene. If it does, the candidate that recovers the most of that goes on to the closed loop, provided it brakes in no quiet scene. If it does not, fusion stays as it is.

## Why I looked

[camera_resolution.md](camera_resolution.md) found that the child's covered range after fusion is 10 m for every camera I tried, because fusion wants two LiDAR points in the box and the child often returns one. I called that the bottleneck.

## What others do

[Faraway-Frustum](https://arxiv.org/pdf/2011.01404) keeps an object however few points its frustum holds, and finds the range with a histogram of the points in place of a network. A [LiDAR, camera and map fusion paper](https://arxiv.org/html/2410.22314v1) gets a second depth from the size of the box, for an object that stands on the ground, and uses it when matching boxes to clusters. It gives no gate. That suggests two candidates: accept a single point if it agrees with the range implied by the foot of the box, and, if there is no point at all, use the foot range itself.

## What seeds 0 and 1 showed

On this level road the foot of the box gives the child's range within about 5 percent. Between 15 and 25 m, 5 of 74 single points in the child's box were more than 1.5 m off, and the foot check removed all of those.

But the single point adds almost nothing, because the LiDAR clusters of [lidar_fallback.md](lidar_fallback.md) already reach the controller and cover most of the same frames. At 15 to 25 m a single point raised the share of frames with an object in only 3 of 12 scene and range bins, by 3 to 8 points. My 10 m figure counted the camera path alone, which is not what the controller gets.

## Result on the held-out recordings

Median gap at the first brake over the 40 runs of `bags_fb2`, seeds 20 to 29, from `scripts/perfect_range_replay.py`:

| Child at | Recorded live | Today's objects, replayed | Perfect range |
|---|---|---|---|
| 20 km/h | 8.4 m | 8.7 m | 8.6 m |
| 30 km/h | 15.5 m | 15.7 m | 15.7 m |
| 40 km/h | 23.7 m | 24.2 m | 23.6 m |
| 60 km/h | 29.2 m | 29.9 m | 29.9 m |

Perfect range does not make the median brake earlier in any scene, so the rule says fusion stays as it is. Single runs do differ: at 40 km/h the worst of ten braked 2.9 m later than with perfect range, and still avoided the child. The foot range lowered the median by 0.35 m at 30 km/h and in one run at 40 km/h braked 4 m later than today, so it does harm. On seeds 2 and 3 of `bags_lidar` neither candidate moved the first brake by more than 0.4 m. The single point could not be replayed on `bags_fb2`, which has no point clouds. The two candidates were scratch code and are not in the repository.

## What does limit the child

At 60 km/h every run starts braking just inside 30 m, with perfect range too. That is the controller's own limit: the crossing prediction ignores objects beyond 30 m. With the limit at 40 m today's objects brake at a median of 36.7 m, close to the 36.9 m that perfect range reaches with the limit at 60 m. Eight of these ten runs hit the child, at 18 to 24 km/h.

The limit is there for a reason ([pedestrian_prediction.md](pedestrian_prediction.md)): beyond it the sideways speed of still objects is noisy. On the same 120 quiet recordings none has a crossing threat at 30 m, and 3 have one strong enough to brake at 40 m, two of them between parked cars and one beside a car in the next lane. So the number cannot just be raised. Those recordings are older than the LiDAR clusters, so they do not show what the clusters add.

## What this does not say

All of it is a replay up to the first brake on a level road, with a child who walks in a straight line and a LiDAR that weather does not touch. With a LiDAR that fades in fog, the camera path would matter more than it does here.
