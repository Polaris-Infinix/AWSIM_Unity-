# AWSIM ground-truth occupancy grid

Unity scripts for [AWSIM Labs](https://github.com/autowarefoundation/AWSIM-Labs) (Unity 2022.3.62f1) that publish a
ground-truth 2D occupancy grid aligned with the PointPillars input, plus a helper that enables keyboard driving on Play.

## Files

| File | What it does |
|---|---|
| `Assets/OccupancyGridGT.cs` | Publishes the ground-truth occupancy grid (`nav_msgs/OccupancyGrid`). |
| `Assets/KeyboardDriveOnPlay.cs` | On Play, switches the ego from Autonomous to Manual (keyboard) control and shifts into D. |
| `patches/rgl-scenemanager-expose-scene-time.patch` | Two-line change to the RGL plugin so the grid can use the LiDAR scan's exact timestamp. |

## Install

1. Copy `Assets/*.cs` and their `.meta` files into the AWSIM Labs project's `Assets/` folder.
2. Apply the RGL patch from the project root:
   ```bash
   git apply /path/to/patches/rgl-scenemanager-expose-scene-time.patch
   ```
   `OccupancyGridGT.cs` does not compile without it. Re-apply it after updating the RGL plugin.
3. For scenes whose meshes are not Read/Write enabled (in Nishishinjuku: `SJK01_P04`, `SJK01_P06`), enable
   **Read/Write** in the model import settings. Otherwise those meshes are skipped and a warning is logged.

Both scripts spawn themselves on Play (`AutoSpawn` / `Enabled` constants at the top of each file), so nothing has
to be added to a scene.

## Output

Topic `/simulation/ground_truth_occupancy_grid`, frame `velodyne_top_base_link`, values 0 = free and 100 = occupied.

Defaults match `pointspillar.py`:

| | Value |
|---|---|
| Crop | x −20.48 … 49.92 m, y −40 … 40 m |
| Cells | 0.16 m, 440 (x) × 500 (y) |
| Height band | z −0.9 … 0.0 m relative to the top LiDAR |
| Layout | `data[j * 440 + i]`, i = x index, j = y index, so `np.array(msg.data).reshape(500, 440)` is indexed `[y_idx, x_idx]` |
| Timing | One grid per top-LiDAR scan (`LidarSensor.onNewData`) |

The crop, cell size and band are inspector fields; keep them in sync with the PointPillars node.

## How it works

- **Frame**: origin at the top LiDAR (found as the `RglLidarPublisher` whose `frameId` is `velodyne_top_base_link`),
  yaw only. The height band is applied above the local ground using the LiDAR's mounting height, measured at
  start-up and rounded to 5 cm.
- **Static obstacles**: built once from all static mesh triangles (renderers not under a `Rigidbody`), clipped to
  the height band and rasterized on a worker thread. Ground heights come from a batched `RaycastCommand` onto the
  `Ground` layer. The result is cached in `Library/OccupancyGridCache` (`persistentDataPath` in a player build).
  It is rebuilt only when the scene geometry or the settings change.
- **Dynamic obstacles**: NPC vehicles and other colliders found by one `Physics.OverlapBox` per capture, plus
  pedestrians (skinned meshes without colliders) using their bounds.
- **Rasterization** is conservative: a cell is occupied if an obstacle touches any part of it, so thin walls are not
  lost between cell centres.
- **Timestamp**: the grid is stamped with the scene time RGL used for the scan (`SceneManager.LastSceneTimeSec` /
  `LastSceneTimeNanosec`, added by the patch).
- **Preview**: an on-screen preview in the Game view (`showPreview`).

## Measured so far

In the AutowareSimulation (Nishishinjuku) scene, with the static map cached:

- Capture cost about 4.5–5.3 ms per scan, at 60 fps.
- While driving, 99–100 % of cropped LiDAR points fell on GT-occupied cells.

## Known issues / not yet verified

- **Timestamp patch not yet verified at runtime.** Before the patch, the grid stamp was 23–47 ms after the point
  cloud stamp (the scene uses the `DOTNET_SIMULATION` time source, which advances during ray-tracing).
- **Agreement dropped to about 9 %** at one parked location in Nishishinjuku (about 5,700 cropped LiDAR points in
  cells the GT marks free). Cause not investigated. One candidate: on slopes the LiDAR's band moves with the sensor,
  while the GT band follows the ground.
- First build of the static map in a new scene, or after changing settings, takes time. Later runs load the cache.
