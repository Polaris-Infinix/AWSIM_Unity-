using System.Collections;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Threading;
using UnityEngine;
using UnityEngine.SceneManagement;
using ROS2;
using AWSIM;

/// <summary>
/// Ground-truth 2D occupancy grid that matches exactly what the PointPillars node
/// (~/autoware/src/flatlands/flatlands/pointspillar.py) receives from the top LiDAR:
///   frame  : velodyne_top_base_link (x forward, y left), origin at the top LiDAR
///   crop   : x in [xMin, xMax] = [-20.48, 49.92], y in [yMin, yMax] = [-40, 40]
///   cells  : 0.16 m -> 440 (x) x 500 (y), same cell edges as the pillar grid
///   height : z in [zMinSensor, zMaxSensor] = [-0.9, 0.0] relative to the LiDAR
/// Published as nav_msgs/OccupancyGrid: data[j * 440 + i], i = x index, j = y index, i.e.
/// np.array(msg.data).reshape(500, 440) has the same layout as pointcloud_to_bev_image()'s bev[y_idx, x_idx].
/// Captured on every top-LiDAR scan with the same timestamp.
///
/// The grid stays level (yaw only) and the height band is measured from the local ground using the
/// LiDAR's mounting height, so car pitch/roll and suspension bounce do not distort it.
///
/// How occupancy is computed (CPU only):
///   STATIC (built once, cached on disk): all static mesh triangles clipped to the height band above the
///     local ground, rasterized into a world map. Handles meshes without colliders (e.g. Nishishinjuku).
///   DYNAMIC (every capture): NPC vehicles and other colliders, plus pedestrians via their bounds.
/// A cell is occupied if an obstacle touches any part of it, so thin walls are not missed.
///
/// Usage: nothing to set up. Spawns itself on Play (AutoSpawn), finds the ego (AutowareVPPAdapter)
/// and its top LiDAR (RglLidarPublisher with frameId == lidarFrameId).
/// </summary>
public class OccupancyGridGT : MonoBehaviour
{
    const bool AutoSpawn = true;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void AutoCreate()
    {
        if (!AutoSpawn || FindObjectOfType<OccupancyGridGT>() != null) return;
        new GameObject("OccupancyGridGT (auto)").AddComponent<OccupancyGridGT>();
    }

    [Header("Ego / LiDAR")]
    [Tooltip("Ego vehicle root. Leave empty: the object with AutowareVPPAdapter is used.")]
    public Transform egoVehicle;
    [Tooltip("Frame of the LiDAR whose crop we match. Also used as the grid's frame_id.")]
    public string lidarFrameId = "velodyne_top_base_link";
    [Tooltip("Used only if the LiDAR cannot be found: its height above ground (m).")]
    public float fallbackLidarHeight = 2.0f;

    [Header("Crop - keep in sync with pointspillar.py")]
    public float xMin = -20.48f;   // x_behind
    public float xMax = 49.92f;    // x_front
    public float yMin = -40.0f;    // y_left (in the code; numerically the right side)
    public float yMax = 40.0f;     // y_right
    public float resolution = 0.16f;  // grid_size
    [Tooltip("z_min: relative to the LiDAR (negative = below it).")]
    public float zMinSensor = -0.9f;
    [Tooltip("z_max: relative to the LiDAR.")]
    public float zMaxSensor = 0.0f;

    [Header("Scene")]
    [Tooltip("Layers that define the ground surface (default: Ground).")]
    public LayerMask groundLayers = 1 << 7;
    [Tooltip("Obstacle layers. Default excludes UI, Ground, Visualization, Shadow_Canvas.")]
    public LayerMask obstacleLayers = ~((1 << 5) | (1 << 7) | (1 << 11) | (1 << 14));
    [Tooltip("Build the static map from mesh triangles (needed for scenes whose buildings have no colliders).")]
    public bool useStaticMeshes = true;
    public bool useCache = true;
    [Tooltip("Ground-height map cell size for the static build (m).")]
    public float groundMapCell = 2f;
    [Tooltip("MeshColliders with a footprint up to this many m² use their oriented bounding box; larger ones are sampled per cell.")]
    public float meshBoxMaxArea = 60f;
    [Tooltip("Include pedestrians (skinned meshes without colliders) via their bounds.")]
    public bool includePedestrians = true;

    [Header("Publishing")]
    public string topicName = "/simulation/ground_truth_occupancy_grid";
    [Tooltip("Capture on every LiDAR scan with the same timestamp. If false (or no LiDAR), uses publishHz.")]
    public bool syncToLidar = true;
    public float publishHz = 10f;

    [Header("On-screen preview (Game view)")]
    public bool showPreview = true;
    public int previewHeight = 300;

    // ---------------- grid ----------------
    int nx, ny;                      // cells along x (forward) and y (left)
    sbyte[] cells;
    float minHeight, maxHeight;      // band above local ground, derived from the LiDAR height
    bool bandReady;
    Collider[] overlap = new Collider[2048];
    readonly RaycastHit[] hits = new RaycastHit[8];
    HashSet<Collider> egoColliders = new HashSet<Collider>();
    Transform egoRoot, lidar;
    RGLUnityPlugin.LidarSensor lidarSensor;
    float smoothedGroundY; bool haveGround;
    Vector3 O, F, L; float yawDeg, lo, hi;      // current capture frame
    readonly Raster egoRaster = new Raster();

    readonly List<SkinnedMeshRenderer> pedestrians = new List<SkinnedMeshRenderer>();
    float nextPedestrianScan;

    IPublisher<nav_msgs.msg.OccupancyGrid> publisher;
    nav_msgs.msg.OccupancyGrid msg;
    float nextPublishTime;
    Texture2D preview; Color32[] previewPx;
    readonly Vector3[] corners = new Vector3[8];
    readonly List<Vector2> pts = new List<Vector2>(32);

    // ---------------- static world map ----------------
    volatile bool staticReady;
    volatile bool cancelBuild;
    float captureMsAvg;   // smoothed cost of one Capture() on the main thread
    sbyte[] sMap; int sW, sH; float sMinX, sMinZ;
    float[] gMap; int gW, gH; float gMinX, gMinZ;
    string staticStatus = "static map: waiting for LiDAR";
    int sTrisTotal, sTrisDone;

    // =====================================================================================
    // Setup
    // =====================================================================================

    bool TryFindEgo()
    {
        if (egoVehicle == null)
        {
            var adapter = FindObjectOfType<AWSIM.Scripts.Vehicles.VPP_Integration.AutowareVPPAdapter>();
            if (adapter != null) egoVehicle = adapter.transform;
        }
        if (egoVehicle == null) return false;
        if (egoRoot != egoVehicle)
        {
            egoRoot = egoVehicle;
            egoColliders = new HashSet<Collider>(egoVehicle.GetComponentsInChildren<Collider>(true));
            FindLidar();
            Debug.Log($"[OccupancyGridGT] Using ego '{egoVehicle.name}' ({egoColliders.Count} colliders ignored), " +
                      $"LiDAR '{(lidar != null ? lidar.name : "NOT FOUND, using ego")}'.");
        }
        return true;
    }

    void FindLidar()
    {
        lidar = null; lidarSensor = null;
        foreach (var pub in egoVehicle.GetComponentsInChildren<RglLidarPublisher>(true))
            if (pub.frameId == lidarFrameId) { lidar = pub.transform; break; }
        if (lidar == null)
        {
            // Fallback: the highest LiDAR on the car.
            foreach (var s in egoVehicle.GetComponentsInChildren<RGLUnityPlugin.LidarSensor>(true))
                if (lidar == null || s.transform.position.y > lidar.position.y) lidar = s.transform;
        }
        if (lidar != null)
        {
            lidarSensor = lidar.GetComponent<RGLUnityPlugin.LidarSensor>();
            if (syncToLidar && lidarSensor != null) lidarSensor.onNewData += OnLidarScan;
        }
    }

    Transform Anchor => lidar != null ? lidar : egoVehicle;

    void Start()
    {
        nx = Mathf.RoundToInt((xMax - xMin) / resolution);
        ny = Mathf.RoundToInt((yMax - yMin) / resolution);
        cells = new sbyte[nx * ny];

        msg = new nav_msgs.msg.OccupancyGrid();
        msg.Header.Frame_id = lidarFrameId;
        msg.Info.Resolution = resolution;
        msg.Info.Width = (uint)nx;    // i along +x (forward)
        msg.Info.Height = (uint)ny;   // j along +y (left)
        msg.Info.Origin.Position.X = xMin;
        msg.Info.Origin.Position.Y = yMin;
        msg.Info.Origin.Orientation.W = 1.0;

        var qos = new QoSSettings
        {
            ReliabilityPolicy = ReliabilityPolicy.QOS_POLICY_RELIABILITY_RELIABLE,
            DurabilityPolicy = DurabilityPolicy.QOS_POLICY_DURABILITY_VOLATILE,
            HistoryPolicy = HistoryPolicy.QOS_POLICY_HISTORY_KEEP_LAST,
            Depth = 1,
        };
        publisher = SimulatorROS2Node.CreatePublisher<nav_msgs.msg.OccupancyGrid>(topicName, qos.GetQoSProfile());

        preview = new Texture2D(ny, nx, TextureFormat.RGBA32, false) { filterMode = FilterMode.Point };
        previewPx = new Color32[nx * ny];

        StartCoroutine(Init());
    }

    IEnumerator Init()
    {
        // Wait for the ego to spawn and settle, then measure the LiDAR height to derive the band.
        while (!TryFindEgo()) yield return null;
        for (int k = 0; k < 10; k++) yield return new WaitForFixedUpdate();

        float lidarHeight = fallbackLidarHeight;
        if (lidar != null)
        {
            float g = GroundHeightUnder(lidar.position);
            lidarHeight = lidar.position.y - g;
        }
        // Quantize to 5 cm so suspension-settling differences between runs reuse the same static-map cache
        // (a cache miss means rebuilding the whole static map). 2.5 cm max error << 16 cm cells.
        lidarHeight = Mathf.Round(lidarHeight / 0.05f) * 0.05f;
        minHeight = lidarHeight + zMinSensor;
        maxHeight = lidarHeight + zMaxSensor;
        bandReady = true;
        Debug.Log($"[OccupancyGridGT] LiDAR height {lidarHeight:0.00} m -> band {minHeight:0.00}..{maxHeight:0.00} m above ground; " +
                  $"crop x[{xMin},{xMax}] y[{yMin},{yMax}] @ {resolution} m = {nx}x{ny}; " +
                  (syncToLidar && lidarSensor != null ? "synced to LiDAR scans." : $"{publishHz} Hz timer."));

        if (useStaticMeshes) StartCoroutine(BuildStaticMap());
        else staticStatus = "static map: off";
    }

    void OnLidarScan()
    {
        if (!bandReady || !isActiveAndEnabled) return;
        if (!SimulatorROS2Node.Ok()) { Capture(null); return; }
        // Use exactly the scene time RGL stamped this scan with (set before ray-tracing), not "now":
        // with the DOTNET_SIMULATION time source the clock advances during ray-tracing (~25-45 ms measured).
        var stamp = new builtin_interfaces.msg.Time
        {
            Sec = RGLUnityPlugin.SceneManager.LastSceneTimeSec,
            Nanosec = RGLUnityPlugin.SceneManager.LastSceneTimeNanosec,
        };
        Capture(stamp);
    }

    void LateUpdate()
    {
        if (!bandReady) return;
        if (syncToLidar && lidarSensor != null) return;   // driven by OnLidarScan
        if (publishHz <= 0f || Time.time < nextPublishTime) return;
        nextPublishTime = Time.time + 1f / publishHz;
        Capture(SimulatorROS2Node.Ok() ? SimulatorROS2Node.GetCurrentRosTime() : null);
    }

    // =====================================================================================
    // Capture
    // =====================================================================================

    /// <summary>Compute and publish one grid with the given stamp.</summary>
    public void Capture(builtin_interfaces.msg.Time stamp)
    {
        if (cells == null || !bandReady || !TryFindEgo()) return;
        var t0 = System.Diagnostics.Stopwatch.GetTimestamp();
        var a = Anchor;

        // Level frame at the LiDAR: yaw only, origin on the local ground under the LiDAR.
        Vector3 fwd = Vector3.ProjectOnPlane(a.forward, Vector3.up);
        if (fwd.sqrMagnitude < 1e-6f) fwd = Vector3.ProjectOnPlane(a.up, Vector3.up);
        F = fwd.normalized;
        L = Vector3.Cross(F, Vector3.up);          // Unity is left-handed: forward x up = left
        yawDeg = Quaternion.LookRotation(F, Vector3.up).eulerAngles.y;
        O = a.position;
        O.y = GroundHeightUnder(a.position);
        lo = O.y + minHeight; hi = O.y + maxHeight;

        System.Array.Clear(cells, 0, cells.Length);
        egoRaster.Set(cells, nx, ny);

        if (staticReady) SampleStaticMap();
        RasterizeDynamicColliders();
        if (includePedestrians) RasterizePedestrians();

        if (stamp != null && publisher != null)
        {
            msg.Header.Stamp = stamp;
            msg.Info.Map_load_time = stamp;
            msg.Data = cells;
            publisher.Publish(msg);
        }
        if (showPreview) UpdatePreview();

        float ms = (System.Diagnostics.Stopwatch.GetTimestamp() - t0) * 1000f / System.Diagnostics.Stopwatch.Frequency;
        captureMsAvg = captureMsAvg == 0f ? ms : Mathf.Lerp(captureMsAvg, ms, 0.1f);
        if (++captureCount % 100 == 0)
            Debug.Log($"[OccupancyGridGT] perf: capture {captureMsAvg:0.00} ms avg, frame {Time.smoothDeltaTime * 1000f:0.0} ms ({1f / Mathf.Max(1e-4f, Time.smoothDeltaTime):0} fps), {staticStatus}");
    }
    int captureCount;

    // Cell (i, j) center in world space.
    Vector3 CellCenterWorld(int i, int j) =>
        O + F * (xMin + (i + 0.5f) * resolution) + L * (yMin + (j + 0.5f) * resolution);

    // World -> continuous grid coordinates in cells.
    Vector2 ToGrid(Vector3 w)
    {
        Vector3 d = w - O;
        return new Vector2((Vector3.Dot(d, F) - xMin) / resolution, (Vector3.Dot(d, L) - yMin) / resolution);
    }

    void SampleStaticMap()
    {
        float inv = 1f / resolution;
        Vector3 di = F * resolution, dj = L * resolution;
        Vector3 rowStart = CellCenterWorld(0, 0);
        for (int j = 0; j < ny; j++, rowStart += dj)
        {
            Vector3 p = rowStart;
            int row = j * nx;
            for (int i = 0; i < nx; i++, p += di)
            {
                int sx = (int)((p.x - sMinX) * inv), sz = (int)((p.z - sMinZ) * inv);
                if ((uint)sx >= (uint)sW || (uint)sz >= (uint)sH) continue;
                if (sMap[sz * sW + sx] != 0) cells[row + i] = 100;
            }
        }
    }

    // =====================================================================================
    // Static map: building
    // =====================================================================================

    struct MeshJob { public Vector3[] v; public int[] t; public Matrix4x4 m; }

    IEnumerator BuildStaticMap()
    {
        staticStatus = "static map: collecting meshes";
        var renderers = new List<MeshRenderer>();
        var filters = new List<MeshFilter>();
        Bounds world = new Bounds(); bool any = false;
        long vertSum = 0;
        foreach (var r in FindObjectsOfType<MeshRenderer>())
        {
            if ((obstacleLayers.value & (1 << r.gameObject.layer)) == 0) continue;
            if (r.GetComponentInParent<Rigidbody>() != null) continue;    // NPCs, ego: dynamic
            var mf = r.GetComponent<MeshFilter>();
            if (mf == null || mf.sharedMesh == null) continue;
            renderers.Add(r); filters.Add(mf);
            vertSum += mf.sharedMesh.vertexCount;
            if (!any) { world = r.bounds; any = true; } else world.Encapsulate(r.bounds);
        }
        if (!any) { staticStatus = "static map: no static meshes"; yield break; }

        sMinX = Mathf.Floor(world.min.x) - 1; sMinZ = Mathf.Floor(world.min.z) - 1;
        sW = Mathf.CeilToInt((world.max.x + 1 - sMinX) / resolution);
        sH = Mathf.CeilToInt((world.max.z + 1 - sMinZ) / resolution);
        long sCells = (long)sW * sH;
        if (sCells > 400_000_000L)
        {
            staticStatus = $"static map: area too large ({sW}x{sH}); disabled";
            Debug.LogError("[OccupancyGridGT] " + staticStatus);
            yield break;
        }

        string key = $"{SceneManager.GetActiveScene().name}|{resolution}|{minHeight:0.00}|{maxHeight:0.00}|{groundMapCell}|{groundLayers.value}|{obstacleLayers.value}|{renderers.Count}|{vertSum}|{sMinX}|{sMinZ}|{sW}|{sH}|v2";
        // Persistent cache: <project>/Library/OccupancyGridCache in the Editor (survives reboots, git-ignored),
        // persistentDataPath in a player build.
        string cacheDir = Application.isEditor
            ? Path.Combine(Path.GetDirectoryName(Application.dataPath), "Library", "OccupancyGridCache")
            : Path.Combine(Application.persistentDataPath, "OccupancyGridCache");
        try { Directory.CreateDirectory(cacheDir); } catch (System.Exception) { cacheDir = Application.temporaryCachePath; }
        string cachePath = Path.Combine(cacheDir, "occgrid_" + Hash128.Compute(key).ToString() + ".bin.gz");

        if (useCache && File.Exists(cachePath))
        {
            staticStatus = "static map: loading cache";
            yield return null;
            try
            {
                using (var fs = File.OpenRead(cachePath))
                using (var gz = new GZipStream(fs, CompressionMode.Decompress))
                {
                    var buf = new byte[sCells];
                    int read = 0, r;
                    while (read < buf.Length && (r = gz.Read(buf, read, buf.Length - read)) > 0) read += r;
                    if (read == buf.Length)
                    {
                        sMap = (sbyte[])(System.Array)buf;
                        staticReady = true;
                        staticStatus = "static map: ready (cached)";
                        Debug.Log($"[OccupancyGridGT] Static map loaded from cache {cachePath}");
                        yield break;
                    }
                }
            }
            catch (System.Exception e) { Debug.LogWarning("[OccupancyGridGT] Cache read failed: " + e.Message); }
        }

        // Ground height map (coarse), by raycasting down onto the ground layers.
        staticStatus = "static map: ground heights";
        gMinX = sMinX; gMinZ = sMinZ;
        gW = Mathf.CeilToInt(sW * resolution / groundMapCell) + 1;
        gH = Mathf.CeilToInt(sH * resolution / groundMapCell) + 1;
        gMap = new float[gW * gH];
        var known = new bool[gW * gH];
        float top = world.max.y + 10f, dist = world.size.y + 50f;
        var buildTimer = System.Diagnostics.Stopwatch.StartNew();
        var sw = System.Diagnostics.Stopwatch.StartNew();

        // All rays in one multithreaded batch (Unity job system), so the main thread is not blocked.
        // Previously these were cast on the main thread with an 8 ms/frame budget, which took minutes at low FPS.
        int rayCount = gW * gH;
        var cmds = new Unity.Collections.NativeArray<RaycastCommand>(rayCount, Unity.Collections.Allocator.Persistent);
        var res = new Unity.Collections.NativeArray<RaycastHit>(rayCount, Unity.Collections.Allocator.Persistent);
        var qp = new QueryParameters(groundLayers, false, QueryTriggerInteraction.Ignore, false);
        for (int z = 0; z < gH; z++)
        for (int x = 0; x < gW; x++)
            cmds[z * gW + x] = new RaycastCommand(
                new Vector3(gMinX + (x + 0.5f) * groundMapCell, top, gMinZ + (z + 0.5f) * groundMapCell), Vector3.down, qp, dist);
        var handle = RaycastCommand.ScheduleBatch(cmds, res, 256, 1, default);
        while (!handle.IsCompleted) { if (cancelBuild) break; yield return null; }
        handle.Complete();
        for (int k = 0; k < rayCount; k++)
            if (res[k].colliderInstanceID != 0) { gMap[k] = res[k].point.y; known[k] = true; }
        cmds.Dispose(); res.Dispose();
        if (cancelBuild) yield break;
        FillUnknownGround(known, world.min.y);
        double groundSec = buildTimer.Elapsed.TotalSeconds;

        // Rasterize triangles on a worker thread; the main thread only copies mesh data.
        sMap = new sbyte[sCells];
        var queue = new ConcurrentQueue<MeshJob>();
        bool producerDone = false;
        sTrisTotal = 0; sTrisDone = 0;
        float bandLo = minHeight, bandHi = maxHeight;
        var worker = new Thread(() =>
        {
            var raster = new Raster(); raster.Set(sMap, sW, sH);
            var poly = new List<Vector3>(8); var tmp = new List<Vector3>(8); var p2 = new List<Vector2>(8);
            while (!cancelBuild)
            {
                if (queue.TryDequeue(out var job)) ProcessMesh(job, raster, poly, tmp, p2, bandLo, bandHi);
                else if (Volatile.Read(ref producerDone)) break;
                else Thread.Sleep(2);
            }
        }) { IsBackground = true, Name = "OccupancyGridGT static build", Priority = System.Threading.ThreadPriority.BelowNormal };
        worker.Start();

        var meshCache = new Dictionary<Mesh, (Vector3[], int[])>();
        int skippedUnreadable = 0;
        sw.Restart();
        for (int k = 0; k < renderers.Count; k++)
        {
            if (renderers[k] == null || filters[k] == null) continue;
            var mesh = filters[k].sharedMesh;
            if (!mesh.isReadable) { skippedUnreadable++; continue; }
            if (!meshCache.TryGetValue(mesh, out var data))
            {
                data = (mesh.vertices, mesh.triangles);
                if (mesh.vertexCount < 5000) meshCache[mesh] = data;   // reuse small shared meshes
            }
            Interlocked.Add(ref sTrisTotal, data.Item2.Length / 3);
            queue.Enqueue(new MeshJob { v = data.Item1, t = data.Item2, m = renderers[k].localToWorldMatrix });

            staticStatus = $"static map: building {Progress()}";
            while (queue.Count > 4) { yield return null; staticStatus = $"static map: building {Progress()}"; }
            if (sw.ElapsedMilliseconds > 8) { yield return null; sw.Restart(); }
        }
        Volatile.Write(ref producerDone, true);
        while (worker.IsAlive) { staticStatus = $"static map: building {Progress()}"; yield return null; }

        if (skippedUnreadable > 0)
            Debug.LogWarning($"[OccupancyGridGT] {skippedUnreadable} meshes are not Read/Write enabled and were skipped. Enable Read/Write in their model import settings.");

        if (cancelBuild) yield break;
        staticReady = true;
        staticStatus = "static map: ready";
        Debug.Log($"[OccupancyGridGT] Static map built in {buildTimer.Elapsed.TotalSeconds:0.0} s (ground rays {groundSec:0.0} s, {rayCount} rays): {renderers.Count} meshes, {sTrisTotal} triangles, {sW}x{sH} cells. Cached for next runs.");

        if (useCache)
        {
            var path = cachePath; var data = sMap;
            new Thread(() =>
            {
                try
                {
                    using (var fs = File.Create(path))
                    using (var gz = new GZipStream(fs, System.IO.Compression.CompressionLevel.Fastest))
                        gz.Write((byte[])(System.Array)data, 0, data.Length);
                }
                catch (System.Exception) { }
            }) { IsBackground = true }.Start();
        }
    }

    string Progress() => sTrisTotal > 0 ? $"{100L * Volatile.Read(ref sTrisDone) / Mathf.Max(1, sTrisTotal)}%" : "";

    void FillUnknownGround(bool[] known, float fallback)
    {
        var q = new Queue<int>();
        for (int k = 0; k < known.Length; k++) if (known[k]) q.Enqueue(k);
        if (q.Count == 0) { for (int k = 0; k < gMap.Length; k++) gMap[k] = fallback; return; }
        while (q.Count > 0)
        {
            int k = q.Dequeue(); int x = k % gW, z = k / gW;
            for (int d = 0; d < 4; d++)
            {
                int nx2 = x + (d == 0 ? 1 : d == 1 ? -1 : 0), nz = z + (d == 2 ? 1 : d == 3 ? -1 : 0);
                if (nx2 < 0 || nz < 0 || nx2 >= gW || nz >= gH) continue;
                int nk = nz * gW + nx2;
                if (known[nk]) continue;
                known[nk] = true; gMap[nk] = gMap[k]; q.Enqueue(nk);
            }
        }
    }

    float GroundAt(float x, float z)
    {
        int gx = Mathf.Clamp((int)((x - gMinX) / groundMapCell), 0, gW - 1);
        int gz = Mathf.Clamp((int)((z - gMinZ) / groundMapCell), 0, gH - 1);
        return gMap[gz * gW + gx];
    }

    // Worker thread: clip each triangle to the local height band, project, rasterize.
    void ProcessMesh(MeshJob job, Raster raster, List<Vector3> poly, List<Vector3> tmp, List<Vector2> p2, float bandLo, float bandHi)
    {
        var v = job.v; var t = job.t; var m = job.m;
        var w = new Vector3[v.Length];
        for (int k = 0; k < v.Length; k++) w[k] = m.MultiplyPoint3x4(v[k]);
        float inv = 1f / resolution;
        int done = 0;
        for (int k = 0; k + 2 < t.Length; k += 3)
        {
            Vector3 a = w[t[k]], b = w[t[k + 1]], c = w[t[k + 2]];
            float g = GroundAt((a.x + b.x + c.x) / 3f, (a.z + b.z + c.z) / 3f);
            float l = g + bandLo, h = g + bandHi;
            float ymin = Mathf.Min(a.y, Mathf.Min(b.y, c.y)), ymax = Mathf.Max(a.y, Mathf.Max(b.y, c.y));
            if (++done == 4096) { Interlocked.Add(ref sTrisDone, done); done = 0; }
            if (ymax < l || ymin > h) continue;

            poly.Clear(); poly.Add(a); poly.Add(b); poly.Add(c);
            if (ymin < l) { ClipY(poly, tmp, l, true); Swap(ref poly, ref tmp); }
            if (ymax > h) { ClipY(poly, tmp, h, false); Swap(ref poly, ref tmp); }
            if (poly.Count == 0) continue;

            p2.Clear();
            foreach (var q in poly) p2.Add(new Vector2((q.x - sMinX) * inv, (q.z - sMinZ) * inv));
            raster.FillConvex(p2);
        }
        Interlocked.Add(ref sTrisDone, done);
    }

    static void Swap(ref List<Vector3> a, ref List<Vector3> b) { var x = a; a = b; b = x; }

    static void ClipY(List<Vector3> src, List<Vector3> dst, float plane, bool keepAbove)
    {
        dst.Clear();
        int cnt = src.Count;
        for (int k = 0; k < cnt; k++)
        {
            Vector3 p = src[k], q = src[(k + 1) % cnt];
            bool pin = keepAbove ? p.y >= plane : p.y <= plane;
            bool qin = keepAbove ? q.y >= plane : q.y <= plane;
            if (pin) dst.Add(p);
            if (pin != qin) dst.Add(Vector3.LerpUnclamped(p, q, (plane - p.y) / (q.y - p.y)));
        }
    }

    // =====================================================================================
    // Dynamic objects
    // =====================================================================================

    void RasterizeDynamicColliders()
    {
        // Box over the crop. Its local axes: x = right (-L), y = up, z = forward (F).
        Vector3 c = O + F * (0.5f * (xMin + xMax)) + L * (0.5f * (yMin + yMax)) + Vector3.up * (0.5f * (minHeight + maxHeight));
        Vector3 he = new Vector3(0.5f * (yMax - yMin), 0.5f * (maxHeight - minHeight), 0.5f * (xMax - xMin));
        int count;
        while (true)
        {
            count = Physics.OverlapBoxNonAlloc(c, he, overlap, Quaternion.Euler(0, yawDeg, 0), obstacleLayers, QueryTriggerInteraction.Ignore);
            if (count < overlap.Length) break;
            overlap = new Collider[overlap.Length * 2];
        }
        for (int k = 0; k < count; k++)
        {
            var col = overlap[k];
            if (col == null || egoColliders.Contains(col)) continue;
            if (staticReady && col.attachedRigidbody == null && col is MeshCollider) continue;   // already in static map
            RasterizeCollider(col);
        }
    }

    void RasterizeCollider(Collider col)
    {
        switch (col)
        {
            case BoxCollider box:
                OrientedBoxCorners(box.transform, box.center, box.size);
                RasterizeClippedBox();
                return;

            case SphereCollider sph:
            {
                Vector3 s = sph.transform.lossyScale;
                float r = sph.radius * Mathf.Max(Mathf.Abs(s.x), Mathf.Abs(s.y), Mathf.Abs(s.z));
                Vector3 p = sph.transform.TransformPoint(sph.center);
                float dy = p.y > hi ? p.y - hi : (p.y < lo ? lo - p.y : 0f);
                if (dy >= r) return;
                egoRaster.FillDisc(ToGrid(p), Mathf.Sqrt(r * r - dy * dy) / resolution);
                return;
            }

            case CapsuleCollider cap:
            {
                float d = cap.radius * 2f; Vector3 size;
                switch (cap.direction)
                {
                    case 0: size = new Vector3(Mathf.Max(cap.height, d), d, d); break;
                    case 1: size = new Vector3(d, Mathf.Max(cap.height, d), d); break;
                    default: size = new Vector3(d, d, Mathf.Max(cap.height, d)); break;
                }
                OrientedBoxCorners(cap.transform, cap.center, size);
                RasterizeClippedBox();
                return;
            }

            case MeshCollider mc when mc.sharedMesh != null:
            {
                var b = col.bounds;
                if (b.size.x * b.size.z <= meshBoxMaxArea)
                {
                    OrientedBoxCorners(mc.transform, mc.sharedMesh.bounds.center, mc.sharedMesh.bounds.size);
                    RasterizeClippedBox();
                }
                else SampleCells(col);
                return;
            }

            default:
                SampleCells(col);
                return;
        }
    }

    void RasterizePedestrians()
    {
        if (Time.time >= nextPedestrianScan)
        {
            nextPedestrianScan = Time.time + 2f;
            pedestrians.Clear();
            foreach (var r in FindObjectsOfType<SkinnedMeshRenderer>())
            {
                if ((obstacleLayers.value & (1 << r.gameObject.layer)) == 0) continue;
                if (egoRoot != null && r.transform.IsChildOf(egoRoot)) continue;
                if (r.GetComponentInParent<Collider>() != null) continue;
                pedestrians.Add(r);
            }
        }
        Vector3 center = O + F * (0.5f * (xMin + xMax)) + L * (0.5f * (yMin + yMax));
        float reach = 0.5f * Mathf.Sqrt((xMax - xMin) * (xMax - xMin) + (yMax - yMin) * (yMax - yMin)) + 2f;
        foreach (var r in pedestrians)
        {
            if (r == null || !r.enabled || !r.gameObject.activeInHierarchy) continue;
            var b = r.bounds;
            Vector3 d = b.center - center; d.y = 0;
            if (d.sqrMagnitude > reach * reach) continue;
            if (b.max.y < lo || b.min.y > hi) continue;
            int k = 0;
            for (int x = 0; x <= 1; x++) for (int y = 0; y <= 1; y++) for (int z = 0; z <= 1; z++)
                corners[k++] = new Vector3(x == 0 ? b.min.x : b.max.x, y == 0 ? b.min.y : b.max.y, z == 0 ? b.min.z : b.max.z);
            RasterizeClippedBox();
        }
    }

    void SampleCells(Collider col)
    {
        var b = col.bounds;
        float minX = float.MaxValue, maxX = float.MinValue, minY = float.MaxValue, maxY = float.MinValue;
        for (int x = 0; x <= 1; x++) for (int z = 0; z <= 1; z++)
        {
            var g = ToGrid(new Vector3(x == 0 ? b.min.x : b.max.x, O.y, z == 0 ? b.min.z : b.max.z));
            minX = Mathf.Min(minX, g.x); maxX = Mathf.Max(maxX, g.x); minY = Mathf.Min(minY, g.y); maxY = Mathf.Max(maxY, g.y);
        }
        int i0 = Mathf.Max(0, (int)Mathf.Floor(minX)), i1 = Mathf.Min(nx - 1, (int)Mathf.Floor(maxX));
        int j0 = Mathf.Max(0, (int)Mathf.Floor(minY)), j1 = Mathf.Min(ny - 1, (int)Mathf.Floor(maxY));
        if (i0 > i1 || j0 > j1) return;
        var rot = Quaternion.Euler(0, yawDeg, 0);
        var cellHe = new Vector3(resolution * 0.5f, 0.5f * (hi - lo), resolution * 0.5f);
        int mask = 1 << col.gameObject.layer;
        float midY = 0.5f * (lo + hi);
        bool verify = EgoSharesLayer(col.gameObject.layer);
        for (int j = j0; j <= j1; j++)
        for (int i = i0; i <= i1; i++)
        {
            int idx = j * nx + i;
            if (cells[idx] != 0) continue;
            Vector3 w = CellCenterWorld(i, j); w.y = midY;
            if (!Physics.CheckBox(w, cellHe, rot, mask, QueryTriggerInteraction.Ignore)) continue;
            if (!verify || Physics.ComputePenetration(Probe(), w, rot, col, col.transform.position, col.transform.rotation, out _, out _))
                cells[idx] = 100;
        }
    }

    bool EgoSharesLayer(int layer)
    {
        foreach (var ec in egoColliders) if (ec != null && ec.gameObject.layer == layer) return true;
        return false;
    }

    BoxCollider probe;
    BoxCollider Probe()
    {
        if (probe != null) return probe;
        var go = new GameObject("OccupancyGridGT_Probe") { hideFlags = HideFlags.HideAndDontSave, layer = 2 };
        go.transform.SetParent(transform, false);
        probe = go.AddComponent<BoxCollider>();
        probe.isTrigger = true;
        probe.size = new Vector3(resolution, Mathf.Max(0.01f, maxHeight - minHeight), resolution);
        return probe;
    }

    void OrientedBoxCorners(Transform t, Vector3 center, Vector3 size)
    {
        Vector3 h = size * 0.5f; int k = 0;
        for (int x = -1; x <= 1; x += 2) for (int y = -1; y <= 1; y += 2) for (int z = -1; z <= 1; z += 2)
            corners[k++] = t.TransformPoint(center + new Vector3(x * h.x, y * h.y, z * h.z));
    }

    static readonly int[] Edges = { 0,1, 2,3, 4,5, 6,7, 0,2, 1,3, 4,6, 5,7, 0,4, 1,5, 2,6, 3,7 };

    void RasterizeClippedBox()
    {
        pts.Clear();
        for (int k = 0; k < 8; k++) if (corners[k].y >= lo && corners[k].y <= hi) pts.Add(ToGrid(corners[k]));
        for (int e = 0; e < Edges.Length; e += 2)
        {
            Vector3 a = corners[Edges[e]], b = corners[Edges[e + 1]];
            Crossing(a, b, lo); Crossing(a, b, hi);
        }
        if (pts.Count > 0) egoRaster.FillConvex(pts);
    }

    void Crossing(Vector3 a, Vector3 b, float y)
    {
        if ((a.y - y) * (b.y - y) >= 0f || a.y == b.y) return;
        pts.Add(ToGrid(Vector3.LerpUnclamped(a, b, (y - a.y) / (b.y - a.y))));
    }

    float GroundHeightUnder(Vector3 p)
    {
        int count = Physics.RaycastNonAlloc(p + Vector3.up * 5f, Vector3.down, hits, 50f, groundLayers, QueryTriggerInteraction.Ignore);
        float best = float.NegativeInfinity;
        for (int k = 0; k < count; k++)
        {
            if (egoColliders.Contains(hits[k].collider)) continue;
            if (hits[k].point.y > best && hits[k].point.y <= p.y + 1f) best = hits[k].point.y;
        }
        if (!float.IsNegativeInfinity(best)) { smoothedGroundY = best; haveGround = true; return best; }
        smoothedGroundY = haveGround ? Mathf.Lerp(smoothedGroundY, p.y - fallbackLidarHeight, 0.05f) : p.y - fallbackLidarHeight;
        haveGround = true;
        return smoothedGroundY;
    }

    // =====================================================================================
    // Preview: forward = up, left = left. Texture is ny wide, nx tall.
    // =====================================================================================

    void UpdatePreview()
    {
        var occ = new Color32(255, 255, 255, 255); var free = new Color32(0, 0, 0, 255);
        for (int j = 0; j < ny; j++)
        {
            int u = ny - 1 - j;
            for (int i = 0; i < nx; i++) previewPx[i * ny + u] = cells[j * nx + i] != 0 ? occ : free;
        }
        preview.SetPixels32(previewPx);
        preview.Apply(false);
    }

    void OnGUI()
    {
        if (!showPreview || preview == null) return;
        float h = previewHeight, w = h * ny / (float)nx;
        var r = new Rect(Screen.width - w - 10, 10, w, h);
        GUI.DrawTexture(r, preview, ScaleMode.StretchToFill, false);
        // LiDAR position marker.
        float u = ny - 1 - (-yMin / resolution), v = -xMin / resolution;
        float px = r.x + (u + 0.5f) * w / ny, py = r.y + (nx - v - 0.5f) * h / nx;
        GUI.color = Color.red;
        GUI.DrawTexture(new Rect(px - 3, py - 3, 6, 6), Texture2D.whiteTexture);
        GUI.color = Color.white;
        GUI.Label(new Rect(r.x, r.yMax + 2, w, 40),
            $"GT occupancy {nx}x{ny} @ {resolution}m, band {minHeight:0.00}-{maxHeight:0.00}m (fwd = up)\n{staticStatus} | capture {captureMsAvg:0.0} ms");
    }

    void OnDestroy()
    {
        cancelBuild = true;   // stop the build thread when Play stops
        if (lidarSensor != null) lidarSensor.onNewData -= OnLidarScan;
        if (preview != null) Destroy(preview);
        if (probe != null) Destroy(probe.gameObject);
    }

    // =====================================================================================
    // Conservative convex rasterizer (one instance per thread)
    // =====================================================================================

    class Raster
    {
        sbyte[] g; int w, h;
        readonly List<Vector2> hull = new List<Vector2>(16);
        readonly List<Vector2> sorted = new List<Vector2>(16);

        public void Set(sbyte[] grid, int width, int height) { g = grid; w = width; h = height; }

        /// Marks every cell whose square touches the convex hull of pts (point, segment or polygon).
        public void FillConvex(List<Vector2> pts)
        {
            ConvexHull(pts, hull);
            int m = hull.Count;
            if (m == 0) return;
            float minX = float.MaxValue, maxX = float.MinValue, minY = float.MaxValue, maxY = float.MinValue;
            for (int k = 0; k < m; k++)
            {
                var v = hull[k];
                if (v.x < minX) minX = v.x; if (v.x > maxX) maxX = v.x;
                if (v.y < minY) minY = v.y; if (v.y > maxY) maxY = v.y;
            }
            int i0 = Mathf.Max(0, (int)Mathf.Floor(minX)), i1 = Mathf.Min(w - 1, (int)Mathf.Floor(maxX));
            int j0 = Mathf.Max(0, (int)Mathf.Floor(minY)), j1 = Mathf.Min(h - 1, (int)Mathf.Floor(maxY));
            if (i0 > i1 || j0 > j1) return;
            if (m == 1 || (i0 == i1 && j0 == j1)) { for (int j = j0; j <= j1; j++) for (int i = i0; i <= i1; i++) g[j * w + i] = 100; return; }

            for (int j = j0; j <= j1; j++)
            {
                int row = j * w;
                for (int i = i0; i <= i1; i++)
                {
                    if (g[row + i] != 0) continue;
                    if (m == 2 ? TouchesSegment(hull[0], hull[1], i, j) : TouchesPolygon(i, j, m)) g[row + i] = 100;
                }
            }
        }

        bool TouchesPolygon(int i, int j, int m)
        {
            for (int e = 0; e < m; e++)
            {
                Vector2 a = hull[e], b = hull[(e + 1) % m];
                float nx = b.y - a.y, ny = a.x - b.x;                     // outward normal of a CCW edge
                float cx = nx >= 0 ? i : i + 1, cy = ny >= 0 ? j : j + 1;  // cell corner minimizing n·p
                if ((cx - a.x) * nx + (cy - a.y) * ny > 0f) return false;
            }
            return true;
        }

        static bool TouchesSegment(Vector2 a, Vector2 b, int i, int j)
        {
            float nx = b.y - a.y, ny = a.x - b.x;
            float d0 = (i - a.x) * nx + (j - a.y) * ny, d1 = (i + 1 - a.x) * nx + (j - a.y) * ny;
            float d2 = (i - a.x) * nx + (j + 1 - a.y) * ny, d3 = (i + 1 - a.x) * nx + (j + 1 - a.y) * ny;
            float mn = Mathf.Min(Mathf.Min(d0, d1), Mathf.Min(d2, d3)), mx = Mathf.Max(Mathf.Max(d0, d1), Mathf.Max(d2, d3));
            return mn <= 0f && mx >= 0f;
        }

        public void FillDisc(Vector2 c, float rc)
        {
            int i0 = Mathf.Max(0, (int)Mathf.Floor(c.x - rc)), i1 = Mathf.Min(w - 1, (int)Mathf.Floor(c.x + rc));
            int j0 = Mathf.Max(0, (int)Mathf.Floor(c.y - rc)), j1 = Mathf.Min(h - 1, (int)Mathf.Floor(c.y + rc));
            for (int j = j0; j <= j1; j++)
            for (int i = i0; i <= i1; i++)
            {
                float dx = Mathf.Max(i - c.x, 0f, c.x - (i + 1)), dy = Mathf.Max(j - c.y, 0f, c.y - (j + 1));
                if (dx * dx + dy * dy <= rc * rc) g[j * w + i] = 100;
            }
        }

        void ConvexHull(List<Vector2> p, List<Vector2> outHull)
        {
            outHull.Clear();
            sorted.Clear(); sorted.AddRange(p);
            if (sorted.Count < 3)
            {
                outHull.AddRange(sorted);
                if (outHull.Count == 2 && outHull[0] == outHull[1]) outHull.RemoveAt(1);
                return;
            }
            sorted.Sort((a, b) => a.x != b.x ? a.x.CompareTo(b.x) : a.y.CompareTo(b.y));
            for (int pass = 0; pass < 2; pass++)
            {
                int start = outHull.Count;
                for (int k = 0; k < sorted.Count; k++)
                {
                    var q = pass == 0 ? sorted[k] : sorted[sorted.Count - 1 - k];
                    while (outHull.Count >= start + 2 && Cross(outHull[outHull.Count - 2], outHull[outHull.Count - 1], q) <= 1e-9f)
                        outHull.RemoveAt(outHull.Count - 1);
                    outHull.Add(q);
                }
                outHull.RemoveAt(outHull.Count - 1);
            }
            if (outHull.Count == 2 && outHull[0] == outHull[1]) outHull.RemoveAt(1);
        }

        static float Cross(Vector2 o, Vector2 a, Vector2 b) => (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
    }
}
