// ARS script core: state machine, race setup, tick loop and the per-frame orchestration.
using GTA;
using GTA.Math;
using GTA.Native;
using LemonUI;
using LemonUI.Menus;
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Text;
using System.Threading;
using System.Windows.Forms;
using System.Xml;
using System.Text.RegularExpressions;
using System.Threading.Tasks;

namespace ARS
{
    public enum RelativePos { Unreachable, Ahead, Left, Right, Behind }
    public enum Team { None, Red, Blue, Cop, Crook }
    public enum RaceState { None, NotInitiated, Countdown, InProgress, Finished }
    public enum NearbyCarsMode { Ignore, JoinAsIs, JoinAndTune }
    public enum PaceMode { Absolute, RelativeToMine }
    public enum RubberbandMode { Natural, Artificial }
    public enum AutofixMode { Off, AutoRepair, Invincible }

    public enum Options
    {
        ShowInputs, ReverseRoute, HighDownforceOnline, ShowCheckpoints,
        ShowEdgeChevrons, ShowLeaderboard, ShowDriverNames, ShowTrackAnalysis,
        ShowAiLapTimes, LockLaneCentre, ShowBumps, ShowWheelSlip,
        ShowGsProjection, ShowGLine, ShowRouteRadius, ShowRivalry,
        ShowFrontSlip, ShowSlideAngle, ShowThrottleReason, ShowTrLateral, ShowCurveRadius,
        ShowSpeedPointLines
    }

    public partial class ARS : Script
    {
        public static List<TrackStartInfo> TrackStartInfos = new List<TrackStartInfo>();
        public static List<TrackPoint> TrackPoints = new List<TrackPoint>();
        public static float RouteLengthMeters = 0f;

        public static List<CornerPoint> Corners = new List<CornerPoint>();
        public static int CornersRevision = 0;

        public const int CornerCeilingMeters = 150;

        public static List<Bump> Bumps = new List<Bump>();

        // The route-speed lattice (Phase 1 of the speedpoint return): one mark every SpeedPointPitchNodes
        // nodes along the route, route-owned. Each mark REPORTS the law over a speed of its own: the tightest
        // radius in the SpeedPointHalfWindowNodes centred on it (± the half-window) — it answers for the road
        // around it, not history before it, so adjacent marks overlap and a bend reaches the term one window
        // earlier. Speeds are computed for the
        // focus racer from its own law at draw time; mechanical grip belongs to the car, not the road.
        // Rebuild keys on CornersRevision plus node count, so a same-length route replacement cannot hide.
        public const int SpeedPointPitchNodes = 20;
        public const int SpeedPointHalfWindowNodes = 20;
        public static readonly List<RouteSpeedPoint> SpeedPointMarks = new List<RouteSpeedPoint>();
        static int _speedPointRevisionSeen = -1;
        public static void EnsureSpeedPointMarks()
        {
            int count = TrackPoints.Count;
            int want = count >= SpeedPointPitchNodes ? count / SpeedPointPitchNodes : 0;
            if (_speedPointRevisionSeen == CornersRevision && SpeedPointMarks.Count == want) return;
            _speedPointRevisionSeen = CornersRevision;
            SpeedPointMarks.Clear();
            for (int node = 0; node + SpeedPointPitchNodes <= count; node += SpeedPointPitchNodes)
            {
                // Each mark reports the tightest radius in the window centred on it (the helper's loop
                // never mutates its centre argument — that was the 2299 mark-0 defect: a warped index
                // member skipped the real scan, one stray node, not the window).
                SpeedPointMarks.Add(new RouteSpeedPoint
                {
                    Node = node,
                    GovernsRadius = TrackLoader.TightestSweepWindow(node, SpeedPointHalfWindowNodes, SpeedPointHalfWindowNodes, count),
                    SurfaceGrip = TrackLoader.LowestGripWindow(node, SpeedPointHalfWindowNodes, SpeedPointHalfWindowNodes, count)
                });
            }
            LinkCrestsToMarks(count);
        }
        // Each crest region links itself to the nearest mark and adjusts that mark's speed: the mark carries
        // the crest's vertical radius, and takes the tightest of any crests that chose it as their nearest.
        public static void LinkCrestsToMarks(int count)
        {
            for (int i = 0; i < SpeedPointMarks.Count; i++)
            {
                SpeedPointMarks[i].CrestPeakNode = -1;
                SpeedPointMarks[i].CrestDipRadius = 0f;
                SpeedPointMarks[i].CrestBlend = CrestBlendForRadius(SpeedPointMarks[i].GovernsRadius);
            }
            foreach (CrestRegion region in CrestRegions)
            {
                region.LinkedMarkNode = -1;
                region.LinkedBlend = 0f;
                int nearest = -1;
                int bestDistance = int.MaxValue;
                for (int i = 0; i < SpeedPointMarks.Count; i++)
                {
                    int between = Math.Abs(SpeedPointMarks[i].Node - region.PeakNode);
                    if (!IsPointToPoint && between > count - between) between = count - between;
                    if (between < bestDistance) { bestDistance = between; nearest = i; }
                }
                if (nearest < 0) continue;
                RouteSpeedPoint mark = SpeedPointMarks[nearest];
                region.LinkedMarkNode = mark.Node;
                region.LinkedBlend = mark.CrestBlend;
                if (mark.CrestDipRadius <= 0f || region.Radius < mark.CrestDipRadius)
                {
                    mark.CrestPeakNode = region.PeakNode;
                    mark.CrestDipRadius = region.Radius;
                }
            }
            int linked = 0, muted = 0;
            foreach (CrestRegion region in CrestRegions)
            {
                if (region.LinkedMarkNode < 0 || region.LinkedBlend <= 0f) { muted++; continue; }
                linked++;
            }
            ARS.Log(ARS.LogImportance.Info, "Crest links: " + linked + " crest(s) bite their speedpoint mark, " + muted
                + " sit on a mark open past the blend (or no marks yet: " + SpeedPointMarks.Count + ")");
            foreach (CrestRegion region in CrestRegions)
            {
                if (region.LinkedMarkNode < 0 || region.LinkedBlend <= 0f) continue;
                ARS.Log(ARS.LogImportance.Info, "  crest node " + region.PeakNode + " R=" + region.Radius.ToString("0")
                    + " m -> mark node " + region.LinkedMarkNode + ", blend " + region.LinkedBlend.ToString("0.00"));
            }
        }
        public const float CrestBlendFullRadiusMeters = 400f;
        public const float CrestBlendZeroRadiusMeters = 800f;

        // How much of the linked crest's reduction bites at a speedpoint: full at a 400 m bend, fading linearly
        // to nothing at 800 m — the mark's own governing radius says how open the bend is.
        public static float CrestBlendForRadius(float radius)
        {
            if (float.IsNaN(radius) || radius <= CrestBlendFullRadiusMeters) return 1f;
            if (radius >= CrestBlendZeroRadiusMeters) return 0f;
            return (CrestBlendZeroRadiusMeters - radius) / (CrestBlendZeroRadiusMeters - CrestBlendFullRadiusMeters);
        }
        public static List<CrestRegion> CrestRegions = new List<CrestRegion>();
        public static List<int> DipPeaks = new List<int>();   // tightest node of each dip run, for the track markers

        public static List<string> KnownTracks = new List<string>();

        public static int AiNitroPct = 100;
        public static readonly string[] AiNitroValues = { "50", "100", "150", "200" };

        public static Dictionary<string, float> ModelGripCache = new Dictionary<string, float>(StringComparer.OrdinalIgnoreCase);
        public static Dictionary<string, float> ModelTopSpeedMphCache = new Dictionary<string, float>(StringComparer.OrdinalIgnoreCase);
        public static Dictionary<string, float> ModelAccelCache = new Dictionary<string, float>(StringComparer.OrdinalIgnoreCase);
        public static Dictionary<string, bool> ModelElectricCache = new Dictionary<string, bool>(StringComparer.OrdinalIgnoreCase);
        public static Dictionary<string, string> ModelNameCache = new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase);
        public static Dictionary<string, float> ModelPaceIndexCache = new Dictionary<string, float>(StringComparer.OrdinalIgnoreCase);
        const float ElectricDrivePeak = 5f;

        public static float ComputePaceIndex(float topSpeedMph, float grip, float accelRaw, bool isElectric)
        {
            if (isElectric) accelRaw *= ElectricDrivePeak;
            float cornerSpeedMph = (float)(Math.Sqrt(grip * 9.8 * 50.0) * 2.23694);
            return topSpeedMph + cornerSpeedMph + accelRaw * 123.1f;
        }

        static bool? _electricNativeAvailable;

        public static bool IsElectricModel(int modelHash)
        {
            if (_electricNativeAvailable == null)
            {
                try { Function.Call<int>((Hash)0x1FCB07FE230B6639, modelHash); _electricNativeAvailable = true; }
                catch (Exception) { _electricNativeAvailable = false; Log(LogImportance.Info, "GET_IS_VEHICLE_ELECTRIC is unavailable on this game build - no car will be treated as electric."); }
            }
            return _electricNativeAvailable.Value && Function.Call<int>((Hash)0x1FCB07FE230B6639, modelHash) != 0;
        }
        static readonly HashSet<VehicleClass> BlacklistedVehicleClasses = new HashSet<VehicleClass>
        {
            VehicleClass.Boats, VehicleClass.Helicopters, VehicleClass.Planes, VehicleClass.Trains
        };

        public static int RaceReward = 0;
        public static bool HideHudMode = false;
        public static bool PlayerParticipating = false;
        public static bool ForceFillGrid = true;

        public static MenuSettings RaceMenuStore;
        public static MenuSettings SettingsMenuStore;
        public static MenuSettings DebugMenuStore;
        public static MenuSettings DevelopmentMenuStore;

        public static Racer DebugFocusRacer;
        public static Racer PlayerRacer;

        public static NearbyCarsMode NearbyCars = NearbyCarsMode.Ignore;
        const float NearbyCarsRadius = 30f;
        const int NearbyPreviewRefreshMs = 1000;
        // Kept at 5 minutes until just before release so the firing path stays visible; shipped threshold is 3 weeks — restore to TimeSpan.FromDays(21) before release.
        static readonly TimeSpan StaleBuildReminderThreshold = TimeSpan.FromMinutes(5);
        static DateTime _builtUtc;
        static bool _staleBuildNotified;
        static readonly Vector3 TrackChevronRotation = new Vector3(180f, 0f, 0f);

        public static bool NitrousEnabled = true;
        // Phase 2 of the speedpoint return: when on, the lower of the route term and a speedpoint term caps
        // the track speed outside corner mode; the corner override below it is untouched. Off: route only.
        public static bool RouteSpeedPoints = false;
        public static bool SmartTuning = true;
        public static bool UseMenyooSkins = true;
        public static TipFrequency TipRate = TipFrequency.High;
        public static bool StagedSpawns = false;

        public static int CornerOffsetMph = 6;
        public static int RouteOffsetMph = 2;

        public static float OverspeedCutPerTenthG = 0.2f;

        public static bool BrakeLearning = true;
        public static bool BrakeLearningNotify = false;
        public static bool CornerSpeedLearning = true;
        public static bool CornerSpeedLearnNotify = false;
        public static bool SlideBrakeCap = true;
        public static float MaxCrestLift = 0.8f;
        public static float SteerDampingGain = 0.5f;
        public static float DamperCountersteerMaxDeg = 2f;
        public static float PeakSlipTarget = 1f;
        public static float PeakSlipTargetFullThrottle = 0.8f;
        public static float PeakSlipToleranceDeg = 0f;
        public static int SlipCutDepthPct = 60;
        public const float SlipPeakRatio = 0.4f;
        public static bool SlipFromMemory = false;

        public static bool TcsEnabled = true;
        public static bool AbsEnabled = false;
        public static int TcsSlipLimitPct = 100;
        public static int TcsTaperSpanPct = 200;

        public const float LanePrepSeconds = 4f;
        // A corner adopted inside this much of its apex keeps no outside preparation: its run-in is
        // already behind or under the car, so the line there is the lean alone, never an out-and-back.
        public const float LanePrepMinApexSeconds = 5f;
        public const float LanePreviewSeconds = 1f;
        public const float LaneShapePreviewSeconds = 0.5f;
        public const float LaneShapeOutwardStepMetres = 1.5f;
        public const float LaneApexMinReachMeters = 20f;
        public const float LaneInsideSign = -1f;
        public static float InsideSign(float cornerAngle) { return LaneInsideSign * Math.Sign(cornerAngle); }
        public const bool AbsoluteLaneEnabled = true;

        public static bool RouteRadiusFar = true;
        public static float SlidRadiusLeadSeconds = 1f;

        public static float HillGripEffect = 0.5f;
        public static int RubberbandingPct = 0;
        public static RubberbandMode CurrentRubberbandMode = RubberbandMode.Natural;

        public static bool LaneErrorTelemetry = false;
        public static bool SteerTrace = false;

        public static bool HotkeysEnabled = true;
        public static Keys MenuModifierKey = Keys.LShiftKey;
        public static Keys MenuKey = Keys.E;
        static readonly Keys[] MenuHotkeyKeys = Enum.GetValues(typeof(Keys)).Cast<Keys>().Where(key => (int)key >= 8 && (int)key <= 255).Distinct().OrderBy(key => (int)key).ToArray();
        public static readonly string[] MenuHotkeyValues = MenuHotkeyKeys.Select(key => ((int)key).ToString(CultureInfo.InvariantCulture)).ToArray();

        public static LogImportance LogLevel = LogImportance.Error;

        public static Dictionary<Options, bool> DebugToggles = new Dictionary<Options, bool>()
    {
        { Options.ShowInputs, false },
        { Options.ShowTrackAnalysis, false },
        { Options.ShowRivalry, false },
        { Options.ReverseRoute, false },
        { Options.HighDownforceOnline, false },
        { Options.ShowCheckpoints, true },
        { Options.ShowEdgeChevrons, false },
        { Options.ShowLeaderboard, true },
        { Options.ShowDriverNames, false },
        { Options.ShowAiLapTimes, false },
        { Options.LockLaneCentre, false },
        { Options.ShowBumps, false },
        { Options.ShowWheelSlip, false },
        { Options.ShowFrontSlip, false },
        { Options.ShowSlideAngle, false },
        { Options.ShowThrottleReason, false },
        { Options.ShowGsProjection, false },
        { Options.ShowSpeedPointLines, false },
        { Options.ShowGLine, false },
        { Options.ShowRouteRadius, false },
        { Options.ShowTrLateral, false },
        { Options.ShowCurveRadius, false }
    };

        public const float SpectateCheckpointRadiusMeters = 400f;
        public static PedHash[] StreetRacerModels = { PedHash.Car3Guy2, PedHash.Vinewood02AFY, PedHash.Stwhi02AMY, PedHash.StrPunk02GMY, PedHash.Stbla02AMY };
        public static bool NoCollision = false;

        public static RaceState RaceStatus = RaceState.None;
        public static bool RaceIsRunning { get { return RaceStatus == RaceState.Countdown || RaceStatus == RaceState.InProgress; } }
        public static int RaceStartTime = 0;
        public static int ParkedDNFs = 0;
        public static bool DNFUnderTrack = true;

        public static List<Prop> CustomProps = new List<Prop>();
        public static List<Prop> AutoGeneratedProps = new List<Prop>();
        public static Prop FreeCamRide = null;
        public static List<Racer> LeaderboardFinish = new List<Racer>();

        bool _trackInstanced;
        bool _gridInstanced;
        int _intendedOpponents = 4;

        public static readonly int[] GridSizeChoices = { 0, 1, 2, 3, 4, 5, 6, 8, 10, 12, 14, 16, 18, 22, 26, 30, 40, 50, 60, 70, 80, 90, 100 };

        int GridSlotsAvailable => Math.Max(0, GridPositions.Count - 2);

        static string[] GridSizeLabels()
        {
            string[] labels = new string[GridSizeChoices.Length];
            for (int i = 0; i < GridSizeChoices.Length; i++) labels[i] = GridSizeChoices[i].ToString();
            return labels;
        }

        static int NearestGridSize(int stored)
        {
            int best = GridSizeChoices[0];
            foreach (int value in GridSizeChoices) if (Math.Abs(value - stored) < Math.Abs(best - stored)) best = value;
            return best;
        }

        List<int> _flareFx = new List<int>();
        FreeCamController _freeCam;

        public static ulong WheelsPtr = 0x0;
        public static ulong NumWheelsOffset = 0x0;
        public static ulong WheelPowerOffset = 0x0;
        static bool _nullCarReported;

        public static List<int> Road = new List<int> { 282940568, 1187676648, -108464011, -1084640111 };
        public static List<Racer> Racers = new List<Racer>();
        public static List<string> HelpMessages = new List<string>();
        public static List<Vector3> RouteNodes = new List<Vector3>();
        public static Dictionary<int, float> NodeHalfWidths = new Dictionary<int, float>();
        public static List<Prop> StartLineFlares = new List<Prop>();
        public static XmlDocument CurrentFile = null;

        int _raceTimedFinishMs = 0;
        int _posUpdateTickMs = 0;
        int _longTickMs = 0;
        float _timeScale = 1f;
        internal float TimeScale { get => _timeScale; set => _timeScale = value; }

        public enum TerrainTypes
        {
            Sand = 1288448767,
            RockySand = -1595148316,
            Gravel = -1885547121,
            GravelGrass = 2128369009,
            LooseGravel = 510490462,
            Rock = -840216541,
            MoreTarmac = 1187676648,
            Tarmac = 282940568,
            WetTarmac = 999829011,
            Grass = 1286696947,
            FullGrass = -461750719,
            ShortGrass = 1333033863,
        }

        bool _loaded = false;
        bool _isLoadingScript = false;
        Task _loadScriptTask = null;

        public void StartLoadScript()
        {
            if (_isLoadingScript) return;

            DisplayHelpTextTimed("Loading ~b~ARS.~w~ May take a while.", 20000);
            _loaded = false;
            _isLoadingScript = true;
            _loadScriptTask = Task.Run(() =>
            {
                RefreshCatalogs();
                FillKnownTracks(false);
            });
        }

        void HandleLoadScriptTask()
        {
            if (!_isLoadingScript || _loadScriptTask == null) return;
            if (!_loadScriptTask.IsCompleted) return;

            if (_loadScriptTask.IsFaulted)
            {
                _loaded = false;
                Exception ex = _loadScriptTask.Exception?.GetBaseException();
                Log(LogImportance.Error, "Initialization failed: " + (ex != null ? ex.Message : "Unknown error"));
                DisplayHelpTextTimed("~r~ARS failed to load. Check log.", 4000);
            }
            else
            {
                try
                {
                    BuildPowerCache();
                    RefreshPowerControls();
                    SelectGridCandidateModels(_intendedOpponents);
                    RefreshTrackList();
                    Log(LogImportance.Info, "Initialization complete.");
                    DisplayHelpTextTimed("~g~ARS has loaded.", 2000);
                    HelpMessages.Add("Press ~INPUT_SPRINT~ + ~INPUT_CONTEXT~ to open the ~b~ARS~w~ menu.");
                    _loaded = true;
                }
                catch (Exception loadError)
                {
                    _loaded = false;
                    Log(LogImportance.Error, "Initialization failed after the background load: " + loadError.Message);
                    DisplayHelpTextTimed("~r~ARS failed to load. Check log.", 4000);
                }
            }

            _isLoadingScript = false;
            _loadScriptTask = null;
        }
        public ARS()
        {
            _freeCam = new FreeCamController(this);

            Tick += OnTick;
            KeyDown += OnKeyDown;
            Aborted += OnAbort;

            string legacyLogPath = ScriptsFolder + @"\Log.log";
            try { if (File.Exists(legacyLogPath) && !File.Exists(LogPath)) File.Move(legacyLogPath, LogPath); }
            catch (Exception) { }

            try { string staleBuildNumber = ScriptsFolder + @"\build-number.txt"; if (File.Exists(staleBuildNumber)) File.Delete(staleBuildNumber); }
            catch (Exception) { }
            try { if (File.Exists(LogPath)) File.Copy(LogPath, PreviousLogPath, true); }
            catch (Exception) { }
            File.WriteAllText(LogPath, "----------------------------\n");

            DateTime builtUtc = File.GetLastWriteTimeUtc(ScriptsFolder + @"\ARS.dll");
            _builtUtc = builtUtc;

            // Session provenance, not diagnosis: written whatever the log level, which LoadSettings has not
            // loaded yet (the level starts at Error, so the levelled Log would drop this line).
            File.AppendAllText(LogPath, "[" + DateTime.Now + "](Info): Script initialized - build " + ReadBuildNumber() + " (built " + builtUtc.ToString("u", CultureInfo.InvariantCulture) + ")\n");
            FlushLog();
            File.AppendAllText(LogPath, "\n----------------------------");
            VerifyScriptBridge();
            LoadSettings();

            try
            {
                InitializeMenu();
            }
            catch (Exception menuError)
            {
                Log(LogImportance.Error, "Menu build failed: " + menuError);
            }

            string scriptName = "ARS";
            string scriptVer = "0.0.0.0";

            Assembly assem = Assembly.GetExecutingAssembly();
            AssemblyName assemName = assem.GetName();
            Version ver = assemName.Version;
            scriptVer = ver.ToString() + " ~o~[PUBLIC BETA]~w~";

            UI.Notify("~b~" + scriptName + "~g~e~w~" + "~y~ " + scriptVer + "~n~Build: ~g~" + ReadBuildNumber() + " ~w~(" + BuildAgeText(builtUtc) + ")");

            UpdateChecker.CheckLatestRelease();
        }

        public static string ReadBuildNumber()
        {
            try
            {
                AssemblyFileVersionAttribute attribute = (AssemblyFileVersionAttribute)Attribute.GetCustomAttribute(
                    Assembly.GetExecutingAssembly(), typeof(AssemblyFileVersionAttribute));
                if (attribute == null || string.IsNullOrEmpty(attribute.Version)) return "?";
                string[] parts = attribute.Version.Split('.');
                return parts.Length == 4 ? parts[3] : attribute.Version;
            }
            catch (Exception) { return "?"; }
        }

        static string BuildAgeText(DateTime builtUtc)
        {
            /* Relative age plus a compact stamp: freshness at a glance, the exact time stays in the log. */
            if (builtUtc.Year < 2000) return "?";
            TimeSpan age = DateTime.UtcNow - builtUtc;
            string ago;
            if (age.TotalSeconds < 60) ago = Math.Max(0, (int)age.TotalSeconds) + "s ago";
            else if (age.TotalMinutes < 60) ago = (int)age.TotalMinutes + "m ago";
            else if (age.TotalHours < 24) ago = (int)age.TotalHours + "h ago";
            else if (age.TotalDays < 7) ago = (int)age.TotalDays + "d ago";
            else if (age.TotalDays < 35) ago = (int)(age.TotalDays / 7) + "w ago";
            else if (age.TotalDays < 365) ago = (int)(age.TotalDays / 30) + "mo ago";
            else ago = (int)(age.TotalDays / 365) + "y ago";
            DateTime builtLocal = builtUtc.ToLocalTime();
            string stamp = age.TotalDays < 1
                ? builtLocal.ToString("HH:mm", CultureInfo.InvariantCulture)
                : builtLocal.ToString("MMM d", CultureInfo.InvariantCulture);
            return ago + ", " + stamp;
        }

        public static void NotifyStaleBuildIfOld()
        {
            /* Once a session, and only once the build is past `StaleBuildReminderThreshold`: flash the minimap and repeat the startup age, orange, at a crossing the player will see. */
            if (_staleBuildNotified || _builtUtc.Year < 2000) return;
            if ((DateTime.UtcNow - _builtUtc) < StaleBuildReminderThreshold) return;
            _staleBuildNotified = true;
            Function.Call(Hash.FLASH_MINIMAP_DISPLAY);
            UI.Notify("~b~[ARS]:~w~ This build is ~o~" + BuildAgeText(_builtUtc) + "~w~ - remember to check for updates on ~g~5mods~w~ or ~g~github~w~.");
        }

        static void VerifyScriptBridge()
        {
            try
            {
                Game.GenerateHash("ars");
            }
            catch (Exception ex)
            {
                Log(LogImportance.Error, "ScriptHookVDotNet2.dll is not usable with this ScriptHookVDotNet.asi build (" + ex.GetType().Name + ") - install ScriptHookVDotNet as one complete, matching set.");
                throw;
            }
        }

        Dictionary<string, string> _trackTags = new Dictionary<string, string>();

        public void FillKnownTracks(bool allowScriptYield = true)
        {
            _trackTags.Clear();
            TrackStartInfos.Clear();
            Log(LogImportance.Info, "Learning available tracks...");
            List<string> folders = Directory.GetDirectories(ScriptsFolder + @"\Tracks").ToList();
            folders.Add(ScriptsFolder + @"\Tracks");
            foreach (string dir in folders)
            {
                int count = 0;

                foreach (string st in Directory.EnumerateFiles(dir, "*.xml"))
                {
                    string n = System.IO.Path.GetFileName(st);
                    try
                    {
                        string tags = string.Join(", ", TrackRepository.ReadTrackTags(st));
                        Log(LogImportance.Info, st + " - [" + tags + "]");
                        _trackTags.Add(st, tags);
                        TrackStartInfo info = TrackRepository.ComputeTrackStartInfo(st);
                        if (info != null && !TrackStartInfos.Any(existing => existing.StartPosition.DistanceTo(info.StartPosition) < 1f)) TrackStartInfos.Add(info);
                    }
                    catch (Exception trackError)
                    {
                        Log(LogImportance.Error, "Track skipped (" + st + "): " + trackError.Message);
                    }

                    count++;
                    if (allowScriptYield && count > 5)
                    {
                        DisplayHelpTextTimed("Loading " + n, 5000);
                        count = 0;
                        Yield();
                    }
                }
            }

            KnownTracks = Directory.GetFiles(ScriptsFolder + @"\Tracks").ToList();
            Log(LogImportance.Info, "Done.");
            Log(LogImportance.Info, "-------------");
        }

        public void RefreshCatalogs()
        {
            ModelGripCache.Clear();
            ModelTopSpeedMphCache.Clear();
            ModelAccelCache.Clear();
            ModelElectricCache.Clear();
            ModelPaceIndexCache.Clear();
            ModelNameCache.Clear();
            Log(LogImportance.Info, "-------------");
            Log(LogImportance.Info, "Discovering the vehicle pool and tracks...");
            VehicleCatalog.FillPool(_vehiclePool);
            KnownTracks = Directory.GetFiles(ScriptsFolder + @"\Tracks").ToList();
            Log(LogImportance.Info, "Found " + _vehiclePool.Count + " vehicle files and " + KnownTracks.Count + " tracks.");
            Log(LogImportance.Info, "-------------");
        }

        public void BuildPowerCache()
        {
            VehicleCatalog.BuildPowerCache(_vehiclePool, ModelGripCache, ModelTopSpeedMphCache, ModelAccelCache, ModelElectricCache, ModelNameCache, BlacklistedVehicleClasses, text => Log(LogImportance.Info, text));
            BuildPaceIndex();
        }

        void BuildPaceIndex()
        {
            ModelPaceIndexCache.Clear();
            int indexed = 0;
            foreach (var kv in ModelGripCache)
            {
                float grip = kv.Value;
                if (float.IsNaN(grip) || float.IsInfinity(grip) || grip <= 0f) continue;
                float mph;
                if (!ModelTopSpeedMphCache.TryGetValue(kv.Key, out mph)) continue;
                if (float.IsNaN(mph) || float.IsInfinity(mph) || mph <= 0f) continue;
                float accel = 0f;
                ModelAccelCache.TryGetValue(kv.Key, out accel);
                bool isElectric = false;
                ModelElectricCache.TryGetValue(kv.Key, out isElectric);
                float pace = ComputePaceIndex(mph, grip, accel, isElectric);
                if (float.IsNaN(pace) || float.IsInfinity(pace)) continue;
                ModelPaceIndexCache[kv.Key] = pace;
                indexed++;
            }
            Log(LogImportance.Info, "BuildPaceIndex: " + indexed + " models indexed.");
        }

        static string RosterKeyFor(VehicleHash hash)
        {
            string name = hash.ToString().ToLowerInvariant();
            return Game.GenerateHash(name) == (int)hash ? name : ((int)hash).ToString();
        }

        void RefreshRoster()
        {
            RefreshCatalogs();
            BuildPowerCache();
            RefreshPowerControls();
        }

        void RefreshCarPoolItem(NativeListItem<string> item)
        {
            List<string> files = VehicleCatalog.ListRosterFiles().Select(VehicleCatalog.PoolLabel).ToList();
            if (files.SequenceEqual(_carPoolFiles, StringComparer.OrdinalIgnoreCase)) return;
            List<string> added = files.Where(f => !_carPoolFiles.Contains(f, StringComparer.OrdinalIgnoreCase)).ToList();
            List<string> removed = _carPoolFiles.Where(f => !files.Contains(f, StringComparer.OrdinalIgnoreCase)).ToList();
            string current = VehicleCatalog.PoolLabel(VehicleCatalog.SelectedRosterFile);
            string target = files.Find(f => string.Equals(f, current, StringComparison.OrdinalIgnoreCase));
            _carPoolFiles = files;
            bool lost = target == null;
            if (lost) { target = files.Find(f => string.Equals(f, VehicleCatalog.PoolLabel("cars.txt"), StringComparison.OrdinalIgnoreCase)); if (target == null) target = files[0]; }

            _carPoolRefreshing = true;
            try
            {
                item.SelectedIndex = 0;
                item.Items = new List<string>(files);
                item.SelectedIndex = Math.Max(0, item.Items.FindIndex(i => string.Equals(i, target, StringComparison.OrdinalIgnoreCase)));
            }
            finally { _carPoolRefreshing = false; }
            if (lost) { string fallback = VehicleCatalog.PoolFileName(target); VehicleCatalog.SelectRosterFile(fallback); SaveRacerSetting("VehiclePool", fallback); RefreshRoster(); }
            string changes = (added.Count > 0 ? " +" + string.Join(", ", added) : "") + (removed.Count > 0 ? " -" + string.Join(", ", removed) : "");
            UI.Notify("~b~[ARS]:~w~ Car pools changed:" + changes + " (" + files.Count + " available)." + (lost ? " " + current + " is gone - using " + target + "." : ""));
        }

        public static float SignedLaneOffset(Vector3 pos, Vector3 refPoint, Vector3 refDir)
        {

            Vector3 right = Vector3.Cross(refDir, Vector3.WorldUp);
            if (right.LengthSquared() < 0.0001f) return 0f;

            return Vector3.Dot(right.Normalized, pos - refPoint);

        }

        public static Vector3 EntityRelativeOffset(Entity reference, Entity ent)
        {
            Vector3 pos = ent.Position;
            return Function.Call<Vector3>(Hash.GET_OFFSET_FROM_ENTITY_GIVEN_WORLD_COORDS, reference, pos.X, pos.Y, pos.Z);
        }
        public static Vector3 EntityRelativeOffset(Entity reference, Vector3 pos)
        {
            return Function.Call<Vector3>(Hash.GET_OFFSET_FROM_ENTITY_GIVEN_WORLD_COORDS, reference, pos.X, pos.Y, pos.Z);
        }

        public static float EngineTopSpeed(Vehicle v)
        {

            return Function.Call<float>((Hash)0xF417C2502FFFED43, Function.Call<int>(Hash.GET_ENTITY_MODEL, v));
        }

        public static float Remap(float x, float in_min, float in_max, float out_min, float out_max, bool clamp = false)
        {
            float r = (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
            if (clamp) r = Clamp(r, out_min, out_max);
            return r;
        }

        public static float MapGamma(float value, float in_min, float in_max, float min, float max, float gamma, bool clamp = false)
        {
            if (in_max == in_min) return min;
            float t = (value - in_min) / (in_max - in_min);
            if (clamp) t = Clamp(t, 0f, 1f);
            t = (float)Math.Pow(t, gamma);
            return min + t * (max - min);
        }

        public static float Lerp(float from, float to, float amount)
        {
            if (amount < 0f) amount = 0f;
            if (amount > 1f) amount = 1f;
            return from + (to - from) * amount;
        }

        public static float Clamp(float val, float min, float max)
        {
            if (val.CompareTo(min) < 0) return min;
            else if (val.CompareTo(max) > 0) return max;
            else return val;
        }

        public static bool IsBetween(float value, float min, float max)
        {
            return value >= min && value <= max;
        }

        public static float RadToDeg(float rad)
        {
            return (rad * (180.0f / (float)Math.PI));
        }

        public static float DegToRad(float angle)
        {
            return (float)(Math.PI * angle / 180.0f);
        }

        int _countdownTickMs = 0;
        int _maxCountdown = 7;
        int _countdown = 7;

        public static Scaleform InstructionalScaleform = new Scaleform("INSTRUCTIONAL_BUTTONS");
        public static Scaleform Racertext = null;
        public static Scaleform DebugFrontend = new Scaleform("instructional_buttons");
        public static Scaleform Floatingtext = new Scaleform("HUD_FLOATING_HELP_TEXT");
        public static Scaleform CountdownScaleform = new Scaleform("MP_BIG_MESSAGE_FREEMODE");

        public static float PowerTargetScale = 0.52f;
        public static PaceMode CurrentPaceMode = PaceMode.RelativeToMine;
        public static float PaceOffsetScale = 0f;
        public static int PaceDeviationLimit = 0;

        public static string ScriptsFolder = @"scripts\AutosportRacingSystem";
        public static string SettingsFolder => ScriptsFolder + @"\Settings";
        public static string LogPath => Path.GetFullPath(Path.Combine(ScriptsFolder, "..", "..", "ARS.log"));
        public static string PreviousLogPath => Path.GetFullPath(Path.Combine(ScriptsFolder, "..", "..", "ARS.prev.log"));

        public static List<string> HardcodedRoster = null;
        List<string> _vehiclePool = new List<string>();
        List<string> _carPoolFiles = new List<string>();
        bool _carPoolRefreshing;

        readonly ObjectPool _menuPool = new ObjectPool();
        NativeMenu _arsMenu;
        NativeMenu _raceMenu;

        NativeListItem<string> _trackListItem;
        readonly List<string> _trackListPaths = new List<string>();
        string _selectedTrackPath = null;
        NativeListItem<string> _gridSizeItem;
        NativeListItem<string> _powerTargetItem;
        NativeListItem<string> _paceModeItem;
        NativeListItem<string> _paceOffsetItem;
        readonly List<float> _powerTargetValues = new List<float>();
        readonly List<float> _paceOffsetValues = new List<float>();

        float _resolvedPaceTarget = 0.52f;
        float _lastKnownPlayerPace = float.NaN;

        readonly Dictionary<NativeMenu, NativeMenu> _menuParents = new Dictionary<NativeMenu, NativeMenu>();
        List<Vehicle> _nearbyPreview = new List<Vehicle>();
        int _nearbyPreviewMs;

        NativeSubmenuItem AddSub(NativeMenu parent, NativeMenu child)
        {
            NativeSubmenuItem item = parent.AddSubMenu(child);
            _menuParents[child] = parent;
            return item;
        }
        int ApplyMenuTrails(NativeMenu parent, string parentTrail)
        {
            int written = 0;
            foreach (KeyValuePair<NativeMenu, NativeMenu> edge in _menuParents)
            {
                if (edge.Value != parent) continue;
                string trail = parentTrail + " > " + edge.Key.Title.Text;
                edge.Key.Subtitle = trail;
                written += 1 + ApplyMenuTrails(edge.Key, trail);
            }
            return written;
        }

        void InitializeMenu()
        {
            _selectedTrackPath = RaceMenuStore.Get("Track", null);

            _arsMenu = new NativeMenu("ARS", "MAIN MENU")
            {
                UseMouse = false,
                DisableControls = true,
                Alignment = Alignment.Right
            };

            _raceMenu = new NativeMenu("Race", "Race")
            {
                UseMouse = false,
                DisableControls = true,
                Alignment = Alignment.Right
            };

            _trackListItem = new NativeListItem<string>("Select Track", "Pick the race to instance.", Array.Empty<string>());
            _trackListItem.ItemChanged += (sender, args) =>
            {
                if (args.Index >= 0 && args.Index < _trackListPaths.Count)
                {
                    _selectedTrackPath = _trackListPaths[args.Index];
                    RaceMenuStore.Set("Track", _selectedTrackPath);
                }
            };
            _raceMenu.Add(_trackListItem);
            HookListTextPicker(_trackListItem);

            NativeListItem<string> lapsItem = new NativeListItem<string>("Laps", "Number of laps before the race is considered finished.", SettingsRepair.OptionsFor("Laps"));
            lapsItem.ItemChanged += (sender, args) => RaceMenuStore.Set("Laps", lapsItem.Items[args.Index]);
            int laps = RaceMenuStore.GetInt("Laps", 6);
            lapsItem.SelectedIndex = Math.Max(0, lapsItem.Items.IndexOf(laps.ToString()));
            _raceMenu.Add(lapsItem);
            HookListTextPicker(lapsItem);

            AddDebugCheckbox(_raceMenu, Options.ReverseRoute, "Reverse Route", "Race the loaded route in reverse.", null, RaceMenuStore);

            NativeItem instanceTrackItem = new NativeItem("Load Track", "Load the selected track and teleport to it.");
            instanceTrackItem.Activated += (sender, args) =>
            {
                _raceMenu.Visible = false;
                InstanceTrack();
                _raceMenu.Visible = true;
            };
            _raceMenu.Add(instanceTrackItem);

            _gridSizeItem = new NativeListItem<string>("Target Grid Size", "Target number of AI opponents for the grid. 0 races the track alone.", GridSizeLabels());
            _gridSizeItem.ItemChanged += (sender, args) =>
            {
                if (args.Index < 0 || args.Index >= GridSizeChoices.Length) return;
                _intendedOpponents = GridSizeChoices[args.Index];
                RaceMenuStore.Set("GridSize", _intendedOpponents);
            };
            _intendedOpponents = NearestGridSize(RaceMenuStore.GetInt("GridSize", 8));
            _gridSizeItem.SelectedIndex = Array.IndexOf(GridSizeChoices, _intendedOpponents);
            _raceMenu.Add(_gridSizeItem);
            HookListTextPicker(_gridSizeItem);

            NativeMenu piSettingsMenu = new NativeMenu("PI Settings", "PI Settings", "The performance index the grid is drawn from, and how close to it a rival may sit.")
            {
                UseMouse = false,
                DisableControls = true,
                Alignment = Alignment.Right
            };
            _paceModeItem = new NativeListItem<string>("Grid PI Mode", "How the grid's performance index is chosen: Absolute uses PI Target; Relative To Mine uses your car's PI plus PI Offset.", EnumLabels<PaceMode>());
            _paceModeItem.ItemChanged += (sender, args) =>
            {
                CurrentPaceMode = (PaceMode)args.Index;
                RaceMenuStore.Set("PaceMode", CurrentPaceMode.ToString());
                ApplyPaceModeUI();
            };
            piSettingsMenu.Add(_paceModeItem);
            HookListTextPicker(_paceModeItem);

            _paceOffsetItem = new NativeListItem<string>("PI Offset", "Field PI = your car's PI plus this offset, resolved when the grid spawns.", Array.Empty<string>());
            for (int offset = -10; offset <= 10; offset++)
            {
                _paceOffsetValues.Add(offset);
                _paceOffsetItem.Items.Add(offset.ToString("+0;-0;0", CultureInfo.InvariantCulture));
            }
            _paceOffsetItem.ItemChanged += (sender, args) =>
            {
                if (args.Index >= 0 && args.Index < _paceOffsetValues.Count)
                {
                    PaceOffsetScale = _paceOffsetValues[args.Index];
                    RaceMenuStore.Set("PaceOffset", PaceOffsetScale.ToString(CultureInfo.InvariantCulture));
                    ApplyPaceModeUI();
                }
            };
            piSettingsMenu.Add(_paceOffsetItem);
            HookListTextPicker(_paceOffsetItem);

            _powerTargetItem = new NativeListItem<string>("PI Target", "Fixed performance index the grid is selected around.", Array.Empty<string>());
            _powerTargetItem.ItemChanged += (sender, args) =>
            {
                if (args.Index >= 0 && args.Index < _powerTargetValues.Count)
                {
                    PowerTargetScale = _powerTargetValues[args.Index];
                    RaceMenuStore.Set("PaceTarget", PowerTargetScale);
                    ApplyPaceModeUI();
                }
            };
            piSettingsMenu.Add(_powerTargetItem);
            HookListTextPicker(_powerTargetItem);
            NativeListItem<string> paceDeviationItem = new NativeListItem<string>("Max PI Deviation", "How far a rival's PI may sit from the grid's target. Off takes the closest cars however far.", SettingsRepair.OptionsFor("PaceDeviation"));
            paceDeviationItem.ItemChanged += (sender, args) =>
            {
                PaceDeviationLimit = ParseDeviationLimit(paceDeviationItem.Items[args.Index]);
                RaceMenuStore.Set("PaceDeviation", paceDeviationItem.Items[args.Index]);
            };
            paceDeviationItem.SelectedIndex = Math.Max(0, paceDeviationItem.Items.IndexOf(PaceDeviationLimit > 0 ? PaceDeviationLimit.ToString(CultureInfo.InvariantCulture) : "Off"));
            piSettingsMenu.Add(paceDeviationItem);
            HookListTextPicker(paceDeviationItem);
            AddSub(_raceMenu, piSettingsMenu);

            _paceModeItem.SelectedIndex = Math.Max(0, _paceModeItem.Items.IndexOf(EnumLabel(CurrentPaceMode)));

            NativeItem instanceGridItem = new NativeItem("Build Grid", "Spawn the AI grid with current settings. Hit again to re-instance after changing PI/size.");
            instanceGridItem.Activated += (sender, args) =>
            {
                _raceMenu.Visible = false;
                InstanceGrid();
                _raceMenu.Visible = true;
            };
            _raceMenu.Add(instanceGridItem);

            int spawnTrackSlot = _raceMenu.Items.IndexOf(instanceTrackItem);
            int spawnGridSlot = _raceMenu.Items.IndexOf(instanceGridItem);

            NativeItem startItem = new NativeItem("Start Race", "Starts the race, loading the track and building the grid first if needed. You race from the grid or watch from the sideline.");
            startItem.Activated += (sender, args) =>
            {
                _raceMenu.Visible = false;
                StartRace();
            };
            _raceMenu.Add(startItem);

            NativeItem restartItem = new NativeItem("Restart Race", "Re-place the same cars on the grid and restart the race.");
            restartItem.Activated += (sender, args) =>
            {
                _raceMenu.Visible = false;
                if (!PlayerParticipating) { StartRaceFromMenu(); return; }
                _raceTimedFinishMs = 0;
                SetupRace(true, true);
            };
            _raceMenu.Add(restartItem);

            NativeItem resetItem = new NativeItem("Reset To Track", "Teleport your car beside the closest track node at 10 mph, facing the route. Races only.");
            resetItem.Activated += (sender, args) =>
            {
                _arsMenu.Visible = false;
                ResetToTrack();
            };
            _arsMenu.Shown += (sender, args) => resetItem.Enabled = RaceIsRunning;

            NativeItem endItem = new NativeItem("End Race", "Tear down the current race and clean everything.");
            endItem.Activated += (sender, args) =>
            {
                _arsMenu.Visible = false;
                CleanEverything();
            };

            NativeMenu creatorMenu = new NativeMenu("Track Creator", "Track Creator", "Record a new race route with the free camera.")
            {
                UseMouse = false,
                DisableControls = true,
                Alignment = Alignment.Right
            };
            NativeItem startCreatorItem = new NativeItem("Start Creator", "Record a new route from the free camera: place the start line, then widen or tighten with the Weapon Wheel and apply each section.");
            startCreatorItem.Activated += (sender, args) =>
            {
                creatorMenu.Visible = false;
                if (UseV2Creator) StartTrackCreatorV2(); else StartTrackCreator();
            };
            creatorMenu.Add(startCreatorItem);

            NativeCheckboxItem v2CreatorItem = new NativeCheckboxItem("V2 Track Creator", "Experimental: route from sparse anchors with biarc spans instead of node-by-node drawing. Saves a Version 2 file that expands on load.", UseV2Creator);
            v2CreatorItem.CheckboxChanged += (sender, args) =>
            {
                UseV2Creator = v2CreatorItem.Checked;
                SaveRacerSetting("UseV2Creator", UseV2Creator.ToString());
            };
            creatorMenu.Add(v2CreatorItem);

            NativeItem saveCreatorItem = new NativeItem("Save Track", "Write the recorded route to a new file in Tracks.");
            saveCreatorItem.Activated += (sender, args) =>
            {
                creatorMenu.Visible = false;
                SaveTrackFromCreator();
            };
            creatorMenu.Add(saveCreatorItem);

            NativeItem exitCreatorItem = new NativeItem("Exit Creator", "Leave route-creation mode and discard the recorded route.");
            exitCreatorItem.Activated += (sender, args) =>
            {
                creatorMenu.Visible = false;
                CleanEverything();
            };
            creatorMenu.Add(exitCreatorItem);

            NativeMenu rivalsMenu = new NativeMenu("Rivals", "Rivals", "The rivals' cars, how they look, and how they drive.")
            {
                UseMouse = false,
                DisableControls = true,
                Alignment = Alignment.Right
            };

            NativeListItem<string> gridSortItem = new NativeListItem<string>("Grid Sorting", "Sorts the rivals only; your car is added last - the back on a circuit, the front on point-to-point.", EnumLabels<GridSort>());
            gridSortItem.ItemChanged += (sender, args) => SaveRacerSetting("GridSorting", ((GridSort)args.Index).ToString());
            gridSortItem.SelectedIndex = Math.Max(0, gridSortItem.Items.IndexOf(EnumLabel(ParseEnum(SettingsMenuStore.Get("GridSorting", "Random"), GridSort.Random))));
            rivalsMenu.Add(gridSortItem);
            HookListTextPicker(gridSortItem);

            List<string> poolFiles = VehicleCatalog.ListRosterFiles();
            string storedPool = SettingsMenuStore.Get("VehiclePool", "cars.txt");
            if (!poolFiles.Contains(storedPool, StringComparer.OrdinalIgnoreCase)) { storedPool = "cars.txt"; SaveRacerSetting("VehiclePool", storedPool); }
            VehicleCatalog.SelectRosterFile(storedPool);
            _carPoolFiles = poolFiles.Select(VehicleCatalog.PoolLabel).ToList();
            NativeListItem<string> carPoolItem = new NativeListItem<string>("Car Roster", "Vehicles is re-read each time this menu opens, so a roster added there appears without a reload.", _carPoolFiles.ToArray());
            carPoolItem.ItemChanged += (sender, args) =>
            {
                if (_carPoolRefreshing) return;
                string pool = VehicleCatalog.PoolFileName(carPoolItem.Items[args.Index]);
                VehicleCatalog.SelectRosterFile(pool);
                SaveRacerSetting("VehiclePool", pool);
                RefreshRoster();
                UI.Notify("~b~[ARS]:~w~ Car pool: " + carPoolItem.Items[args.Index] + " (" + _vehiclePool.Count + " cars).");
            };

            _carPoolRefreshing = true;
            string currentPool = VehicleCatalog.PoolLabel(VehicleCatalog.SelectedRosterFile);
            carPoolItem.SelectedIndex = Math.Max(0, carPoolItem.Items.FindIndex(i => string.Equals(i, currentPool, StringComparison.OrdinalIgnoreCase)));
            _carPoolRefreshing = false;
            rivalsMenu.Add(carPoolItem);
            HookListTextPicker(carPoolItem);
            rivalsMenu.Shown += (sender, args) => RefreshCarPoolItem(carPoolItem);

            NativeCheckboxItem forceFillItem = new NativeCheckboxItem("Repeat Cars To Fill Grid", "Off, the grid is only as long as the pool allows.", ForceFillGrid);
            forceFillItem.CheckboxChanged += (sender, args) =>
            {
                ForceFillGrid = forceFillItem.Checked;
                SaveRacerSetting("ForceFillGrid", ForceFillGrid.ToString());
            };
            rivalsMenu.Add(forceFillItem);

            NativeListItem<string> nearbyItem = new NativeListItem<string>("Nearby Cars", "The cars around you, taken as rivals. Join And Tune also lets Auto Styling restyle them.", EnumLabels<NearbyCarsMode>());
            nearbyItem.ItemChanged += (sender, args) =>
            {
                NearbyCars = (NearbyCarsMode)args.Index;
                RaceMenuStore.Set("NearbyCars", NearbyCars.ToString());
            };
            nearbyItem.SelectedIndex = (int)NearbyCars;
            rivalsMenu.Add(nearbyItem);
            HookListTextPicker(nearbyItem);

            NativeCheckboxItem tuningItem = new NativeCheckboxItem("Auto Styling", "Restyle the spawned cars only, skipping your own and any car that already has a mod kit. Runs during the countdown.", SmartTuning);
            tuningItem.CheckboxChanged += (sender, args) =>
            {
                SmartTuning = tuningItem.Checked;
                SaveRacerSetting("SmartTuning", SmartTuning.ToString());
            };
            rivalsMenu.Add(tuningItem);

            NativeCheckboxItem menyooItem = new NativeCheckboxItem("Menyoo Skins", "Cosmetic only, and only on the cars ARS spawns: your own car is never touched.", UseMenyooSkins);
            menyooItem.CheckboxChanged += (sender, args) =>
            {
                UseMenyooSkins = menyooItem.Checked;
                SaveRacerSetting("UseMenyooSkins", UseMenyooSkins.ToString());
            };
            rivalsMenu.Add(menyooItem);

            NativeMenu rivalPaceMenu = new NativeMenu("Rival Pace", "Rival Pace", "For rivals that brake too early or arrive too hot.")
            {
                UseMouse = false,
                DisableControls = true,
                Alignment = Alignment.Right
            };
            NativeMenu rivalTractionMenu = new NativeMenu("Rival Traction", "Rival Traction", "For rivals that spin their wheels or lock up under braking.")
            {
                UseMouse = false,
                DisableControls = true,
                Alignment = Alignment.Right
            };
            NativeMenu rivalSteeringMenu = new NativeMenu("Rival Steering", "Rival Steering", "For rivals that wobble on the way in or wash wide.")
            {
                UseMouse = false,
                DisableControls = true,
                Alignment = Alignment.Right
            };
            AddSub(rivalsMenu, rivalPaceMenu);
            AddSub(rivalsMenu, rivalTractionMenu);
            AddSub(rivalsMenu, rivalSteeringMenu);

            NativeListItem<string> cornerOffsetItem = new NativeListItem<string>("Corner Speed Offset (mph)", "Seeds the speed rivals dare to carry into every corner; each corner's learner moves it from there, at most 3 m/s per pass, with no stored range clamp. A corner takes the speed whenever its braking ramp drops below the car's own speed.", SettingsRepair.OptionsFor("CornerOffset"));
            cornerOffsetItem.ItemChanged += (sender, args) =>
            {
                CornerOffsetMph = int.Parse(cornerOffsetItem.Items[args.Index], CultureInfo.InvariantCulture);
                SaveRacerSetting("CornerOffset", cornerOffsetItem.Items[args.Index]);
            };
            cornerOffsetItem.SelectedIndex = Math.Max(0, cornerOffsetItem.Items.IndexOf(SettingsMenuStore.GetInt("CornerOffset", CornerOffsetMph).ToString(CultureInfo.InvariantCulture)));
            rivalPaceMenu.Add(cornerOffsetItem);
            HookListTextPicker(cornerOffsetItem);

            NativeListItem<string> routeOffsetItem = new NativeListItem<string>("Road Curvature Offset (mph)", "A flat shift on the route term's own speed: the lookahead window says what the road's curvature allows, this moves it in mph. The learner that would move it is parked, so this row is the only thing that does. A corner overrides the result whenever its braking ramp asks for less.", SettingsRepair.OptionsFor("RouteOffset"));
            routeOffsetItem.ItemChanged += (sender, args) =>
            {
                RouteOffsetMph = int.Parse(routeOffsetItem.Items[args.Index], CultureInfo.InvariantCulture);
                SaveRacerSetting("RouteOffset", routeOffsetItem.Items[args.Index]);
            };
            routeOffsetItem.SelectedIndex = Math.Max(0, routeOffsetItem.Items.IndexOf(SettingsMenuStore.GetInt("RouteOffset", RouteOffsetMph).ToString(CultureInfo.InvariantCulture)));
            rivalPaceMenu.Add(routeOffsetItem);
            HookListTextPicker(routeOffsetItem);

            string brakeRampIdeal = Racer.BrakeRampIdealDeltaMps.ToString("0.0", CultureInfo.InvariantCulture);
            NativeCheckboxItem brakeLearningItem = new NativeCheckboxItem("Brake Ramp Analysis", "Adjusts each braking corner's brake factor toward " + brakeRampIdeal + " m/s over the target at the fixed ramp point: more over lowers it, less or under raises it, and a pass within 0.05 m/s of the aim holds. One pass per corner, clamped to 0.33–1.30.", BrakeLearning);
            brakeLearningItem.CheckboxChanged += (sender, args) =>
            {
                BrakeLearning = brakeLearningItem.Checked;
                SaveRacerSetting("BrakeLearning", BrakeLearning.ToString());
            };
            rivalPaceMenu.Add(brakeLearningItem);

            NativeCheckboxItem cornerSpeedLearningItem = new NativeCheckboxItem("Corner Speed Learning", "Learns each corner's speed offset from clearance past the apex: more road used raises it, leaving the road lowers it. Off keeps the seeded offset.", CornerSpeedLearning);
            cornerSpeedLearningItem.CheckboxChanged += (sender, args) =>
            {
                CornerSpeedLearning = cornerSpeedLearningItem.Checked;
                SaveRacerSetting("CornerSpeedLearning", CornerSpeedLearning.ToString());
            };
            rivalPaceMenu.Add(cornerSpeedLearningItem);

            NativeCheckboxItem slideBrakeItem = new NativeCheckboxItem("Slide Brake Cap", "From half the car's peak slip angle at that speed to 1.5x it, the brake eases from full down to a third: a sliding tyre has no grip left to brake with, and pressing harder only upsets it. Off leaves the pedal to the plan alone.", SlideBrakeCap);
            slideBrakeItem.CheckboxChanged += (sender, args) =>
            {
                SlideBrakeCap = slideBrakeItem.Checked;
                SaveRacerSetting("SlideBrakeCap", SlideBrakeCap.ToString());
            };
            rivalPaceMenu.Add(slideBrakeItem);

            NativeListItem<string> maxCrestLiftItem = new NativeListItem<string>("Max Crest Lift (g)", "The crest lift, in g, the car may feel before the no-fly gate slows it: 0.1 is very conservative, 2.0 only the sharpest features.", SettingsRepair.OptionsFor("MaxCrestLift"));
            maxCrestLiftItem.ItemChanged += (sender, args) =>
            {
                MaxCrestLift = float.Parse(maxCrestLiftItem.Items[args.Index], CultureInfo.InvariantCulture);
                SaveRacerSetting("MaxCrestLift", maxCrestLiftItem.Items[args.Index]);
            };
            maxCrestLiftItem.SelectedIndex = Math.Max(0, maxCrestLiftItem.Items.IndexOf(SettingsMenuStore.GetFloat("MaxCrestLift", 0.8f).ToString("0.0", CultureInfo.InvariantCulture)));
            rivalPaceMenu.Add(maxCrestLiftItem);
            HookListTextPicker(maxCrestLiftItem);

            NativeCheckboxItem routeRadiusFarItem = new NativeCheckboxItem("Route Radius", "Measure the two-second route radius that sets the general speed reference. Off leaves only the near radius, which is the A/B: the near one alone reacts late on a fast approach.", RouteRadiusFar);
            routeRadiusFarItem.CheckboxChanged += (sender, args) =>
            {
                RouteRadiusFar = routeRadiusFarItem.Checked;
                SaveRacerSetting("RouteRadiusFar", RouteRadiusFar.ToString());
            };
            rivalPaceMenu.Add(routeRadiusFarItem);

            NativeListItem<string> slidRadiusLeadItem = new NativeListItem<string>("Slid Radius Lead (s)", "The lookahead window is one second long; this picks where it sits. 1.0 puts it right at the car - what it is standing on plus the next second; 2.0 puts it one to two seconds ahead, where the road is not yet under the wheels; 3.0 two to three. The tighter of this window and the anchored one sets the route speed.", SettingsRepair.OptionsFor("SlidRadiusLeadSeconds"));
            slidRadiusLeadItem.ItemChanged += (sender, args) =>
            {
                SlidRadiusLeadSeconds = float.Parse(slidRadiusLeadItem.Items[args.Index], CultureInfo.InvariantCulture);
                SaveRacerSetting("SlidRadiusLeadSeconds", slidRadiusLeadItem.Items[args.Index]);
            };
            slidRadiusLeadItem.SelectedIndex = Math.Max(0, slidRadiusLeadItem.Items.IndexOf(SettingsMenuStore.GetFloat("SlidRadiusLeadSeconds", SlidRadiusLeadSeconds).ToString("0.0", CultureInfo.InvariantCulture)));
            rivalPaceMenu.Add(slidRadiusLeadItem);
            HookListTextPicker(slidRadiusLeadItem);

            NativeListItem<string> hillEffectItem = new NativeListItem<string>("Slope Loss (%)", "Share of the tuned slope speed cut: 0% ignores slopes, 100% is the tuned cut, 200% doubles it. Pitch counts both ways.", SettingsRepair.OptionsFor("HillGripEffect"));
            hillEffectItem.ItemChanged += (sender, args) =>
            {
                HillGripEffect = int.Parse(hillEffectItem.Items[args.Index], CultureInfo.InvariantCulture) * 0.01f;
                SaveRacerSetting("HillGripEffect", hillEffectItem.Items[args.Index]);
            };
            hillEffectItem.SelectedIndex = Math.Max(0, hillEffectItem.Items.IndexOf(SettingsMenuStore.GetInt("HillGripEffect", 50).ToString(CultureInfo.InvariantCulture)));
            rivalPaceMenu.Add(hillEffectItem);
            HookListTextPicker(hillEffectItem);

            NativeListItem<string> overspeedItem = new NativeListItem<string>("Overspeed Correction", "Throttle lifted per 0.1 G of surplus when the car pulls harder than its wheels explain. Arms on a settled car above 30 mph on a straight.", SettingsRepair.OptionsFor("OverspeedCut"));
            overspeedItem.ItemChanged += (sender, args) =>
            {
                OverspeedCutPerTenthG = ParseOverspeedCut(overspeedItem.Items[args.Index]);
                SaveRacerSetting("OverspeedCut", overspeedItem.Items[args.Index]);
            };
            overspeedItem.SelectedIndex = Math.Max(0, overspeedItem.Items.IndexOf(OverspeedCutPerTenthG > 0f ? OverspeedCutPerTenthG.ToString("0.0", CultureInfo.InvariantCulture) : "Off"));
            rivalPaceMenu.Add(overspeedItem);
            HookListTextPicker(overspeedItem);

            NativeCheckboxItem tcsItem = new NativeCheckboxItem("TCS", "Cap AI throttle against a wheelspin target. Off lets AI throttle go unlimited - no traction control at all.", TcsEnabled);
            tcsItem.CheckboxChanged += (sender, args) =>
            {
                TcsEnabled = tcsItem.Checked;
                SaveRacerSetting("TcsEnabled", TcsEnabled.ToString());
            };
            rivalTractionMenu.Add(tcsItem);

            NativeListItem<string> tcsLimitItem = new NativeListItem<string>("TCS Wheelspin Limit (%)", "The wheelspin the AI throttles to, as a share of the peak-traction slip: 100% is the peak, 80% just under it.", SettingsRepair.OptionsFor("TcsSlipLimitPct"));
            tcsLimitItem.ItemChanged += (sender, args) =>
            {
                TcsSlipLimitPct = int.Parse(tcsLimitItem.Items[args.Index], CultureInfo.InvariantCulture);
                SaveRacerSetting("TcsSlipLimitPct", tcsLimitItem.Items[args.Index]);
            };
            tcsLimitItem.SelectedIndex = Math.Max(0, tcsLimitItem.Items.IndexOf(SettingsMenuStore.GetInt("TcsSlipLimitPct", TcsSlipLimitPct).ToString(CultureInfo.InvariantCulture)));
            rivalTractionMenu.Add(tcsLimitItem);
            HookListTextPicker(tcsLimitItem);

            NativeListItem<string> tcsSpanItem = new NativeListItem<string>("TCS Cut Softness (%)", "How far past the limit the cut spans before the throttle floor: the ceiling is the limit plus this share of the peak slip.", SettingsRepair.OptionsFor("TcsTaperSpanPct"));
            tcsSpanItem.ItemChanged += (sender, args) =>
            {
                TcsTaperSpanPct = int.Parse(tcsSpanItem.Items[args.Index], CultureInfo.InvariantCulture);
                SaveRacerSetting("TcsTaperSpanPct", tcsSpanItem.Items[args.Index]);
            };
            tcsSpanItem.SelectedIndex = Math.Max(0, tcsSpanItem.Items.IndexOf(SettingsMenuStore.GetInt("TcsTaperSpanPct", TcsTaperSpanPct).ToString(CultureInfo.InvariantCulture)));
            rivalTractionMenu.Add(tcsSpanItem);
            HookListTextPicker(tcsSpanItem);

            NativeCheckboxItem absItem = new NativeCheckboxItem("ABS", "Caps the brake to keep the fronts off lock: full pedal until front slip passes half a lock, then tapers, and cuts the brake entirely once a wheel locks. 15 mph and above; ABS <name> in the log when it bites.", AbsEnabled);
            absItem.CheckboxChanged += (sender, args) =>
            {
                AbsEnabled = absItem.Checked;
                SaveRacerSetting("AbsEnabled", AbsEnabled.ToString());
            };
            rivalTractionMenu.Add(absItem);

            NativeListItem<string> steerKDItem = new NativeListItem<string>("Steer Damping", "Yaw-rate damping in seconds. Lower is crisper; higher opposes rotation more.", SettingsRepair.OptionsFor("SteerDampingGain"));
            steerKDItem.ItemChanged += (sender, args) =>
            {
                SteerDampingGain = float.Parse(steerKDItem.Items[args.Index], CultureInfo.InvariantCulture);
                SaveRacerSetting("SteerDampingGain", steerKDItem.Items[args.Index]);
            };
            steerKDItem.SelectedIndex = Math.Max(0, steerKDItem.Items.IndexOf(SettingsMenuStore.GetFloat("SteerDampingGain", SteerDampingGain).ToString("0.00", CultureInfo.InvariantCulture)));
            rivalSteeringMenu.Add(steerKDItem);
            HookListTextPicker(steerKDItem);

            NativeListItem<string> damperCounterItem = new NativeListItem<string>("Damper Countersteer", "How far past neutral the damper may turn against the car's rotation, in degrees. 0 cancels the command and no more.", SettingsRepair.OptionsFor("DamperCountersteerMaxDeg"));
            damperCounterItem.ItemChanged += (sender, args) =>
            {
                DamperCountersteerMaxDeg = float.Parse(damperCounterItem.Items[args.Index], CultureInfo.InvariantCulture);
                SaveRacerSetting("DamperCountersteerMaxDeg", damperCounterItem.Items[args.Index]);
            };
            damperCounterItem.SelectedIndex = Math.Max(0, damperCounterItem.Items.IndexOf(SettingsMenuStore.GetFloat("DamperCountersteerMaxDeg", DamperCountersteerMaxDeg).ToString("0.00", CultureInfo.InvariantCulture)));
            rivalSteeringMenu.Add(damperCounterItem);
            HookListTextPicker(damperCounterItem);

            NativeListItem<string> peakSlipTargetItem = new NativeListItem<string>("Peak Slip Target", "How much of the outer front tyre's peak slip the guard lets it use before it cuts: 100 % aims at the peak, below that the car never reaches its grip, above that it slides. It is read on the outer wheel, the loaded one, while the inner runs past by design. The tolerance row adds absolute degrees on top.", SettingsRepair.OptionsFor("SteerCeilingFactor"));
            peakSlipTargetItem.ItemChanged += (sender, args) =>
            {
                PeakSlipTarget = float.Parse(peakSlipTargetItem.Items[args.Index], CultureInfo.InvariantCulture);
                SaveRacerSetting("SteerCeilingFactor", peakSlipTargetItem.Items[args.Index]);
            };
            peakSlipTargetItem.SelectedIndex = Math.Max(0, peakSlipTargetItem.Items.IndexOf(SettingsMenuStore.GetFloat("SteerCeilingFactor", PeakSlipTarget).ToString("0.00", CultureInfo.InvariantCulture)));
            rivalSteeringMenu.Add(peakSlipTargetItem);
            HookListTextPicker(peakSlipTargetItem);

            NativeListItem<string> peakSlipTargetFullThrottleItem = new NativeListItem<string>("Peak Slip Target (Full Throttle)", "The peak slip target the effective target blends to as the pedal comes on: at 10 % pedal and below the standard Peak Slip Target governs, at 90 % and above this row governs, smooth between. Lower it to give up turn-in under power for speed, raise it to keep the steering under power. The slow-corner allowance and the tolerance row stack on top unchanged.", SettingsRepair.OptionsFor("PeakSlipTargetFullThrottle"));
            peakSlipTargetFullThrottleItem.ItemChanged += (sender, args) =>
            {
                PeakSlipTargetFullThrottle = float.Parse(peakSlipTargetFullThrottleItem.Items[args.Index], CultureInfo.InvariantCulture);
                SaveRacerSetting("PeakSlipTargetFullThrottle", peakSlipTargetFullThrottleItem.Items[args.Index]);
            };
            peakSlipTargetFullThrottleItem.SelectedIndex = Math.Max(0, peakSlipTargetFullThrottleItem.Items.IndexOf(SettingsMenuStore.GetFloat("PeakSlipTargetFullThrottle", PeakSlipTargetFullThrottle).ToString("0.00", CultureInfo.InvariantCulture)));
            rivalSteeringMenu.Add(peakSlipTargetFullThrottleItem);
            HookListTextPicker(peakSlipTargetFullThrottleItem);

            NativeListItem<string> peakSlipToleranceItem = new NativeListItem<string>("Peak Slip Tolerance (°)", "Extra slip the guard allows on top of the target, in absolute degrees of that same outer front wheel: 0 cuts at the target, 2 lets the tyre run two degrees past it, 6 is past the point where the tyre's force is flat, i.e. no guard at all.", SettingsRepair.OptionsFor("PeakSlipToleranceDeg"));
            peakSlipToleranceItem.ItemChanged += (sender, args) =>
            {
                PeakSlipToleranceDeg = float.Parse(peakSlipToleranceItem.Items[args.Index], CultureInfo.InvariantCulture);
                SaveRacerSetting("PeakSlipToleranceDeg", peakSlipToleranceItem.Items[args.Index]);
            };
            peakSlipToleranceItem.SelectedIndex = Math.Max(0, peakSlipToleranceItem.Items.IndexOf(SettingsMenuStore.GetFloat("PeakSlipToleranceDeg", PeakSlipToleranceDeg).ToString("0.0", CultureInfo.InvariantCulture)));
            rivalSteeringMenu.Add(peakSlipToleranceItem);
            HookListTextPicker(peakSlipToleranceItem);

            NativeListItem<string> slipCutDepthItem = new NativeListItem<string>("Deepest Cut (%)", "How much of the wheel the guard may remove at the bottom of a slide: 60 leaves 40 %, which is where the tyre's force stops falling, so a deeper cut costs direction and buys no grip. 0 turns the cut off; 100 leaves nothing."
                , SettingsRepair.OptionsFor("SlipCutDepthPct"));
            slipCutDepthItem.ItemChanged += (sender, args) =>
            {
                SlipCutDepthPct = int.Parse(slipCutDepthItem.Items[args.Index], CultureInfo.InvariantCulture);
                SaveRacerSetting("SlipCutDepthPct", slipCutDepthItem.Items[args.Index]);
            };
            slipCutDepthItem.SelectedIndex = Math.Max(0, slipCutDepthItem.Items.IndexOf(SettingsMenuStore.GetInt("SlipCutDepthPct", SlipCutDepthPct).ToString(CultureInfo.InvariantCulture)));
            rivalSteeringMenu.Add(slipCutDepthItem);
            HookListTextPicker(slipCutDepthItem);

            NativeMenu rulesMenu = new NativeMenu("Race Rules", "Race Rules", "Rules that apply to every race: timing, damaged and dead cars, field pace, collision, nitrous and downforce.")
            {
                UseMouse = false,
                DisableControls = true,
                Alignment = Alignment.Right
            };

            NativeListItem<string> timeoutItem = new NativeListItem<string>("Timeout (s)", "Grace period after the first racer crosses the line.", SettingsRepair.OptionsFor("TimeoutSeconds"));
            timeoutItem.ItemChanged += (sender, args) => SaveRacerSetting("TimeoutSeconds", timeoutItem.Items[args.Index]);
            timeoutItem.SelectedIndex = Math.Max(0, timeoutItem.Items.IndexOf(SettingsMenuStore.GetInt("TimeoutSeconds", 30).ToString()));
            rulesMenu.Add(timeoutItem);
            HookListTextPicker(timeoutItem);

            NativeListItem<string> autofixItem = new NativeListItem<string>("Racer Autofix", "What the rivals' cars survive: Off takes damage like yours, Auto Repair rebuilds a body or engine below half, Invincible is proofs plus an instant repair.", EnumLabels<AutofixMode>());
            autofixItem.ItemChanged += (sender, args) => { Autofix = (AutofixMode)args.Index; SaveRacerSetting("AIRacerAutofix", Autofix.ToString()); };
            autofixItem.SelectedIndex = Math.Max(0, autofixItem.Items.IndexOf(EnumLabel(Autofix)));
            rulesMenu.Add(autofixItem);
            HookListTextPicker(autofixItem);

            NativeCheckboxItem dnfItem = new NativeCheckboxItem("Hide DNFs", "A dead-engine car is dropped under the track, frozen and invisible, and ignored by the AI. Off parks it on the shoulder.", DNFUnderTrack);
            dnfItem.CheckboxChanged += (sender, args) =>
            {
                DNFUnderTrack = dnfItem.Checked;
                SaveRacerSetting("DNFUnderTrack", DNFUnderTrack.ToString());
            };
            rulesMenu.Add(dnfItem);

            NativeListItem<string> rubberbandItem = new NativeListItem<string>("Rubberbanding (%)", "Packs the field: leaders slowed and laggards boosted by distance from the middle. 0 off, 100 max (0.66x leader, 1.33x last).", SettingsRepair.OptionsFor("Rubberbanding"));
            rubberbandItem.ItemChanged += (sender, args) =>
            {
                RubberbandingPct = int.Parse(rubberbandItem.Items[args.Index], CultureInfo.InvariantCulture);
                SaveRacerSetting("Rubberbanding", rubberbandItem.Items[args.Index]);
            };
            rubberbandItem.SelectedIndex = Math.Max(0, rubberbandItem.Items.IndexOf(SettingsMenuStore.GetInt("Rubberbanding", 100).ToString(CultureInfo.InvariantCulture)));
            rulesMenu.Add(rubberbandItem);
            HookListTextPicker(rubberbandItem);

            NativeListItem<string> rubberModeItem = new NativeListItem<string>("Rubberband Mode", "Natural = leaders are slowed only. Artificial = leaders are slowed and laggards get a torque boost.", Enum.GetNames(typeof(RubberbandMode)));
            rubberModeItem.ItemChanged += (sender, args) =>
            {
                CurrentRubberbandMode = (RubberbandMode)args.Index;
                SaveRacerSetting("RubberbandMode", CurrentRubberbandMode.ToString());
            };
            rubberModeItem.SelectedIndex = Math.Max(0, rubberModeItem.Items.IndexOf(SettingsMenuStore.Get("RubberbandMode", CurrentRubberbandMode.ToString())));
            rulesMenu.Add(rubberModeItem);
            HookListTextPicker(rubberModeItem);

            NativeCheckboxItem noCollisionItem = new NativeCheckboxItem("No Collision", "The racers do not detect each other and pass through each other. World collision is untouched.", NoCollision);
            noCollisionItem.CheckboxChanged += (sender, args) =>
            {
                NoCollision = noCollisionItem.Checked;
                SaveRacerSetting("NoCollision", NoCollision.ToString());
                ApplyNoCollision(NoCollision);
            };
            rulesMenu.Add(noCollisionItem);

            NativeCheckboxItem nitroItem = new NativeCheckboxItem("Nitrous", "A fresh nitrous bottle each lap. Rivals fire on straights; you fire manually.", NitrousEnabled);
            nitroItem.CheckboxChanged += (sender, args) =>
            {
                NitrousEnabled = nitroItem.Checked;
                SaveRacerSetting("NitrousEnabled", NitrousEnabled.ToString());
            };
            rulesMenu.Add(nitroItem);

            NativeCheckboxItem routeSpeedPointsItem = new NativeCheckboxItem("Route Speed Points", "On: inside the corner override, the track speed is the LOWER of the route term and a speedpoint term — one mark of the route-speed lattice every 40 nodes, each governed by the tightest radius since the last mark, seeded with the same ideal-speed law the route uses. The red lattice lines (debug) show the marks and their speeds. Off: the route term alone, nothing changes.", RouteSpeedPoints);
            routeSpeedPointsItem.CheckboxChanged += (sender, args) =>
            {
                RouteSpeedPoints = routeSpeedPointsItem.Checked;
                SaveRacerSetting("RouteSpeedPoints", RouteSpeedPoints.ToString());
            };
            rulesMenu.Add(routeSpeedPointsItem);

            NativeListItem<string> aiNitroItem = new NativeListItem<string>("AI Nitrous Power (%)", "The AI's bottle as a percentage of yours: 100 the same, 200 twice. Your own burn is unchanged.", AiNitroValues);

            aiNitroItem.SelectedIndex = Math.Max(0, aiNitroItem.Items.IndexOf(SettingsMenuStore.GetInt("AiNitroPct", AiNitroPct).ToString(CultureInfo.InvariantCulture)));
            AiNitroPct = int.Parse(aiNitroItem.Items[aiNitroItem.SelectedIndex], CultureInfo.InvariantCulture);
            aiNitroItem.ItemChanged += (sender, args) =>
            {
                if (args.Index < 0 || args.Index >= aiNitroItem.Items.Count) return;
                AiNitroPct = int.Parse(aiNitroItem.Items[args.Index], CultureInfo.InvariantCulture);
                SaveRacerSetting("AiNitroPct", AiNitroPct.ToString(CultureInfo.InvariantCulture));
            };
            rulesMenu.Add(aiNitroItem);
            HookListTextPicker(aiNitroItem);

            AddDebugCheckbox(rulesMenu, Options.HighDownforceOnline, "Online Downforce Curve", "For downforce >100, use the full online scaling; off = fall back to the 0.3 singleplayer default.");

            NativeMenu interfaceMenu = new NativeMenu("Interface", "Interface", "What the mod shows you, and the free camera.")
            {
                UseMouse = false,
                DisableControls = true,
                Alignment = Alignment.Right
            };

            NativeListItem<string> tipRateItem = new NativeListItem<string>("Racing Tips", "How often a tip is shown when you pass an apex. The tips themselves are in Settings\\tips.txt.", EnumLabels<TipFrequency>());
            tipRateItem.ItemChanged += (sender, args) =>
            {
                TipRate = (TipFrequency)args.Index;
                SaveRacerSetting("TipRate", TipRate.ToString());
            };
            tipRateItem.SelectedIndex = Math.Max(0, tipRateItem.Items.IndexOf(EnumLabel(TipRate)));
            interfaceMenu.Add(tipRateItem);
            HookListTextPicker(tipRateItem);

            AddDebugCheckbox(interfaceMenu, Options.ShowCheckpoints, "Show Corner Checkpoints", "Draw a marker at every corner apex so you can see where the track goes.");
            AddDebugCheckbox(interfaceMenu, Options.ShowEdgeChevrons, "Show Edge Chevrons", "Draw small blue chevrons along both track edges so you can read the track limits.");
            AddDebugCheckbox(interfaceMenu, Options.ShowLeaderboard, "Show Leaderboard", "Show the race leaderboard on screen, even when you are not on the grid.");
            AddDebugCheckbox(interfaceMenu, Options.ShowDriverNames, "Show Driver Names", "The leaderboard names the driver instead of the car: the rival's name, the player's own for their row. Off shows the car model only.");
            AddDebugCheckbox(interfaceMenu, Options.ShowAiLapTimes, "Show Rival Lap Times", "Announce each AI lap time as it crosses the line. One per racer per lap, so a full grid is a lot of them.");

            NativeCheckboxItem stagedSpawnsItem = new NativeCheckboxItem("Show Track & Grid Rows", "Load Track and Build Grid in the Race menu. Off and not changeable.", false);
            stagedSpawnsItem.Enabled = false;
            stagedSpawnsItem.CheckboxChanged += (sender, args) =>
            {
                StagedSpawns = stagedSpawnsItem.Checked;
                SaveRacerSetting("StagedSpawns", StagedSpawns.ToString());
                if (StagedSpawns)
                {
                    if (!_raceMenu.Items.Contains(instanceTrackItem)) _raceMenu.Add(Math.Min(spawnTrackSlot, _raceMenu.Items.Count), instanceTrackItem);
                    if (!_raceMenu.Items.Contains(instanceGridItem)) _raceMenu.Add(Math.Min(spawnGridSlot, _raceMenu.Items.Count), instanceGridItem);
                }
                else
                {
                    if (_raceMenu.Items.Contains(instanceTrackItem)) _raceMenu.Remove(instanceTrackItem);
                    if (_raceMenu.Items.Contains(instanceGridItem)) _raceMenu.Remove(instanceGridItem);
                }
            };
            interfaceMenu.Add(stagedSpawnsItem);

            NativeItem freecamItem = new NativeItem("Freecam", "Toggle the ARS free camera.");
            freecamItem.Activated += (sender, args) =>
            {
                interfaceMenu.Visible = false;
                _freeCam.Toggle();
            };
            interfaceMenu.Add(freecamItem);

            NativeMenu controlsMenu = new NativeMenu("Controls", "Controls", "The keys that open the ARS menu.")
            {
                UseMouse = false,
                DisableControls = true,
                Alignment = Alignment.Right
            };

            NativeCheckboxItem hotkeysItem = new NativeCheckboxItem("Hotkeys", "Allow the configured virtual-key chord to open the ARS menu. The ars cheat remains available.", HotkeysEnabled);
            hotkeysItem.CheckboxChanged += (sender, args) =>
            {
                HotkeysEnabled = hotkeysItem.Checked;
                SaveRacerSetting("Hotkeys", HotkeysEnabled.ToString());
            };
            controlsMenu.Add(hotkeysItem);

            NativeListItem<string> menuModifierItem = new NativeListItem<string>("Menu Modifier", "First key of the ARS menu chord (Windows virtual-key code).", MenuHotkeyKeys.Select(MenuHotkeyLabel).ToArray());
            menuModifierItem.ItemChanged += (sender, args) =>
            {
                if (args.Index < 0 || args.Index >= MenuHotkeyKeys.Length) return;
                MenuModifierKey = MenuHotkeyKeys[args.Index];
                SettingsMenuStore.Set("MenuModifierKey", (int)MenuModifierKey);
            };
            menuModifierItem.SelectedIndex = Math.Max(0, Array.IndexOf(MenuHotkeyKeys, MenuModifierKey));
            controlsMenu.Add(menuModifierItem);
            HookListTextPicker(menuModifierItem);

            NativeListItem<string> menuKeyItem = new NativeListItem<string>("Menu Key", "Second key of the ARS menu chord (Windows virtual-key code).", MenuHotkeyKeys.Select(MenuHotkeyLabel).ToArray());
            menuKeyItem.ItemChanged += (sender, args) =>
            {
                if (args.Index < 0 || args.Index >= MenuHotkeyKeys.Length) return;
                MenuKey = MenuHotkeyKeys[args.Index];
                SettingsMenuStore.Set("MenuKey", (int)MenuKey);
            };
            menuKeyItem.SelectedIndex = Math.Max(0, Array.IndexOf(MenuHotkeyKeys, MenuKey));
            controlsMenu.Add(menuKeyItem);
            HookListTextPicker(menuKeyItem);

            NativeMenu debugMenu = new NativeMenu("Debug", "Debug", "Developer visuals, lane experiments and logging.")
            {
                UseMouse = false,
                DisableControls = true,
                Alignment = Alignment.Right
            };
            AddDebugCheckbox(debugMenu, Options.ShowInputs, "Show Pedal Trail", "Draw the focus car's input trail: one chevron per metre, coloured green to red by pedal input, holding the last 40 m.");
            AddDebugCheckbox(debugMenu, Options.ShowTrackAnalysis, "Show Track Analysis", "Draw the focus car's speed above its roof, then its steer-angle fan, the corner entrance/apex/exit lines, the lane aim lines 40 nodes ahead, and a sphere per shaped node along the lane-shape corridor.");
            AddDebugCheckbox(debugMenu, Options.ShowRivalry, "Show Rivalry", "Draw the two rival walls from the car's node to one second ahead: red while a rival holds one in, blue once released, plus a line from the car to each far end.");
            AddDebugCheckbox(debugMenu, Options.ShowBumps, "Show Bumps", "Mark every lip the route scan found with a cyan tick and a line across the road.");
            AddDebugCheckbox(debugMenu, Options.ShowWheelSlip, "Show Wheel Slip", "Draw a sphere over each wheel of the focus car, coloured by side-slip: white at rest, green at the peak, red where grip goes flat.");
            AddDebugCheckbox(debugMenu, Options.ShowFrontSlip, "Show Front Slip", "Read the focus AI car's outer front slip against what the guard allows, in the subtitle: a heading, then the ratio (1.0 sits on the allowance), the speed, and the wheel ceiling in degrees. The same line whichever slip source is on.");
            AddDebugCheckbox(debugMenu, Options.LockLaneCentre, "Lock Lane Centre (test)", "Force every racer's lane target to a fixed near-centre offset, overriding the corner, avoidance and wall systems.");
            AddDebugCheckbox(debugMenu, Options.ShowSpeedPointLines, "Show Speed Points", "Draw the route-speed lattice (Phase 1 of the speedpoint return): one red line across the road every 40 nodes, red label above it with the route-speed law's speed for the focus car at that node. The lines show where the lattice falls relative to corners — a point sitting mid-apex is the phase artefact made visible, which is the thing Phase 2 will test.");
            AddDebugCheckbox(debugMenu, Options.ShowGsProjection, "Show Gs Projection", "Draw the focus car's constant-acceleration path from its roof: a line to 0.5 s and another from there to 1 s; the bend is the acceleration. One colour for both, decided where the path is measured: green fading to white as the Gs lane throttle floor lets go (green at the inside edge, white at the centre), red when the path leaves the road and runs further out than the car (or drifts out with the car still on it), yellow when it leaves the road but cuts inside the car, blue otherwise. The one-second end carries the projection cut in mph: red while it is bleeding, yellow once it has bled and stopped. The subtitle carries the slide angle as a share of the tyre's peak slip at this speed, as a bare percentage: red while the gate is open, blue while it is closed. The gate also needs the wheel pointing into the slide, so a countersteering car reads closed.");
            AddDebugCheckbox(debugMenu, Options.ShowGLine, "Show G Line", "Draw a line from your own car's roof along the horizontal acceleration it pulls, one metre per G, with a cross at the tail. Your car only.");
            AddDebugCheckbox(debugMenu, Options.ShowRouteRadius, "Show Route Radius", "Draw the three nodes the route radius is measured from: the car's own, the near sample and the far one at speed/grip and twice that ahead.");
            AddDebugCheckbox(debugMenu, Options.ShowTrLateral, "Show TRlateral", "The tyre's peak slide angle at this speed, drawn on the focus car: a line per side along the car from the rear to the front tip, and from that tip a line of the same length opening back at the angle (LateralTractionCurveDegrees / (1 + 0.1·v)) — the horn opens wide when the car is slow and closes onto the body line at speed. A second horn per side (red) opens at the car's live slide angle, so the pair shows the tyre's limit (yellow) against where the car actually sits (red).");
            AddDebugCheckbox(debugMenu, Options.ShowCurveRadius, "Show Curve %", "The focus car's own path radius against the track's radius under it, as a bare percentage in the subtitle: over 100 the car is running wider than the track asks, under 100 it is holding or tightening. The path radius is a 2D circle through the car and its own projections at half a second and one second; the track radius is the sweep radius at the car's node.");

            NativeListItem<string> logLevelItem = new NativeListItem<string>("Log Level", "Write this importance and higher to Log.log. Nothing is forced past the level, so Error keeps only errors.", EnumLabels<LogImportance>());
            logLevelItem.ItemChanged += (sender, args) =>
            {
                LogLevel = ParseEnum(logLevelItem.Items[args.Index], LogLevel);
                SaveRacerSetting("LogLevel", LogLevel.ToString());
            };
            logLevelItem.SelectedIndex = Math.Max(0, logLevelItem.Items.IndexOf(EnumLabel(LogLevel)));
            debugMenu.Add(logLevelItem);
            HookListTextPicker(logLevelItem);

            if (!StagedSpawns)
            {
                _raceMenu.Remove(instanceTrackItem);
                _raceMenu.Remove(instanceGridItem);
            }

            _raceMenu.Add(endItem);

            NativeMenu developmentMenu = new NativeMenu("Development", "Development", "Test-only levers, for probing one car on track.")
            {
                UseMouse = false,
                DisableControls = true,
                Alignment = Alignment.Right
            };

            NativeCheckboxItem steerTraceItem = new NativeCheckboxItem("Steer Trace", "Log the steering ask, the axis, the yaw and the front slip every tick, for your own car only. For measuring the loop delay: leave it off unless you are chasing one, because it writes about thirty lines a second.", SteerTrace);
            steerTraceItem.CheckboxChanged += (sender, args) =>
            {
                SteerTrace = steerTraceItem.Checked;
                DevelopmentMenuStore.Set("SteerTrace", SteerTrace.ToString());
            };
            developmentMenu.Add(steerTraceItem);

            NativeCheckboxItem brakeLearnNotifyItem = new NativeCheckboxItem("Brake Ramp Notify", "Show each brake-ramp adjustment as it is logged. The log always receives it; this only controls the notice.", BrakeLearningNotify);
            brakeLearnNotifyItem.CheckboxChanged += (sender, args) =>
            {
                BrakeLearningNotify = brakeLearnNotifyItem.Checked;
                DevelopmentMenuStore.Set("BrakeLearningNotify", BrakeLearningNotify.ToString());
            };
            developmentMenu.Add(brakeLearnNotifyItem);

            NativeCheckboxItem cornerSpeedNotifyItem = new NativeCheckboxItem("Corner Speed Learn Notify", "Announce every corner-speed verdict: corner, reason, before and after. It fires once per corner pass.", CornerSpeedLearnNotify);
            cornerSpeedNotifyItem.CheckboxChanged += (sender, args) =>
            {
                CornerSpeedLearnNotify = cornerSpeedNotifyItem.Checked;
                DevelopmentMenuStore.Set("CornerSpeedLearnNotify", CornerSpeedLearnNotify.ToString());
            };
            developmentMenu.Add(cornerSpeedNotifyItem);

            NativeCheckboxItem laneErrorItem = new NativeCheckboxItem("Lane Error Telemetry", "Parked: measures each car's distance from the shaped lane it follows, per node, and announces the average once the corner's exit is behind it. Costs a dot product per node, so it is off unless needed.");
            laneErrorItem.Checked = ARS.LaneErrorTelemetry;
            laneErrorItem.CheckboxChanged += (sender, args) =>
            {
                ARS.LaneErrorTelemetry = laneErrorItem.Checked;
                DevelopmentMenuStore.Set("LaneErrorTelemetry", ARS.LaneErrorTelemetry.ToString());
            };
            developmentMenu.Add(laneErrorItem);

            NativeCheckboxItem slipSourceItem = new NativeCheckboxItem("Slip From Memory", "On reads the front tyres' side slip from the wheel memory and reports how much of its peak the inner tyre is using; off derives the demand from the inner wheel's radius against the grip the car has. Two different laws on the same scale, not two sensors for one: switching changes the behaviour, not just the source.", SlipFromMemory);
            slipSourceItem.CheckboxChanged += (sender, args) =>
            {
                SlipFromMemory = slipSourceItem.Checked;
                DevelopmentMenuStore.Set("SlipFromMemory", SlipFromMemory.ToString());
            };
            developmentMenu.Add(slipSourceItem);

            AddDebugCheckbox(developmentMenu, Options.ShowThrottleReason, "Show Throttle Reason",
                "Centre of the screen, top: why the throttle is not at full, with the plan's own numbers, and the one line a second in the log.");
            AddDebugCheckbox(developmentMenu, Options.ShowSlideAngle, "Show Slide Angle", "The focus car's slide angle in the subtitle, averaged live over the last half second of frames: signed, the sign being which side the car is sliding to, and not filtered for the car's direction of turn.");

            AddSub(_arsMenu, _raceMenu);
            AddSub(_arsMenu, rivalsMenu);
            AddSub(_arsMenu, rulesMenu);
            AddSub(_arsMenu, interfaceMenu);
            AddSub(_arsMenu, controlsMenu);
            AddSub(_arsMenu, debugMenu);
            NativeSubmenuItem developmentEntry = AddSub(_arsMenu, developmentMenu);

            developmentEntry.Enabled = false;
            _arsMenu.Shown += (sender, args) => developmentEntry.Enabled = RaceIsRunning && Racers.Count == 1;
            AddSub(_arsMenu, creatorMenu);

            int trails = ApplyMenuTrails(_arsMenu, _arsMenu.Subtitle);
            Log(LogImportance.Info, "Menu built: " + _menuParents.Count + " submenus, " + trails + " trails");
            _arsMenu.Add(resetItem);

            _menuPool.Add(_arsMenu);
            _menuPool.Add(_raceMenu);
            _menuPool.Add(piSettingsMenu);
            _menuPool.Add(rivalsMenu);
            _menuPool.Add(rivalPaceMenu);
            _menuPool.Add(rivalTractionMenu);
            _menuPool.Add(rivalSteeringMenu);
            _menuPool.Add(rulesMenu);
            _menuPool.Add(interfaceMenu);
            _menuPool.Add(controlsMenu);
            _menuPool.Add(debugMenu);
            _menuPool.Add(developmentMenu);
            _menuPool.Add(creatorMenu);
        }
        void SaveRacerSetting(string key, string value)
        {
            SettingsMenuStore.Set(key, value);
        }
        void AddDebugCheckbox(NativeMenu menu, Options option, string title, string description, Action<bool> onChanged = null, MenuSettings store = null)
        {
            NativeCheckboxItem checkbox = new NativeCheckboxItem(title, description, DebugToggles[option]);
            checkbox.CheckboxChanged += (sender, args) =>
            {
                DebugToggles[option] = checkbox.Checked;
                if (store != null) store.Set(option.ToString(), checkbox.Checked.ToString());
                else SaveDevToggle(option, checkbox.Checked);
                onChanged?.Invoke(checkbox.Checked);
            };
            menu.Add(checkbox);
        }
        void SaveDevToggle(Options option, bool value)
        {
            DebugMenuStore.Set(option.ToString(), value.ToString());
        }

        void HookListTextPicker(NativeListItem<string> item)
        {
            item.Activated += (sender, args) =>
            {
                string typed = Game.GetUserInput(64);
                if (string.IsNullOrEmpty(typed)) return;
                int match = item.Items.FindIndex(s => s.IndexOf(typed, StringComparison.OrdinalIgnoreCase) >= 0);
                if (match < 0)
                {
                    UI.Notify("~r~[ARS]:~w~ No list item contains '" + typed + "'.");
                    return;
                }
                if (match == item.SelectedIndex) return;
                item.SelectedIndex = match;
            };
        }

        public void InstanceTrack()
        {
            CleanRacers();
            _gridInstanced = false;

            string trackPath = _selectedTrackPath;
            if (trackPath == null)
            {
                if (_trackListPaths.Count == 0)
                {
                    UI.Notify("~r~No tracks found.~w~ Put track files in the Tracks folder.");
                    return;
                }
                trackPath = _trackListPaths[0];
            }

            bool loaded = TrackLoader.LoadTrack(this, TrackLoader.LoadTrackFile(trackPath));

            if (!_freeCam.IsActive) Function.Call(Hash.DO_SCREEN_FADE_IN, 500);

            if (!loaded)
            {
                _trackInstanced = false;
                return;
            }

            _trackInstanced = true;
            Log(LogImportance.Info, "Track instanced");
        }

        const float CornerBlipScale = 0.7f;
        readonly List<Blip> _cornerBlips = new List<Blip>();
        string _cornerBlipTrackPath;

        void RefreshCornerBlips()
        {
            if (!RaceIsRunning || !DebugToggles[Options.ShowCheckpoints] || ARS.Corners.Count == 0 || ARS.TrackPoints.Count == 0)
            {
                ClearCornerBlips();
                return;
            }
            if (_cornerBlipTrackPath == _selectedTrackPath && _cornerBlips.Count == ARS.Corners.Count) return;
            ClearCornerBlips();
            foreach (CornerPoint corner in ARS.Corners)
            {
                int node = corner.Node;
                if (node < 0 || node >= ARS.TrackPoints.Count) continue;
                Blip blip = World.CreateBlip(ARS.TrackPoints[node].Position);
                if (blip == null || !blip.Exists()) continue;
                blip.Sprite = BlipSprite.Standard;
                blip.Color = BlipColor.Yellow;
                blip.Scale = CornerBlipScale;
                blip.IsShortRange = false;
                _cornerBlips.Add(blip);
            }
            _cornerBlipTrackPath = _selectedTrackPath;
            Log(LogImportance.Info, "Corner blips: " + _cornerBlips.Count + " on the minimap.");
        }

        void ClearCornerBlips()
        {
            if (_cornerBlips.Count > 0) Log(LogImportance.Info, "Corner blips cleared (" + _cornerBlips.Count + ").");
            foreach (Blip blip in _cornerBlips) if (blip != null && blip.Exists()) blip.Remove();
            _cornerBlips.Clear();
            _cornerBlipTrackPath = null;
        }

        const int ImmersiveOpponents = 6;
        const int ImmersivePaceDeviation = 4;
        bool _immersiveJoin;
        bool _usingImmersiveFleet;
        List<string> _immersivePool;
        Dictionary<string, float> _immersivePace;
        List<string> _stashedPool;
        Dictionary<string, float> _stashedPace;

        void EnsureImmersiveFleet()
        {
            if (_immersivePool != null) return;
            string roster = VehicleCatalog.SelectedRosterFile;
            try
            {
                VehicleCatalog.SelectRosterFile("cars.txt");
                _immersivePool = new List<string>();
                VehicleCatalog.FillPool(_immersivePool);
                Dictionary<string, float> grip = new Dictionary<string, float>(StringComparer.OrdinalIgnoreCase);
                Dictionary<string, float> top = new Dictionary<string, float>(StringComparer.OrdinalIgnoreCase);
                Dictionary<string, float> accel = new Dictionary<string, float>(StringComparer.OrdinalIgnoreCase);
                Dictionary<string, bool> electric = new Dictionary<string, bool>(StringComparer.OrdinalIgnoreCase);
                Dictionary<string, string> names = new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase);
                VehicleCatalog.BuildPowerCache(_immersivePool, grip, top, accel, electric, names, BlacklistedVehicleClasses, text => Log(LogImportance.Info, text));
                _immersivePace = new Dictionary<string, float>(StringComparer.OrdinalIgnoreCase);
                foreach (var entry in grip)
                {
                    float mph, raw;
                    if (!top.TryGetValue(entry.Key, out mph)) continue;
                    accel.TryGetValue(entry.Key, out raw);
                    bool ev = false;
                    electric.TryGetValue(entry.Key, out ev);
                    float pace = ComputePaceIndex(mph, entry.Value, raw, ev);
                    if (float.IsNaN(pace) || float.IsInfinity(pace)) continue;
                    _immersivePace[entry.Key] = pace;
                }
                Log(LogImportance.Info, "Immersive fleet: " + _immersivePool.Count + " cars from cars.txt, " + _immersivePace.Count + " paced.");
            }
            finally
            {
                VehicleCatalog.SelectRosterFile(roster);
            }
        }

        void EnterImmersiveFleet()
        {
            EnsureImmersiveFleet();
            _stashedPool = _vehiclePool;
            _stashedPace = ModelPaceIndexCache;
            _vehiclePool = _immersivePool;
            ModelPaceIndexCache = _immersivePace;
            _usingImmersiveFleet = true;
        }

        void LeaveImmersiveFleet()
        {
            if (!_usingImmersiveFleet) return;
            _vehiclePool = _stashedPool;
            ModelPaceIndexCache = _stashedPace;
            _usingImmersiveFleet = false;
            _immersiveJoin = false;
        }

        public void InstanceGrid()
        {
            PaceMode menuPaceMode = CurrentPaceMode;
            int menuDeviation = PaceDeviationLimit;
            int menuOpponents = _intendedOpponents;
            if (_immersiveJoin)
            {
                EnterImmersiveFleet();
                CurrentPaceMode = PaceMode.RelativeToMine;
                PaceDeviationLimit = ImmersivePaceDeviation;
                _intendedOpponents = ImmersiveOpponents;
                Log(LogImportance.Info, "Immersive join: relative PI, +/- " + ImmersivePaceDeviation + ", " + (ImmersiveOpponents + 1) + " cars, the whole fleet.");
            }
            try
            {
            if (!_trackInstanced)
            {
                UI.Notify("~r~Instance a track first.");
                return;
            }

            if (!_freeCam.IsActive) Function.Call(Hash.DO_SCREEN_FADE_OUT, 200);

            CleanRacers();

            ResolvePaceTargetForGrid();

            Log(LogImportance.Info, "Grid: ranking " + _vehiclePool.Count + " pool files, target " + _resolvedPaceTarget.ToString(CultureInfo.InvariantCulture));

            TrackLoader.BuildGridSlots(RouteNodes, NodeHalfWidths, IsPointToPoint, _intendedOpponents + 1, GridPositions);
            int gridSize = Math.Min(_intendedOpponents, Math.Max(0, GridSlotsAvailable - 1));
            if (gridSize != _intendedOpponents) Log(LogImportance.Info, "Grid: the track only yielded " + GridSlotsAvailable + " slots, so " + _intendedOpponents + " was capped to " + gridSize);
            GridFill fill = SelectGridCandidateModels(gridSize);
            LoadGrid(gridSize);

            if (Racers.Count == 0 && _intendedOpponents > 0)
            {

                if (fill == GridFill.NoneInBand)
                    UI.Notify("~o~No car within " + PaceDeviationLimit + " PI of " + Math.Round(_resolvedPaceTarget) + ": nothing to build a grid from. Widen Max PI Deviation, or pick a PI target the pool can reach.");
                else if (fill == GridFill.NoPaceIndex)
                    UI.Notify("~o~No pace index for any car in the pool: check the Vehicles folder.");
                else
                    UI.Notify("~o~The grid came back empty.");

                Log(LogImportance.Error, "Empty grid: intended " + _intendedOpponents + " opponent(s), gridSize " + gridSize + ", " + _cachedCandidates.Count + " candidate(s), fill " + fill + ", " + GridSlotsAvailable + " slot(s), pool " + _vehiclePool.Count + ", indexed " + ModelPaceIndexCache.Count + ".");

                foreach (Prop p in StartLineFlares) if (CanWeUse(p)) p.Delete();
                StartLineFlares.Clear();
                foreach (Prop p in AutoGeneratedProps) if (CanWeUse(p)) p.Delete();
                AutoGeneratedProps.Clear();
                foreach (Prop p in CustomProps) if (CanWeUse(p)) p.Delete();
                CustomProps.Clear();
                _gridInstanced = false;
                _trackInstanced = false;
                if (!_freeCam.IsActive) Function.Call(Hash.DO_SCREEN_FADE_IN, 500);
                return;
            }

            PlaceCars();

            _gridInstanced = true;
            Log(LogImportance.Info, "Grid instanced (" + Racers.Count + " AI cars)");
            if (!_freeCam.IsActive) Function.Call(Hash.DO_SCREEN_FADE_IN, 500);
            }
            finally
            {
                if (_immersiveJoin)
                {
                    CurrentPaceMode = menuPaceMode;
                    PaceDeviationLimit = menuDeviation;
                    _intendedOpponents = menuOpponents;
                    LeaveImmersiveFleet();
                }
            }
        }

        void ResolvePaceTargetForGrid()
        {
            _resolvedPaceTarget = PowerTargetScale;
            if (CurrentPaceMode == PaceMode.RelativeToMine)
            {
                if (TryComputePlayerCarPaceIndex(out float playerPace)) { _lastKnownPlayerPace = playerPace; _resolvedPaceTarget = playerPace + PaceOffsetScale; }
                else if (!float.IsNaN(_lastKnownPlayerPace)) { _resolvedPaceTarget = _lastKnownPlayerPace + PaceOffsetScale; UI.Notify("~o~No vehicle to read a performance index from - using your last car's PI."); }
                else UI.Notify("~o~No vehicle to read a performance index from - using the fixed PI Target.");
            }
        }

        bool PreflightStartRace(out string reason)
        {
            reason = null;

            Log(LogImportance.Info, "Preflight: paceMode=" + CurrentPaceMode + " participating=" + PlayerParticipating
                + " inCar=" + (Game.Player.Character.CurrentVehicle != null)
                + " canReadPace=" + TryComputePlayerCarPaceIndex(out float _)
                + " lastKnown=" + _lastKnownPlayerPace);

            string unsupported = VehicleMemory.UnsupportedBuildReason();
            if (unsupported != null) { reason = unsupported; return false; }

            string trackPath = _selectedTrackPath;
            if (trackPath == null)
            {
                if (_trackListPaths.Count == 0) { reason = "No tracks found. Put track files in the Tracks folder."; return false; }
                trackPath = _trackListPaths[0];
            }

            XmlDocument file = TrackLoader.LoadTrackFile(trackPath);
            if (file == null) { reason = "That track file could not be read."; return false; }

            XmlNode data = file.SelectSingleNode("Data");
            int routePoints = data == null ? 0 : data.SelectNodes("Route/Point").Count;
            // a V2 file stores anchors, not points: its lattice is derived at load, so the
            // guard reads the anchor count and stays honest about what it is counting
            int anchors = data == null ? 0 : data.SelectNodes("Route/Anchor").Count;
            if (anchors > 0) routePoints = anchors * BiarcGenerator.MinNodes;
            if (routePoints < 6)
            {
                reason = "That track has " + routePoints + " route nodes; six are needed before a car can be placed on it.";
                return false;
            }

            if (CurrentPaceMode == PaceMode.RelativeToMine && !TryComputePlayerCarPaceIndex(out float _))
            {
                reason = "Pace Mode is Relative, and you are not in a car: get in one, or pick a fixed PI target.";
                return false;
            }

            if (_intendedOpponents > 0)
            {
                ResolvePaceTargetForGrid();
                SelectGridCandidateModels(_intendedOpponents + 1);
                if (_cachedCandidates.Count == 0)
                {
                    reason = PaceDeviationLimit > 0
                        ? "No car within " + PaceDeviationLimit + " PI of " + Math.Round(_resolvedPaceTarget) + ". Widen Max PI Deviation, or pick a PI target the pool can reach."
                        : "No car in the pool carries a pace index.";
                    return false;
                }
            }
            return true;
        }

        public void StartRaceFromMenu()
        {

            string refusal;
            if (!PreflightStartRace(out refusal))
            {
                UI.Notify("~o~" + refusal);
                Log(LogImportance.Error, "Start Race refused: " + refusal);
                return;
            }

            InstanceTrack();
            if (!_trackInstanced) return;
            InstanceGrid();
            if (!_gridInstanced) return;
            StartRace();
        }

        public void ResetToTrack()
        {
            if (!RaceIsRunning) { UI.Notify("~r~Reset to track:~w~ only while a race is running."); return; }
            Vehicle car = Game.Player.Character.CurrentVehicle;
            if (car == null || !car.Exists()) { UI.Notify("~r~Reset to track:~w~ you must be in a vehicle."); return; }
            if (TrackPoints.Count == 0) { UI.Notify("~r~Reset to track:~w~ no track loaded."); return; }
            TrackPoint nearest = TrackPoints[0];
            float best = float.MaxValue;
            foreach (TrackPoint point in TrackPoints)
            {
                float distance = point.Position.DistanceTo(car.Position);
                if (distance >= best) continue;
                best = distance;
                nearest = point;
            }
            Vector3 direction = new Vector3(nearest.Direction.X, nearest.Direction.Y, 0f);
            if (direction == Vector3.Zero) direction = Vector3.WorldNorth;
            direction.Normalize();
            Vector3 right = Vector3.Cross(direction, Vector3.WorldUp);
            float side = ARS.SignedLaneOffset(car.Position, nearest.Position, nearest.Direction) >= 0f ? 1f : -1f;
            car.Position = nearest.Position + right * (nearest.TrackHalfWidth * side) + new Vector3(0f, 0f, 0.5f);
            car.Heading = direction.ToHeading();
            car.Velocity = direction * MphToMps(10f);
        }

        void SelectTrackInMenu(string path)
        {
            if (_trackListItem == null || _trackListPaths.Count == 0 || string.IsNullOrEmpty(path)) return;
            int idx = _trackListPaths.IndexOf(path);
            if (idx < 0) return;
            _trackListItem.SelectedIndex = idx;
            _selectedTrackPath = path;
        }

        void RefreshTrackList()
        {
            if (_trackListItem == null) return;

            string chosen = _selectedTrackPath;
            string keepVisible = chosen != null ? System.IO.Path.GetFileNameWithoutExtension(chosen) : null;

            List<string> sorted = new List<string>(_trackTags.Keys);
            sorted.Sort(StringComparer.OrdinalIgnoreCase);

            _trackListPaths.Clear();
            for (int i = 0; i < sorted.Count; i++) _trackListPaths.Add(sorted[i]);

            List<string> names = new List<string>();
            foreach (string path in sorted)
                names.Add(System.IO.Path.GetFileNameWithoutExtension(path));

            if (_trackListItem.Items.Count > 0) _trackListItem.SelectedIndex = 0;
            _trackListItem.Items = names;

            int idx = -1;
            if (keepVisible != null) idx = _trackListItem.Items.IndexOf(keepVisible);
            if (idx < 0 && keepVisible == null)
            {
                for (int i = 0; i < _trackListItem.Items.Count; i++)
                {
                    if (string.Equals(_trackListItem.Items[i], "Figureight", StringComparison.OrdinalIgnoreCase))
                    {
                        idx = i;
                        break;
                    }
                }
            }
            if (_trackListItem.Items.Count > 0) _trackListItem.SelectedIndex = idx >= 0 ? idx : 0;

            if (_trackListPaths.Count > 0)
                _selectedTrackPath = _trackListPaths[_trackListItem.SelectedIndex];
            else
                _selectedTrackPath = null;
        }

        void RefreshPowerControls()
        {
            if (_powerTargetItem == null) return;

            float min = float.MaxValue;
            float max = float.MinValue;
            foreach (float pace in ModelPaceIndexCache.Values)
            {
                if (float.IsNaN(pace) || float.IsInfinity(pace)) continue;
                if (pace < min) min = pace;
                if (pace > max) max = pace;
            }
            if (min == float.MaxValue) { min = 0f; max = 1f; }

            bool targetStored = RaceMenuStore.TryGetFloat("PaceTarget", out float storedTarget) && !float.IsNaN(storedTarget);
            if (targetStored) PowerTargetScale = RoundToNearestEven(Clamp(storedTarget, min, max));
            PowerTargetScale = RoundToNearestEven(Clamp(PowerTargetScale, min, max));

            _powerTargetValues.Clear();
            AddPaceIndexValues(_powerTargetValues, min, max, 2.0f);

            if (_powerTargetValues.Count == 0) _powerTargetValues.Add(RoundToNearestEven(Clamp(PowerTargetScale, min, max)));
            Log(LogImportance.Info, "Pace span " + min.ToString("0.0") + ".." + max.ToString("0.0") + " over " + ModelPaceIndexCache.Count + " models, " + _powerTargetValues.Count + " PI Target value(s).");

            _powerTargetItem.Items.Clear();
            foreach (float value in _powerTargetValues) _powerTargetItem.Items.Add(value.ToString("0"));
            _powerTargetItem.SelectedIndex = !targetStored ? _powerTargetValues.Count / 2 : FindNearestValueIndex(_powerTargetValues, PowerTargetScale);
            if (_powerTargetValues.Count > 0) PowerTargetScale = _powerTargetValues[_powerTargetItem.SelectedIndex];
            _resolvedPaceTarget = PowerTargetScale;

            if (_paceOffsetValues.Count > 0) _paceOffsetItem.SelectedIndex = FindNearestValueIndex(_paceOffsetValues, PaceOffsetScale);
            _paceModeItem.SelectedIndex = Math.Max(0, _paceModeItem.Items.IndexOf(EnumLabel(CurrentPaceMode)));
            RaceMenuStore.Migrate("PaceTarget", PowerTargetScale.ToString(CultureInfo.InvariantCulture));
            RaceMenuStore.Migrate("PaceOffset", PaceOffsetScale.ToString(CultureInfo.InvariantCulture));
            ApplyPaceModeUI();
        }

        void ApplyPaceModeUI()
        {

            if (_powerTargetItem == null || _paceOffsetItem == null) return;
            float playerPace;
            bool hasPlayerPace = TryComputePlayerCarPaceIndex(out playerPace);
            _powerTargetItem.Enabled = CurrentPaceMode == PaceMode.Absolute;
            _powerTargetItem.Description = WithBallpark(CurrentPaceMode == PaceMode.RelativeToMine ? "Disabled in Relative To Mine - resolves at Spawn Grid: your car's PI + offset." : "Fixed performance index for the grid (spectating).", BallparkText(PowerTargetScale));
            _paceOffsetItem.Enabled = CurrentPaceMode == PaceMode.RelativeToMine;
            _paceOffsetItem.Description = WithBallpark(CurrentPaceMode == PaceMode.RelativeToMine ? "Field PI = your car's performance index + this offset, resolved at Spawn Grid." : "Disabled in Absolute mode - the fixed PI Target governs.", hasPlayerPace ? BallparkText(playerPace + PaceOffsetScale) : null);
        }

        static string WithBallpark(string description, string ballpark)
        {
            return ballpark == null ? description : description + " " + ballpark;
        }

        string BallparkText(float pi)
        {
            if (ModelPaceIndexCache.Count == 0) return null;
            List<KeyValuePair<string, float>> ranked = ModelPaceIndexCache.OrderBy(entry => entry.Value).ThenBy(entry => entry.Key, StringComparer.OrdinalIgnoreCase).ToList();
            KeyValuePair<string, float>? below = null;
            KeyValuePair<string, float>? above = null;
            foreach (KeyValuePair<string, float> entry in ranked)
            {
                if (entry.Value <= pi) below = entry;
                else { above = entry; break; }
            }
            KeyValuePair<string, float>? nearest = below;
            if (above != null && (nearest == null || above.Value.Value - pi < pi - nearest.Value.Value)) nearest = above;
            List<string> names = new List<string>();
            AddBallparkName(names, below);
            AddBallparkName(names, nearest);
            AddBallparkName(names, above);
            return names.Count == 0 ? null : "Ballpark: " + string.Join(", ", names.ToArray());
        }

        void AddBallparkName(List<string> names, KeyValuePair<string, float>? entry)
        {
            if (entry == null) return;
            string name;
            if (!ModelNameCache.TryGetValue(entry.Value.Key, out name) || string.IsNullOrWhiteSpace(name)) name = entry.Value.Key;
            if (!names.Contains(name)) names.Add(name);
        }

        static void AddPaceIndexValues(List<float> values, float min, float max, float step)
        {

            int startIndex = (int)Math.Ceiling(min / step);
            int endIndex = (int)Math.Floor(max / step);
            for (int i = startIndex; i <= endIndex; i++)
                values.Add((float)Math.Round(i * step, 0));
        }

        static float RoundToNearestEven(float value) => (float)(2 * Math.Round(value / 2f, MidpointRounding.AwayFromZero));

        static int FindNearestValueIndex(List<float> values, float target)
        {
            int nearest = 0;
            float distance = float.MaxValue;
            for (int i = 0; i < values.Count; i++)
            {
                float candidateDistance = Math.Abs(values[i] - target);
                if (candidateDistance < distance) { distance = candidateDistance; nearest = i; }
            }
            return nearest;
        }
        public static float MpsToMph(float mps)
        {
            return (float)Math.Round(mps * 2.236936f, 3);
        }
        public static float MphToMps(float mph)
        {
            return (float)Math.Round(mph * 0.44704f, 3);
        }

        void ApplyNoCollision(bool enable)
        {
            for (int i = 0; i < Racers.Count; i++)
            {
                Racer a = Racers[i];
                if (!a.Car.Exists()) continue;

                Racer nearest = null;
                float nearestDistance = float.MaxValue;
                for (int j = 0; j < Racers.Count; j++)
                {
                    if (j == i) continue;
                    Racer b = Racers[j];
                    if (!b.Car.Exists()) continue;
                    float distance = b.Car.Position.DistanceTo(a.Car.Position);
                    if (distance < nearestDistance)
                    {
                        nearestDistance = distance;
                        nearest = b;
                    }
                }

                if (nearest != null) Function.Call(Hash.SET_ENTITY_NO_COLLISION_ENTITY, a.Car, nearest.Car, !enable);
            }
        }

        void CleanEverything()
        {
            CleanRacers();
            ClearCornerBlips();
            foreach (Prop p in StartLineFlares) if (CanWeUse(p)) p.Delete();
            foreach (Prop p in CustomProps) if (CanWeUse(p)) p.Delete();
            foreach (Prop p in AutoGeneratedProps) if (CanWeUse(p)) p.Delete();

            foreach (int fx in _flareFx) Function.Call(Hash.STOP_PARTICLE_FX_LOOPED, fx);
            _flareFx.Clear();
            ApplyNoCollision(false);
            LeaderboardFinish.Clear();
            ParkedDNFs = 0;
            _routeEditorActive = false;
            _v2RouteEditorActive = false;
            _v2Anchors.Clear();
            _v2AnchorDirs.Clear();
            _v2SpanCounts.Clear();
            _v2SpanWidths.Clear();
            _v2DragAnchor = -1;
            _v2CircuitClosed = false;
            _raceTimedFinishMs = 0;

            Bumps.Clear();
            RouteNodes.Clear();
            NodeHalfWidths.Clear();
            EditNodeHalfWidths.Clear();

            RaceStatus = RaceState.None;
            PlayerParticipating = false;
            _countdown = _maxCountdown;
            _trackInstanced = false;
            _gridInstanced = false;
        }

        int _nextTimedCoreRacerIndex = 0;
        int _nextTimedCoreBatchDueMs = 0;

        void OnKeyDown(object sender, KeyEventArgs e)
        {
            if (!HotkeysEnabled || _arsMenu == null || _menuPool.AreAnyVisible) return;
            if (e.KeyCode != MenuKey || !IsMenuModifierPressed(e)) return;
            _arsMenu.Visible = true;
        }

        static bool IsMenuModifierPressed(KeyEventArgs e)
        {
            if (MenuModifierKey == Keys.ShiftKey || MenuModifierKey == Keys.LShiftKey || MenuModifierKey == Keys.RShiftKey) return e.Shift;
            if (MenuModifierKey == Keys.ControlKey || MenuModifierKey == Keys.LControlKey || MenuModifierKey == Keys.RControlKey) return e.Control;
            if (MenuModifierKey == Keys.Menu || MenuModifierKey == Keys.LMenu || MenuModifierKey == Keys.RMenu) return e.Alt;
            return Game.IsKeyPressed(MenuModifierKey);
        }

        bool IsMenuHotkeyPressed()
        {
            return HotkeysEnabled && Game.IsKeyPressed(MenuModifierKey) && Game.IsKeyPressed(MenuKey);
        }

        static readonly Color NearbyAdoptableColor = Color.FromArgb(NearbyChevronAlpha, 0, 0, 255);
        static readonly Color NearbyUnhealthyColor = Color.FromArgb(NearbyChevronAlpha, 255, 140, 0);
        const int NearbyChevronAlpha = 127;

        List<Vehicle> DetectNearbyCars()
        {
            List<Vehicle> found = new List<Vehicle>();
            Vehicle mine = Game.Player.Character.CurrentVehicle;
            Vehicle[] around = World.GetNearbyVehicles(Game.Player.Character.Position, NearbyCarsRadius);
            foreach (Vehicle veh in around)
            {
                if (!CanWeUse(veh) || veh.IsDead || !veh.IsDriveable) continue;
                if (mine != null && mine.Exists() && veh.Handle == mine.Handle) continue;
                Ped seated = veh.GetPedOnSeat(VehicleSeat.Driver);
                if (seated != null && CanWeUse(seated)) continue;
                if (Racers.Any(r => r.Car != null && r.Car.Exists() && r.Car.Handle == veh.Handle)) continue;
                found.Add(veh);
            }

            return found;
        }

        bool AnyArsMenuVisible()
        {
            if (_arsMenu != null && _arsMenu.Visible) return true;
            if (_raceMenu != null && _raceMenu.Visible) return true;
            foreach (NativeMenu sub in _menuParents.Keys) if (sub.Visible) return true;
            return false;
        }

        void TickNearbyPreview()
        {
            if (NearbyCars == NearbyCarsMode.Ignore || !AnyArsMenuVisible() || RaceIsRunning)
            {
                _nearbyPreview.Clear();
                return;
            }

            int now = Game.GameTime;
            if (now - _nearbyPreviewMs >= NearbyPreviewRefreshMs)
            {
                _nearbyPreviewMs = now;
                _nearbyPreview = DetectNearbyCars();
            }

            foreach (Vehicle veh in _nearbyPreview)
            {
                if (!CanWeUse(veh)) continue;
                Color colour = Racer.IsRaceFit(veh) ? NearbyAdoptableColor : NearbyUnhealthyColor;
                World.DrawMarker(MarkerType.ChevronUpx1, veh.Position + Vector3.WorldUp * 2f, Vector3.Zero, TrackChevronRotation, new Vector3(1f, 1f, 1f), colour, true, true, 0, false, "", "", false);
            }
        }

        void OnTick(object sender, EventArgs e)
        {
            try
            {
                UpdateChecker.TryNotify();

                HandleLoadScriptTask();

                Player player = Game.Player;
                if (player == null || player.Character == null || !player.Character.Exists()) return;

                Vehicle v = player.LastVehicle;

                if (!_loaded)
                {
                    StartLoadScript();
                    return;
                }

                SmartTuner.Tick(GetRandomInt);

                TickNearbyPreview();

                TrackLoader.TickQueuedFlares(FlareEffects);

                _menuPool.Process();
                if (_v2RouteEditorActive) HandleTrackCreatorV2(); else HandleTrackCreator();

                if (!CanWeUse(FreeCamRide))
                {
                    FreeCamRide = World.CreateProp("ba_prop_battle_drone_quad_static", Game.Player.Character.Position + new Vector3(0, 0, 10), true, false);

                    if (CanWeUse(FreeCamRide)) FreeCamRide.HasGravity = false;
                    Log(LogImportance.Info, "Creating needed freecam object.");
                }

                _freeCam.Update(_routeEditorActive || _v2RouteEditorActive, _v2RouteEditorActive, RouteNodes.Count);

                if (_routeEditorActive || _v2RouteEditorActive) TrackVisuals.DrawRoute(RouteNodes, NodeHalfWidths, _routeEditorActive || _v2RouteEditorActive);
                if (PlayerRacer == null || !Racers.Contains(PlayerRacer)) PlayerRacer = Racers.FirstOrDefault(r => r.Driver != null && r.Driver.IsPlayer);
                bool raceLive = RaceIsRunning;

                if ((raceLive || _routeEditorActive) && DebugToggles[Options.ShowCheckpoints] && ARS.Corners.Count > 0)
                {
                    if (PlayerRacer != null)
                        TrackVisuals.DrawCornerCheckpoints(PlayerRacer, ARS.Corners, ARS.TrackPoints);
                    else if (raceLive)
                        TrackVisuals.DrawCornerCheckpoints(Game.Player.Character.Position, SpectateCheckpointRadiusMeters, ARS.Corners, ARS.TrackPoints);
                }
                RefreshCornerBlips();
                if (raceLive && DebugToggles[Options.ShowEdgeChevrons])
                {
                    if (PlayerRacer != null)
                        TrackVisuals.DrawEdgeChevrons(PlayerRacer, ARS.TrackPoints);
                    else if (raceLive)
                        TrackVisuals.DrawEdgeChevrons(Game.Player.Character.Position, ARS.TrackPoints);
                }
                if (raceLive && DebugToggles[Options.ShowBumps] && ARS.Bumps.Count > 0 && Game.Player.Character != null)
                {
                    Vector3 focus = Game.Player.Character.Position;
                    foreach (Bump bump in ARS.Bumps)
                    {
                        Vector3 lip = ARS.TrackPoints[bump.LipNode].Position;
                        if ((lip - focus).Length() > SpectateCheckpointRadiusMeters) continue;

                        Vector3 dir = ARS.TrackPoints[bump.LipNode].Direction;
                        Vector3 right = Vector3.Cross(dir, Vector3.WorldUp).Normalized;
                        DrawLine(lip, lip + Vector3.WorldUp * 3f, Color.Cyan);
                        DrawLine(lip - right * 4f, lip + right * 4f, Color.Cyan);
                    }
                }
                if (raceLive && DebugToggles[Options.ShowSpeedPointLines] && Game.Player.Character != null)
                {
                    Racer latticeFocus = DebugFocusRacer ?? PlayerRacer;
                    if (latticeFocus != null && CanWeUse(latticeFocus.Car) && TrackPoints.Count >= SpeedPointPitchNodes)
                    {
                        EnsureSpeedPointMarks();
                        int carNode = latticeFocus.CurrentTrackPoint.Node;
                        if (carNode < 0 || carNode >= TrackPoints.Count) carNode = 0;
                        int nextIndex = carNode / SpeedPointPitchNodes;
                        if (nextIndex >= SpeedPointMarks.Count) nextIndex = SpeedPointMarks.Count - 1;
                        // First mark strictly ahead of the car, so the three drawn lead instead of straddling;
                        // the road is a loop, so the walk wraps at the seam and the marks never go dark.
                        if (SpeedPointMarks[nextIndex].Node <= carNode) nextIndex++;
                        nextIndex %= SpeedPointMarks.Count;
                        // The band's binding mark gets its own colour, so the label that matches the car's
                        // behaviour is findable even when the band holds more marks than are drawn.
                        latticeFocus.RouteSpeedPointBand(latticeFocus.Car.Velocity.Length(), out int bindNode);
                        for (int k = 0; k < 3; k++)
                        {
                            RouteSpeedPoint mark = SpeedPointMarks[(nextIndex + k) % SpeedPointMarks.Count];
                            TrackPoint markPoint = TrackPoints[mark.Node];
                            Vector3 right = Vector3.Cross(markPoint.Direction, Vector3.WorldUp).Normalized;
                            bool isBinding = mark.Node == bindNode;
                            DrawLine(markPoint.Position - right * markPoint.TrackHalfWidth, markPoint.Position + right * markPoint.TrackHalfWidth, isBinding ? Color.Yellow : Color.Red);
                            // Radius first, then the speed the law turns it into: the mark reports the radius
                            // it holds and the number that drives the car.
                            float governsMph = ARS.MpsToMph(latticeFocus.RouteSpeedForRadiusDebug(mark.GovernsRadius));
                            string label = mark.GovernsRadius.ToString("0") + "r - " + governsMph.ToString("0") + " MPH";
                            DrawText(markPoint.Position + Vector3.WorldUp * 2.2f, isBinding ? "TERM " + label : label, isBinding ? Color.Yellow : Color.Red, 0.5f);
                        }
                        // The binding mark may sit outside the three drawn (above ~60 m/s the band is longer
                        // than three pitches): draw it so the term's source is never off-screen.
                        if (bindNode >= 0)
                        {
                            bool drawn = false;
                            for (int k = 0; k < 3; k++)
                                if (SpeedPointMarks[(nextIndex + k) % SpeedPointMarks.Count].Node == bindNode) { drawn = true; break; }
                            if (!drawn)
                            {
                                RouteSpeedPoint bind = SpeedPointMarks.FirstOrDefault(m => m.Node == bindNode);
                                TrackPoint markPoint = TrackPoints[bindNode];
                                Vector3 right = Vector3.Cross(markPoint.Direction, Vector3.WorldUp).Normalized;
                                DrawLine(markPoint.Position - right * markPoint.TrackHalfWidth, markPoint.Position + right * markPoint.TrackHalfWidth, Color.Yellow);
                                float governsMph = bind != null ? ARS.MpsToMph(latticeFocus.RouteSpeedForRadiusDebug(bind.GovernsRadius)) : -1f;
                                DrawText(markPoint.Position + Vector3.WorldUp * 2.2f, "TERM " + (bind != null ? bind.GovernsRadius.ToString("0") + "r - " : "") + governsMph.ToString("0") + " MPH", Color.Yellow, 0.5f);
                            }
                        }
                    }
                }
                if (raceLive && DebugToggles[Options.ShowGLine] && player.Character.IsInVehicle())
                {
                    Vehicle gLineCar = player.Character.CurrentVehicle;
                    if (CanWeUse(gLineCar)) UpdatePlayerGLine(gLineCar);
                }

                if (DebugToggles[Options.ShowTrLateral] && PlayerRacer != null && CanWeUse(PlayerRacer.Car)
                    && PlayerRacer == Racers.OrderBy(c => c.Car.Position.DistanceTo(player.Character.Position)).FirstOrDefault())
                    PlayerRacer.DrawTrLateral();
                if (DebugToggles[Options.ShowGsProjection] && PlayerRacer != null && CanWeUse(PlayerRacer.Car)
                    && PlayerRacer == Racers.OrderBy(c => c.Car.Position.DistanceTo(player.Character.Position)).FirstOrDefault())
                    PlayerRacer.DrawGReadout();

                if (raceLive && DebugToggles[Options.ShowRivalry])
                {
                    foreach (Racer cardRacer in Racers)
                    {
                        if (cardRacer == null || cardRacer.ControlledByPlayer || !cardRacer.Car.Exists()) continue;
                        if (cardRacer.ActiveManeuver.Type == ManeuverType.None) continue;
                        if (cardRacer.Car.Position.DistanceTo(player.Character.Position) > 100f) continue;
                        DrawText(cardRacer.Car.Position + Vector3.WorldUp * 2.2f, CardLabel(cardRacer), Color.White, 0.5f);
                    }
                }

                if (raceLive && DebugToggles[Options.ShowInputs]) DrawDebugPanel(DebugFocusRacer ?? PlayerRacer ?? (Racers.Count > 0 ? Racers[0] : null));

                if (DebugToggles[Options.ShowThrottleReason])
                    DrawThrottleReason(DebugFocusRacer ?? PlayerRacer ?? (Racers.Count > 0 ? Racers[0] : null));

                if (raceLive && DebugToggles[Options.ShowCurveRadius])
                {
                    Racer curveRacer = DebugFocusRacer
                        ?? Racers.Where(c => !c.ControlledByPlayer).OrderBy(c => c.Car.Position.DistanceTo(player.Character.Position)).FirstOrDefault()
                        ?? PlayerRacer;
                    if (curveRacer != null && CanWeUse(curveRacer.Car)) curveRacer.DrawRouteSpeedSubtitle();
                }

                if (raceLive && DebugToggles[Options.ShowRouteRadius])
                {
                    Racer radiusRacer = DebugFocusRacer ?? PlayerRacer ?? (Racers.Count > 0 ? Racers[0] : null);
                    if (radiusRacer != null)
                    {
                        TrackVisuals.DrawRouteRadiusChecks(radiusRacer, ARS.TrackPoints);
                        if (radiusRacer.LiveRouteRadius > 0f)
                            DrawText(radiusRacer.Car.Position + Vector3.WorldUp * 2.2f,
                                     Math.Round(radiusRacer.LiveRouteRadius).ToString(CultureInfo.InvariantCulture)
                                     + " / " + (radiusRacer.LiveSlidRadius > 0f ? Math.Round(radiusRacer.LiveSlidRadius).ToString(CultureInfo.InvariantCulture) : "-") + " m",
                                     Color.Magenta, 0.55f);
                    }
                }
                if (raceLive && DebugToggles[Options.ShowTrackAnalysis])
                {
                    Racer speedReader = DebugFocusRacer ?? PlayerRacer ?? (Racers.Count > 0 ? Racers[0] : null);
                    if (speedReader != null && speedReader.Car.Exists())
                        DrawText(speedReader.Car.Position + Vector3.WorldUp * (speedReader.VehicleData.ModelDimensions.Z + 0.5f),
                                 Math.Round(ARS.MpsToMph(ARS.GetForwardSpeed(speedReader.Car))).ToString(CultureInfo.InvariantCulture) + " MPH",
                                 Color.White, 0.5f);
                }

                if (raceLive && DebugToggles[Options.ShowTrackAnalysis] && ARS.Corners.Count > 0)
                {
                    for (int apexIndex = 0; apexIndex < ARS.Corners.Count; apexIndex++)
                    {
                        CornerPoint marked = ARS.Corners[apexIndex];
                        if (marked.Node < 0 || marked.Node >= ARS.TrackPoints.Count) continue;
                        Vector3 apexPos = ARS.TrackPoints[marked.Node].Position + Vector3.WorldUp * (ApexMarkHeight + 3f);
                        Racer apexReader = DebugFocusRacer ?? PlayerRacer ?? (Racers.Count > 0 ? Racers[0] : null);
                        string brakeLine = apexReader != null
                            ? "~n~b " + apexReader.BrakeFactorForApex(marked.Node).ToString("0.00", CultureInfo.InvariantCulture)
                            : string.Empty;
                        string cornerSpeedLine = apexReader != null
                            ? "~n~" + apexReader.CornerSpeedOffsetFor(marked.Node).ToString("+0.0;-0.0;0", CultureInfo.InvariantCulture) + " m/s"
                            : string.Empty;
                        bool apexCrestCapped = apexReader != null && CornerCrestCeiling(marked, apexReader) < ARS.CornerApexSpeedUncapped(marked, apexReader);
                        string crestLine = apexCrestCapped
                            ? "~n~crest " + Math.Round(ARS.MpsToMph(CornerCrestCeiling(marked, apexReader))).ToString(CultureInfo.InvariantCulture) + " mph"
                            : string.Empty;
                        DrawText(apexPos, "Apex #" + (apexIndex + 1) + "~n~"
                            + Math.Round(marked.DetectedRadius) + "r"
                            + brakeLine + cornerSpeedLine + crestLine,
                            Color.White, 0.5f);
                    }

                    Racer crestReader = DebugFocusRacer ?? PlayerRacer ?? (Racers.Count > 0 ? Racers[0] : null);
                    if (crestReader != null && ARS.CanWeUse(crestReader.Car))
                        TrackVisuals.DrawCrestLookahead(crestReader, ARS.TrackPoints);

                    if (DrawTrackAnalysisExtras)
                    {
                        if (PlayerRacer != null)
                            TrackVisuals.DrawCornerRegions(PlayerRacer, ARS.Corners, ARS.TrackPoints);
                        else if (raceLive)
                            TrackVisuals.DrawCornerRegions(Game.Player.Character.Position, SpectateCheckpointRadiusMeters, ARS.Corners, ARS.TrackPoints);

                        if (PlayerRacer != null)
                            TrackVisuals.DrawCrests(PlayerRacer, ARS.CrestRegions, ARS.DipPeaks, ARS.TrackPoints);
                        else if (raceLive)
                            TrackVisuals.DrawCrests(Game.Player.Character.Position, SpectateCheckpointRadiusMeters, ARS.CrestRegions, ARS.DipPeaks, ARS.TrackPoints);
                    }

                    if (DebugFocusRacer != null)
                    {
                        Racer racer = DebugFocusRacer;
                        int currentNode = racer.CurrentTrackPoint.Node;
                        int count = ARS.TrackPoints.Count;
                        float nodeOffset = racer.Brain.CurrentPerception.CurrentLaneOffsetMetres;
                        float carriedOffset = racer.CarriedLane;
                        float requestOffset = racer.LaneRequest;
                        Color laneColor = Racer.LaneMotionColor(racer.LaneRequestReason, 0f, 0);

                        if (Math.Abs(carriedOffset - nodeOffset) > Racer.LaneTaperNearMeters && Game.GameTime % LaneBlinkPeriodMs < LaneBlinkOnMs) laneColor = Color.White;
                        Color requestColor = Color.FromArgb(120, laneColor.R, laneColor.G, laneColor.B);

                        Color ownLaneColor = Racer.InputColour(racer.Control.Throttle - racer.Control.Brake);

                        float carLift = racer.Car.Position.Z - racer.CurrentTrackPoint.Position.Z;

                        int laneSpan = (int)Racer.SteerLookaheadNodes(racer.Car.Velocity.Length());
                        Vector3 laneEnd = Vector3.Zero;

                        for (int i = 0; i < laneSpan - 1; i++)
                        {
                            int node = ARS.IsPointToPoint ? currentNode + i : (currentNode + i) % count;
                            int nextNode = ARS.IsPointToPoint ? currentNode + i + 1 : (currentNode + i + 1) % count;
                            if (node >= count || nextNode >= count) continue;

                            Vector3 pos = ARS.TrackPoints[node].Position;
                            Vector3 nextPos = ARS.TrackPoints[nextNode].Position;
                            Vector3 dir = ARS.TrackPoints[node].Direction;
                            Vector3 right = Vector3.Cross(dir, Vector3.WorldUp).Normalized;

                            Vector3 ownFrom = pos + right * nodeOffset; ownFrom.Z = pos.Z + carLift + LaneHeightCurrent;
                            Vector3 ownTo = nextPos + right * nodeOffset; ownTo.Z = nextPos.Z + carLift + LaneHeightCurrent;
                            DrawLine(ownFrom, ownTo, ownLaneColor);

                            float t0 = i / (float)laneSpan;
                            float t1 = (i + 1) / (float)laneSpan;
                            Vector3 intendedFrom = pos + right * (nodeOffset + (carriedOffset - nodeOffset) * t0);
                            intendedFrom.Z = pos.Z + carLift + LaneHeightCarried;
                            Vector3 intendedTo = nextPos + right * (nodeOffset + (carriedOffset - nodeOffset) * t1);
                            intendedTo.Z = nextPos.Z + carLift + LaneHeightCarried;
                            DrawLine(intendedFrom, intendedTo, laneColor);
                            laneEnd = intendedTo;

                            if (DrawLaneRequest && i % 2 == 0)
                            {
                                Vector3 requestFrom = pos + right * requestOffset; requestFrom.Z = pos.Z + carLift + LaneHeightRequest;
                                Vector3 requestTo = nextPos + right * requestOffset; requestTo.Z = nextPos.Z + carLift + LaneHeightRequest;
                                DrawLine(requestFrom, requestTo, requestColor);
                            }

                        }

                        if (laneSpan >= (int)Racer.SteerLookaheadMaxNodes)
                            World.DrawMarker(MarkerType.DebugSphere, laneEnd, Vector3.Zero, Vector3.Zero, new Vector3(0.35f, 0.35f, 0.35f), Color.Black);

                    }

                    Racer liveCrestRacer = PlayerRacer ?? DebugFocusRacer;
                    if (DrawTrackAnalysisExtras && liveCrestRacer != null)
                        TrackVisuals.DrawLiveCrestChecks(liveCrestRacer, ARS.TrackPoints);
                }

                if (DebugToggles[Options.ShowRivalry] && DebugFocusRacer != null && DebugFocusRacer.WallRoadWide > 0.01f)
                {
                    Racer racer = DebugFocusRacer;
                    Vector3 lift = new Vector3(0, 0, LaneHeightWalls);
                    Vector3 carPos = racer.Car.Position + lift;
                    Vector3 trackDir = racer.CurrentTrackPoint.Direction;
                    trackDir.Z = 0f;
                    if (trackDir.LengthSquared() > 0.0001f)
                    {
                        trackDir = trackDir.Normalized;
                        Vector3 trackRight = Vector3.Cross(trackDir, Vector3.WorldUp).Normalized;
                        float carLane = racer.Brain.CurrentPerception.CurrentLaneOffsetMetres;
                        float halfCarLength = racer.VehicleData.ModelDimensions.Y * 0.5f;

                        /* A wall is a line back-to-front beside the car: aligned to the track, anchored on the car, front ends joined — the corridor gate the aim is clamped inside */
                        Vector3 DrawWall(float wallOffset, Color color)
                        {
                            float lateral = wallOffset - carLane;
                            Vector3 front = carPos + trackDir * halfCarLength + trackRight * lateral;
                            DrawLine(carPos - trackDir * halfCarLength + trackRight * lateral, front, color);
                            return front;
                        }

                        Vector3 leftWallFront = DrawWall(racer.RivalLeftWall, Color.Red);
                        Vector3 rightWallFront = DrawWall(racer.RivalRightWall, Color.Red);
                        DrawLine(leftWallFront, rightWallFront, Color.Red);

                        /* Final lane-request range at the steer-reference point — the same post-wall, post-cap, post-road-limit interval the request is clamped into */
                        if (racer.LaneRequestRangeValid && racer.LookAheads.TryGetValue(Racer.LookAhead.SteerRef, out TrackPoint steerRefPoint) && steerRefPoint != null)
                        {
                            Vector3 steerRightRef = Vector3.Cross(steerRefPoint.Direction, Vector3.WorldUp).Normalized;
                            Vector3 steerBase = steerRefPoint.Position + lift;
                            float rangeLeft = racer.LaneRequestRangeLeft;
                            float rangeRight = racer.LaneRequestRangeRight;
                            if (Math.Abs(rangeRight - rangeLeft) < 0.01f)
                            {
                                Vector3 forced = steerBase + steerRightRef * (rangeLeft + rangeRight) * 0.5f;
                                World.DrawMarker(MarkerType.DebugSphere, forced, Vector3.Zero, Vector3.Zero, new Vector3(0.35f, 0.35f, 0.35f), Color.Red);
                            }
                            else
                            {
                                DrawLine(steerBase + steerRightRef * rangeLeft, steerBase + steerRightRef * rangeRight, Color.Red);
                            }
                        }

                        /* The steering aim itself: car to the exact point pursuit steers for */
                        if ((racer.SteerAimPoint - racer.Car.Position).LengthSquared() > 0.01f) DrawLine(carPos, racer.SteerAimPoint, Color.White);
                    }
                }

                if (NitrousEnabled && PlayerRacer != null
                    && (Game.IsKeyPressed(Keys.X) || Game.IsControlJustPressed(2, GTA.Control.VehicleDuck)))
                    PlayerRacer.TryFireNitrous();
                if (_raceTimedFinishMs != 0 && _raceTimedFinishMs > Game.GameTime) DisplayHelpText("~y~" + (_raceTimedFinishMs - Game.GameTime) / 1000 + "s~w~ to end the race.");
                if (RaceIsRunning) DrawRaceHud();

                if (RaceStatus == RaceState.None || RaceStatus == RaceState.NotInitiated)
                {
                    TrackStartInfo nearest = FindNearestTrackStartInfo(Game.Player.Character.Position);
                    if (nearest != null)
                    {
                        World.DrawMarker(MarkerType.ChevronUpx1, nearest.JoinPosition + new Vector3(0, 0, 2f), Vector3.Zero, TrackChevronRotation, new Vector3(1f, 1f, 1f), Color.Yellow, false, false, 0, false, "", "", false);
                        float dist = nearest.JoinPosition.DistanceTo2D(Game.Player.Character.Position);
                        if (dist <= 5f)
                        {
                            DisplayHelpTextThisFrame("Press ~INPUT_CONTEXT~ to race at ~b~" + Path.GetFileNameWithoutExtension(nearest.TrackPath) + "~w~.");
                            if ((_arsMenu == null || !_arsMenu.Visible) && CanWeUse(Game.Player.Character.CurrentVehicle) && !IsMenuHotkeyPressed() && Game.IsControlJustPressed(2, GTA.Control.Context))
                            {

                                _immersiveJoin = true;
                                SelectTrackInMenu(nearest.TrackPath);
                                StartRaceFromMenu();
                            }
                        }
                    }
                }

                if (CountdownScaleform.IsLoaded && _countdown != _maxCountdown) CountdownScaleform.Render2D();

                if (_routeEditorActive || _v2RouteEditorActive || RouteNodes.Count > 0)
                {
                    Function.Call(Hash.SET_VEHICLE_DENSITY_MULTIPLIER_THIS_FRAME, 0f);
                    Function.Call(Hash.SET_RANDOM_VEHICLE_DENSITY_MULTIPLIER_THIS_FRAME, 0f);
                    Function.Call(Hash.SET_PARKED_VEHICLE_DENSITY_MULTIPLIER_THIS_FRAME, 0f);
                    if (Racers.Count() > 0) Function.Call(Hash._0x90B6DA738A9A25DA, 0f);
                    Function.Call(Hash.SET_PED_DENSITY_MULTIPLIER_THIS_FRAME, 0f);
                    Function.Call(Hash.SET_SCENARIO_PED_DENSITY_MULTIPLIER_THIS_FRAME, 0f);
                }

                if (!_menuPool.AreAnyVisible && WasCheatStringJustEntered("ars"))
                {
                    _arsMenu.Visible = true;
                }

                if (RaceStatus != RaceState.Countdown && _countdownTickMs - Game.GameTime > 5000) _countdown = _maxCountdown - 1;
                if (RaceStatus == RaceState.NotInitiated)
                {
                    if (CanWeUse(Game.Player.Character.CurrentVehicle))
                    {
                        if ((Game.IsControlJustPressed(2, GTA.Control.VehicleAccelerate))) StartCountdown();
                    }
                    else StartCountdown();
                }

                if (_countdownTickMs < Game.GameTime)
                {
                    _countdownTickMs = Game.GameTime + 1000;

                    Vehicle jack = Game.Player.Character.GetVehicleIsTryingToEnter();
                    if (_countdown > 0 && Racers.Count > 0 && CanWeUse(jack) && jack != Game.Player.Character.LastVehicle && !jack.IsSeatFree(VehicleSeat.Driver) && jack.Handle == Racers.OrderBy(c => c.Car.Position.DistanceTo(Game.Player.Character.Position)).ToList()[0].Car.Handle)
                    {
                        Game.Player.Character.SetIntoVehicle(jack, VehicleSeat.Passenger);
                    }

                    if (RaceStatus == RaceState.Countdown)
                    {
                        _countdown--;

                        foreach (Racer r in Racers) r.BaseBehavior = RacerBaseBehavior.GridWait;

                        if (_countdown <= 3)
                        {

                            Game.PlaySound("3_2_1", "HUD_MINI_GAME_SOUNDSET");

                            if (_countdown == 0) CountdownScaleform.CallFunction("SHOW_SHARD_CENTERED_TOP_MP_MESSAGE", "GO", "", (int)12, (int)2);
                            else CountdownScaleform.CallFunction("SHOW_SHARD_CENTERED_TOP_MP_MESSAGE", _countdown, "", (int)12, (int)2);

                            if (_countdown == 0)
                            {
                                CountdownScaleform.CallFunction("TRANSITION_OUT", 0.6f);
                            }
                        }

                        if (_countdown == 0)
                        {
                            foreach (Racer r in Racers)
                            {
                                r.Launch();
                            }
                            _countdown = _maxCountdown;
                            RaceStatus = RaceState.InProgress;
                            RaceStartTime = Game.GameTime;
                            if (NoCollision) ApplyNoCollision(true);
                        }
                    }
                }

                if (Racers.Count > 0)
                {
                    if (_nextTimedCoreBatchDueMs <= Game.GameTime)
                    {

                        int count = (int)Clamp(Racers.Count, 1, 6);
                        for (int i = 0; i < count; i++)
                        {

                            if (_nextTimedCoreRacerIndex >= Racers.Count) _nextTimedCoreRacerIndex = 0;
                            Racers[_nextTimedCoreRacerIndex]?.RunTimedCore();
                            _nextTimedCoreRacerIndex++;
                            _nextTimedCoreBatchDueMs = Game.GameTime + Math.Max(1, 10 / (Racers.Count / count));
                        }
                    }

                    if (NoCollision) ApplyNoCollision(true);
                }

                if (DebugToggles[Options.ShowInputs] || DebugToggles[Options.ShowTrackAnalysis] || DebugToggles[Options.ShowWheelSlip] || DebugToggles[Options.ShowFrontSlip] || DebugToggles[Options.ShowSlideAngle] || DebugToggles[Options.ShowThrottleReason] || DebugToggles[Options.ShowGsProjection] || DebugToggles[Options.ShowSpeedPointLines] || DebugToggles[Options.ShowRivalry])
                {
                    DebugFocusRacer = Racers.Count == 1
                        ? Racers[0]
                        : Racers.Where(r => r.Driver != null && !r.Driver.IsPlayer && CanWeUse(r.Car))
                            .OrderBy(r => r.Car.Position.DistanceTo(Game.Player.Character.Position)).FirstOrDefault();
                }
                else DebugFocusRacer = null;
                int raceLaps = RaceMenuStore.GetInt("Laps", 6);
                foreach (Racer racer in Racers)
                {
                    racer.ProcessTick();

                    if (((!IsPointToPoint && racer.Lap > raceLaps) || (IsPointToPoint && racer.Lap > 1)) && !LeaderboardFinish.Contains(racer))
                    {
                        if (racer.Car.CurrentBlip != null) racer.Car.CurrentBlip.Color = BlipColor.Green;

                        racer.FinalPosition = LeaderboardFinish.Count + 1;
                        racer.RacePosition = racer.FinalPosition;
                        LeaderboardFinish.Add(racer);
                        racer.BaseBehavior = RacerBaseBehavior.FinishedRace;
                        if (IsPointToPoint) racer.BaseBehavior = RacerBaseBehavior.FinishedStandStill;
                        if (_raceTimedFinishMs == 0) _raceTimedFinishMs = Game.GameTime + (SettingsMenuStore.GetInt("TimeoutSeconds", 30) * 1000);
                    }
                }

                if (_posUpdateTickMs < Game.GameTime)
                {
                    _posUpdateTickMs = Game.GameTime + 200;

                    var unfinished = Racers.Where(r => r.FinalPosition == 0).ToList();
                    if (unfinished.Any())
                    {
                        var sorted = unfinished
                            .OrderByDescending(r => r.RaceOrderKey)
                            .ToList();
                        for (int i = 0; i < sorted.Count; i++)
                            sorted[i].RacePosition = i + 1;
                    }
                }

                bool raceCompleted = LeaderboardFinish.Count > 0 || (_raceTimedFinishMs != 0 && Game.GameTime > _raceTimedFinishMs);
                if (raceCompleted && (LeaderboardFinish.Count == Racers.Count(r => !r.IsDNF) || (_raceTimedFinishMs != 0 && Game.GameTime > _raceTimedFinishMs)))
                {
                    foreach (Racer r in Racers.Where(r => r.FinalPosition == 0).OrderByDescending(r => r.RaceOrderKey))
                        r.FinalPosition = LeaderboardFinish.Count + 1;
                    if (LeaderboardFinish.Count > 0 && LeaderboardFinish[0].Driver.IsPlayer) Game.Player.Money += RaceReward;
                    RaceStatus = RaceState.Finished;
                    CleanEverything();
                }

                if (_longTickMs < Game.GameTime)
                {
                    _longTickMs = Game.GameTime + 3000;

                    if (HelpMessages.Count > 0 && !HideHudMode)
                    {
                        if (!Function.Call<bool>(Hash.IS_HELP_MESSAGE_BEING_DISPLAYED))
                        {
                            DisplayHelpTextTimed(HelpMessages[0], (int)(HelpMessages[0].Length * 120));
                            HelpMessages.RemoveAt(0);
                        }
                    }
                }
                HandleCheats();
            }
            catch (Exception ex)
            {
                Log(LogImportance.Error, "OnTick error: " + ex);
            }
        }
        public static TimeSpan ParseToTimeSpan(int gameTime)
        {
            TimeSpan t = new TimeSpan();
            t = TimeSpan.FromMilliseconds(gameTime);
            return t;
        }

        static string Ordinal(int n)
        {
            int mod100 = n % 100;
            if (mod100 >= 11 && mod100 <= 13) return n + "th";
            switch (n % 10)
            {
                case 1: return n + "st";
                case 2: return n + "nd";
                case 3: return n + "rd";
                default: return n + "th";
            }
        }

        static void DrawRaceHud()
        {
            Racer player = PlayerRacer;

            if (DebugToggles[Options.ShowLeaderboard] && !HideHudMode) DrawLeaderboard();

            if (player == null) return;

            int raceElapsed = RaceStatus == RaceState.InProgress ? Game.GameTime - RaceStartTime : 0;
            int lapElapsed = player.LapStartTime > 0 ? Game.GameTime - player.LapStartTime : raceElapsed;
            if (lapElapsed < 0) lapElapsed = 0;

            string position = Ordinal(player.RacePosition).ToUpper();
            string lapTime = TimeSpan.FromMilliseconds(lapElapsed).ToString(@"mm\:ss\.ff");
            string totalTime = TimeSpan.FromMilliseconds(raceElapsed).ToString(@"mm\:ss\.ff");

            Color hudColor = Color.White;
            float leftX = 0.85f;
            DrawText(new Vector2(leftX, 0.72f), position, hudColor, DrawTextFont.Pricedown, DrawTextAlign.Left, 2.0f);
            DrawText(new Vector2(leftX, 0.83f), "CURRENT LAP    " + lapTime, hudColor, DrawTextFont.Condensed, DrawTextAlign.Left, 0.45f);
            DrawText(new Vector2(leftX, 0.87f), "TIME    " + totalTime, hudColor, DrawTextFont.Condensed, DrawTextAlign.Left, 0.45f);
        }
        static readonly bool ShowPeakStats = false;

        static string BoardRowName(Racer r)
        {
            if (DebugToggles[Options.ShowDriverNames] && !string.IsNullOrEmpty(r.DriverName)) return r.DriverName;
            return r.CarModelName;
        }

        static void DrawLeaderboard()
        {

            const float headerY = 0.18f;
            const float step = 0.031f;
            const float colPos = 0.02f;
            const float colPI = 0.05f;
            const float colCar = 0.10f;
            const float colBest = 0.22f;
            const float colAcc = 0.32f;
            const float colDec = 0.39f;
            const float colLat = 0.46f;
            const float colTop = 0.53f;
            const float scale = 0.336f;
            const DrawTextFont font = DrawTextFont.Standard;
            Color hCol = Color.FromArgb(180, 180, 180);

            DrawText(new Vector2(colPos, headerY), "POS", hCol, font, DrawTextAlign.Left, scale);
            DrawText(new Vector2(colPI, headerY), "PI", hCol, font, DrawTextAlign.Left, scale);
            DrawText(new Vector2(colCar, headerY), DebugToggles[Options.ShowDriverNames] ? "DRIVER" : "CAR", hCol, font, DrawTextAlign.Left, scale);
            DrawText(new Vector2(colBest, headerY), "BEST LAP", hCol, font, DrawTextAlign.Left, scale);
            if (ShowPeakStats)
            {
                DrawText(new Vector2(colAcc, headerY), "ACCGS", hCol, font, DrawTextAlign.Left, scale);
                DrawText(new Vector2(colDec, headerY), "DECGS", hCol, font, DrawTextAlign.Left, scale);
                DrawText(new Vector2(colLat, headerY), "LATGS", hCol, font, DrawTextAlign.Left, scale);
                DrawText(new Vector2(colTop, headerY), "TOP MPH", hCol, font, DrawTextAlign.Left, scale);
            }

            float y = headerY + step;
            int pos = 1;

            foreach (Racer r in LeaderboardFinish)
            {
                Color c = r.Driver != null && r.Driver.IsPlayer ? Color.Yellow : Color.White;
                DrawText(new Vector2(colPos, y), pos + "º", c, font, DrawTextAlign.Left, scale);
                DrawText(new Vector2(colPI, y), r.VehicleData.TextPerformanceIndex, c, font, DrawTextAlign.Left, scale);
                DrawText(new Vector2(colCar, y), BoardRowName(r), c, font, DrawTextAlign.Left, scale);
                DrawLapStats(r, y, c, font, scale, colBest, colAcc, colDec, colLat, colTop);
                y += step;
                pos++;
            }

            List<Racer> racing = Racers.Where(v => v.FinalPosition == 0).OrderByDescending(v => v.RaceOrderKey).ToList();
            foreach (Racer r in racing)
            {
                Color c = r.Driver != null && r.Driver.IsPlayer ? Color.Yellow : Color.White;
                DrawText(new Vector2(colPos, y), pos + "º", c, font, DrawTextAlign.Left, scale);
                DrawText(new Vector2(colPI, y), r.VehicleData.TextPerformanceIndex, c, font, DrawTextAlign.Left, scale);
                DrawText(new Vector2(colCar, y), BoardRowName(r), c, font, DrawTextAlign.Left, scale);
                DrawLapStats(r, y, c, font, scale, colBest, colAcc, colDec, colLat, colTop);
                y += step;
                pos++;
            }
        }

        static void DrawLapStats(Racer r, float y, Color c, DrawTextFont font, float scale, float colBest, float colAcc, float colDec, float colLat, float colTop)
        {
            TimeSpan? best = r.BestLap();
            DrawText(new Vector2(colBest, y), best.HasValue ? best.Value.ToString("m':'ss'.'f") : "-", c, font, DrawTextAlign.Left, scale);
            if (!ShowPeakStats) return;
            DrawText(new Vector2(colAcc, y), r.VehicleData.PeakAccelG.ToString("0.00"), c, font, DrawTextAlign.Left, scale);
            DrawText(new Vector2(colDec, y), Math.Abs(r.VehicleData.PeakDecelG).ToString("0.00"), c, font, DrawTextAlign.Left, scale);
            DrawText(new Vector2(colLat, y), r.VehicleData.PeakLateralG.ToString("0.00"), c, font, DrawTextAlign.Left, scale);
            DrawText(new Vector2(colTop, y), ARS.MpsToMph(r.VehicleData.PeakTopSpeedMps).ToString("0"), c, font, DrawTextAlign.Left, scale);
        }
        public static float GetPercent(float current, float max)
        {
            return (current / max) * 100;
        }
        internal void SetStartBannerPropAlpha(bool state)
        {
            try { foreach (Prop p in World.GetAllProps()) if (p.Model == "prop_mp_max_out_lrg") if (state) p.Alpha = 255; else p.Alpha = 0; } catch (Exception) { }
        }

        public static Color GradientAtoBtoC(Color A, Color B, Color C, float percentage)
        {
            percentage = ARS.Clamp((float)percentage, 0, 100);

            if (percentage <= 50)
            {
                var red = ARS.Remap(percentage, 0, 100, A.R, B.R);
                var green = ARS.Remap(percentage, 0, 100, A.G, B.G);
                var blue = ARS.Remap(percentage, 0, 100, A.B, B.B);

                Color result = Color.FromArgb((int)red, (int)green, (int)blue);
                return result;

            }
            else
            {
                var red = ARS.Remap(percentage, 50, 100, B.R, C.R);
                var green = ARS.Remap(percentage, 50, 100, B.G, C.G);
                var blue = ARS.Remap(percentage, 50, 100, B.B, C.B);

                Color result = Color.FromArgb((int)red, (int)green, (int)blue);
                return result;

            }

        }
        internal bool IsFreeCamActive => _freeCam.IsActive;
        internal List<int> FlareEffects => _flareFx;

        internal void SetLoadingPromptText(string t)
        {
            Function.Call(Hash._0xABA17D7CE615ADBF, "STRING");
            Function.Call(Hash._ADD_TEXT_COMPONENT_STRING, t);
            Function.Call(Hash._0xBD12F8228410D9B4, 5);
        }

        public void StartRace()
        {
            Log(LogImportance.Info, "Starting race");

            string refusal;
            if (!PreflightStartRace(out refusal))
            {
                UI.Notify("~o~" + refusal);
                Log(LogImportance.Error, "Start Race refused: " + refusal);
                return;
            }

            if (!_trackInstanced)
            {
                InstanceTrack();
                if (!_trackInstanced) return;
            }

            if (_gridInstanced && Racers.Count == 0)
            {
                Log(LogImportance.Info, "Grid was flagged instanced with no racers - rebuilding it.");
                _gridInstanced = false;
            }
            if (!_gridInstanced)
            {
                InstanceGrid();
                if (!_gridInstanced) return;
            }

            Log(LogImportance.Info, "Adding player to grid");
            AddPlayerToGrid();
            if (Racers.Count == 0)
            {
                UI.Notify("~r~[ARS]:~w~ no racers to start - check the car roster and Max PI Deviation.");
                Log(LogImportance.Error, "No racers to start: intended " + _intendedOpponents + " opponent(s), " + _cachedCandidates.Count + " candidate(s) cached, " + Racers.Count + " racer(s), grid instanced " + _gridInstanced + ", " + GridSlotsAvailable + " slot(s).");
                _gridInstanced = false;
                if (!_freeCam.IsActive) Function.Call(Hash.DO_SCREEN_FADE_IN, 500);
                return;
            }

            Log(LogImportance.Info, "Setting up");
            SetupRace(true, true);
            Log(LogImportance.Info, "Set up");

            if (!_freeCam.IsActive || Game.IsScreenFadedIn) Function.Call(Hash.DO_SCREEN_FADE_IN, 500);
            Game.SetControlNormal(2, GTA.Control.VehicleLookBehind, 1f);

            _trackInstanced = false;
            _gridInstanced = false;
            Log(LogImportance.Info, "Started race");

        }

        public void CleanRacers()
        {
            foreach (Racer r in Racers)
            {
                r.Delete();
            }
            Racers.Clear();

            _nextTimedCoreRacerIndex = 0;
            _raceTimedFinishMs = 0;
            _nextTimedCoreBatchDueMs = 0;
            LeaderboardFinish.Clear();
            RaceStatus = RaceState.None;
            PlayerParticipating = false;
            _gridInstanced = false;
        }

        bool AddPlayerToGrid()
        {
            Vehicle cv = Game.Player.Character.CurrentVehicle;
            if (CanWeUse(cv))
            {
                Racers.Add(new Racer(cv, Game.Player.Character));
                PlayerParticipating = true;
                return true;
            }
            return false;
        }

        void PlaceCars()
        {
            GridSort sort = GridSort.Power;
            string setting = SettingsMenuStore.Get("GridSorting", "Random");
            if (!Enum.TryParse(setting, true, out sort)) sort = GridSort.Power;

            TrackLoader.BuildGridSlots(RouteNodes, NodeHalfWidths, IsPointToPoint, Racers.Count, GridPositions);
            GridBuilder.Place(Racers, GridPositions, RouteNodes, IsPointToPoint, sort);
        }

        public void SetupRace(bool placecars, bool tunecars)
        {

            _raceTimedFinishMs = 0;
            LeaderboardFinish.Clear();
            Log(LogImportance.Info, "Initializing racers");
            foreach (Racer r in Racers)
            {
                r.Initialize();
            }

            if (placecars)
            {
                Log(LogImportance.Info, "Placing cars");
                PlaceCars();
                Racer mostPower = Racers.OrderBy(v => Function.Call<float>(Hash.GET_VEHICLE_ACCELERATION, v.Car)).ToList()[0];
                int r = ((RouteNodes.Count / 3) * RaceMenuStore.GetInt("Laps", 6)) + (Racers.Count * 100) + (int)Math.Round(Function.Call<float>(Hash.GET_VEHICLE_ACCELERATION, mostPower.Car) * 400, 0);
                RaceReward = (int)(Math.Round((float)r / 100)) * 100;
            }

            if (tunecars && SmartTuning)
            {
                IEnumerable<Racer> tuning = NearbyCars == NearbyCarsMode.JoinAndTune ? Racers : Racers.Where(r => !r.FromNearby);
                Log(LogImportance.Info, "Smart tuning queued for " + tuning.Count() + " cars");
                SmartTuner.Enqueue(tuning);
            }

            foreach (Racer r in Racers) if (r.Car.CurrentBlip != null) r.Car.CurrentBlip.Color = BlipColor.Blue;
            RaceStatus = RaceState.NotInitiated;
        }
        public void StartCountdown()
        {
            HelpMessages.Add("The prize is: ~g~" + RaceReward.ToString() + "~w~$.");

            int aiCount = Racers.Count - 1;
            int aiIndex = 0;
            foreach (Racer r in Racers)
            {
                if (r.Driver.IsPlayer) continue;
                float t = aiCount <= 0 ? 0.5f : (float)aiIndex / aiCount;
                r.Aggression = (float)Math.Round(ARS.Remap(t, 0f, 1f, 0f, 100f, true) / 10f) * 10f;
                aiIndex++;
            }

            RaceStatus = RaceState.Countdown;
            _countdownTickMs = Game.GameTime;
            _countdown = _maxCountdown;

        }

        public const float OffRoadGrip = 0.75f;
        public static bool LastGroundMaterialHit = false;
        public static int LastGroundMaterialHash = 0;
        public static Vector3 LastGroundHit = Vector3.Zero;
        public static int LastGroundHitModel = 0;
        public static bool LastGroundProbeRejected = false;

        public static float GroundGripAt(Vector3 point)
        {
            LastGroundMaterialHit = false;
            LastGroundProbeRejected = false;
            LastGroundMaterialHash = 0;
            LastGroundHit = Vector3.Zero;
            LastGroundHitModel = 0;
            Vector3 start = point + new Vector3(0f, 0f, 2f);
            Vector3 end = point - new Vector3(0f, 0f, 2f);
            int shape = Function.Call<int>(Hash._0x377906D8A31E5586, start.X, start.Y, start.Z, end.X, end.Y, end.Z, (int)IntersectOptions.Map, 0, 7);

            OutputArgument didhit = new OutputArgument();
            OutputArgument hitpos = new OutputArgument();
            OutputArgument snormal = new OutputArgument();
            OutputArgument materialhash = new OutputArgument();
            OutputArgument entity = new OutputArgument();

            int status = Function.Call<int>(Hash._0x65287525D951F6BE, shape, didhit, hitpos, snormal, materialhash, entity);
            if (status == 0 || !didhit.GetResult<bool>()) return 1f;

            int material = materialhash.GetResult<int>();
            Vector3 hit = hitpos.GetResult<Vector3>();

            if (material == 0 || Math.Abs(hit.X - point.X) > 1f || Math.Abs(hit.Y - point.Y) > 1f || Math.Abs(hit.Z - point.Z) > 3f)
            {
                LastGroundProbeRejected = true;
                return 1f;
            }
            LastGroundMaterialHit = true;
            LastGroundMaterialHash = material;
            LastGroundHit = hit;
            LastGroundHitModel = entity.GetResult<int>();
            return SurfaceMaterials.IsRoad(material) ? 1f : OffRoadGrip;
        }

        static public List<Vector3> GridPositions = new List<Vector3>();
        static public bool IsPointToPoint = false;

        void DumpPaceIndex()
        {
            List<string[]> rows = new List<string[]>();
            rows.Add(new[] { "model", "electricNative", "cacheFlag", "class", "accelRaw", "topMph", "grip", "piCurrent", "piNoCorrection", "name" });
            int electricCount = 0;
            int probeErrors = 0;
            foreach (KeyValuePair<string, float> entry in ModelPaceIndexCache)
            {
                float topMph, grip, accel;
                if (!ModelTopSpeedMphCache.TryGetValue(entry.Key, out topMph)) continue;
                if (!ModelGripCache.TryGetValue(entry.Key, out grip)) continue;
                if (!ModelAccelCache.TryGetValue(entry.Key, out accel)) continue;
                bool cacheFlag = false;
                ModelElectricCache.TryGetValue(entry.Key, out cacheFlag);
                string name;
                if (!ModelNameCache.TryGetValue(entry.Key, out name)) name = entry.Key;
                int hash;
                bool numeric = int.TryParse(entry.Key, out hash);
                string vehicleClass = numeric ? Function.Call<int>(Hash.GET_VEHICLE_CLASS_FROM_NAME, hash).ToString() : "?";
                string electricNative = "n/a";
                if (numeric)
                {
                    try
                    {
                        electricNative = Function.Call<int>((Hash)0x1FCB07FE230B6639, hash) == 0 ? "0" : "1";
                        if (electricNative == "1") electricCount++;
                    }
                    catch (Exception ex)
                    {
                        probeErrors++;
                        if (probeErrors == 1) Log(LogImportance.Error, "GET_IS_VEHICLE_ELECTRIC probe failed: " + ex.Message);
                    }
                }
                rows.Add(new[]
                {
                    entry.Key,
                    electricNative,
                    cacheFlag ? "electric" : "ice",
                    vehicleClass,
                    accel.ToString("0.####", CultureInfo.InvariantCulture),
                    topMph.ToString("0.##", CultureInfo.InvariantCulture),
                    grip.ToString("0.###", CultureInfo.InvariantCulture),
                    entry.Value.ToString("0.##", CultureInfo.InvariantCulture),
                    ComputePaceIndex(topMph, grip, accel, false).ToString("0.##", CultureInfo.InvariantCulture),
                    name
                });
            }
            int[] widths = new int[rows[0].Length];
            for (int r = 0; r < rows.Count; r++)
            {
                for (int i = 0; i < widths.Length; i++)
                {
                    if (rows[r][i].Length > widths[i]) widths[i] = rows[r][i].Length;
                }
            }
            bool[] rightAligned = { false, true, false, true, true, true, true, true, true, false };

            List<string> lines = new List<string>();
            lines.Add(string.Join("\t", rows[0]));
            for (int r = 1; r < rows.Count; r++)
            {
                string[] cells = new string[rows[r].Length];
                for (int i = 0; i < cells.Length; i++)
                {
                    if (i == cells.Length - 1) cells[i] = rows[r][i];
                    else cells[i] = rightAligned[i] ? rows[r][i].PadLeft(widths[i]) : rows[r][i].PadRight(widths[i]);
                }
                lines.Add(string.Join("\t", cells));
            }
            File.WriteAllLines(ScriptsFolder + @"\pidump.txt", lines.ToArray());
            UI.Notify("~b~[ARS]:~w~ pidump.txt - " + (rows.Count - 1) + " models, " + electricCount + " electric by GET_IS_VEHICLE_ELECTRIC" + (probeErrors > 0 ? ", " + probeErrors + " probe errors" : ""));
        }

        void BuildRosterFromDumpFile()
        {
            UI.Notify("~b~[ARS]:~w~ Generating the car list from modeldump.txt.");

            string dumpFilePath = ScriptsFolder + @"\modeldump.txt";
            if (File.Exists(dumpFilePath))
            {
                string content = File.ReadAllText(dumpFilePath);
                string[] modelNames = content.Split(new[] { ',', '\n', '\r', ' ' }, StringSplitOptions.RemoveEmptyEntries);

                List<string> keys = new List<string>();
                foreach (string modelName in modelNames)
                {
                    string trimmedName = modelName.Trim().ToLowerInvariant();
                    if (!string.IsNullOrEmpty(trimmedName)) keys.Add(trimmedName);
                }

                int added = VehicleCatalog.AddToRoster(keys);
                RefreshRoster();
                UI.Notify("~b~[ARS]:~w~ " + VehicleCatalog.SelectedRosterFile + " - " + added + " new model(s) added from " + modelNames.Length + " entries.");
            }
            else
            {
                UI.Notify("~r~[ARS]:~w~ modeldump.txt not found in " + ScriptsFolder + "\\");
            }
        }

        void BuildRosterFromEnum()
        {
            UI.Notify("~b~[ARS]:~w~ Generating the car list for all SHVDN known vehicles in the game.");

            List<string> keys = new List<string>();
            int inspected = 0;
            foreach (VehicleHash hash in Enum.GetValues(typeof(VehicleHash)).Cast<VehicleHash>())
            {
                Model m = new Model(hash);
                if (m.IsBike || m.IsQuadbike || m.IsBicycle || m.IsCar) keys.Add(RosterKeyFor(hash));
                if (++inspected % 25 == 0) Script.Yield();
            }
            int added = VehicleCatalog.AddToRoster(keys);
            RefreshRoster();
            UI.Notify("~b~[ARS]:~w~ " + VehicleCatalog.SelectedRosterFile + " - " + added + " new model(s) added.");
        }

        public void HandleCheats()
        {
            if (WasCheatStringJustEntered("arspidump")) DumpPaceIndex();
            if (WasCheatStringJustEntered("arsbuildcarlist")) BuildRosterFromEnum();

            if (WasCheatStringJustEntered("arsbuilddumpcarlist")) BuildRosterFromDumpFile();
        }

        public static bool NodeExists(XmlNode node, string name)
        {
            return node.SelectSingleNode(name) != null;
        }
        public static XmlElement GetChild(XmlNode node, string name)
        {
            XmlNode n = node.SelectSingleNode(name);
            if (n == null) return null;
            else return n as XmlElement;
        }
        public static string GetAttribute(XmlElement node, string name)
        {
            if (node == null) return "";
            if (node.HasAttribute(name)) return node.GetAttribute(name);
            return "";
        }

        static TrackStartInfo FindNearestTrackStartInfo(Vector3 position)
        {
            TrackStartInfo nearest = null;
            float best = 150f * 150f;
            foreach (TrackStartInfo info in TrackStartInfos)
            {
                float dist = info.JoinPosition.DistanceTo2D(position);
                if (dist < best)
                {
                    best = dist;
                    nearest = info;
                }
            }
            return nearest;
        }

        public static TrackPoint FindNearestTrackPoint(Vector3 position, int referenceNode, int behind, int ahead)
        {
            int count = ARS.TrackPoints.Count;
            if (count == 0) return null;
            int center = referenceNode >= 0 && referenceNode < count ? referenceNode : 0;
            int first = ARS.IsPointToPoint ? Math.Max(center - behind, 0) : center - behind;
            int last = ARS.IsPointToPoint ? Math.Min(center + ahead, count - 1) : center + ahead;
            TrackPoint nearest = null;
            float best = float.MaxValue;
            for (int i = first; i <= last; i++)
            {
                int node = ARS.IsPointToPoint ? i : TrackLoader.Wrap(i, count);
                float dist = ARS.TrackPoints[node].Position.DistanceTo2D(position);
                if (dist < best)
                {
                    best = dist;
                    nearest = ARS.TrackPoints[node];
                }
            }
            return nearest;
        }

        public static float Circumradius3D(Vector3 a, Vector3 b, Vector3 midpoint)
        {
            return TrackLoader.Circumradius3D(a, b, midpoint);
        }

        public const float CrestLookaheadSeconds = 2f;

        public static float CrestCurvature(Vector3 start, Vector3 midpoint, Vector3 end)
        {
            float s0 = 0f;
            float s1 = Vector2.Distance(new Vector2(start.X, start.Y), new Vector2(midpoint.X, midpoint.Y));
            float s2 = s1 + Vector2.Distance(new Vector2(midpoint.X, midpoint.Y), new Vector2(end.X, end.Y));

            if (s1 <= 0.001f || s2 <= s1 + 0.001f) return 0f;

            Vector2 p0 = new Vector2(s0, start.Z);
            Vector2 p1 = new Vector2(s1, midpoint.Z);
            Vector2 p2 = new Vector2(s2, end.Z);

            Vector2 ab = p1 - p0;
            Vector2 bc = p2 - p1;
            Vector2 ac = p2 - p0;

            float abLen = ab.Length();
            float bcLen = bc.Length();
            float acLen = ac.Length();
            if (abLen < 0.001f || bcLen < 0.001f || acLen < 0.001f) return 0f;

            float cross = (ab.X * ac.Y) - (ab.Y * ac.X);
            float curvature = (2f * cross) / (abLen * bcLen * acLen);
            if (Math.Abs(curvature) < 0.00001f) return 0f;
            if (float.IsNaN(curvature) || float.IsInfinity(curvature)) return 0f;

            return -curvature;
        }

        // The crest ahead, picked from the table: the strictest region whose extent overlaps the lookahead span, which
        // includes the crest the car is standing on. -1 when the span holds no crest. One pick for the law and the
        // track-analysis text, so the number on screen is the number used.
        public static int CrestRegionAhead(int carNode, float metres)
        {
            int count = TrackPoints.Count;
            if (count == 0 || carNode < 0 || carNode >= count || CrestRegions.Count == 0) return -1;

            int endNode = TrackLoader.NodeAhead(carNode, metres, count);
            int span = IsPointToPoint ? endNode - carNode : (endNode - carNode + count) % count;

            int best = -1;
            float bestRadius = 0f;
            for (int i = 0; i < CrestRegions.Count; i++)
            {
                CrestRegion region = CrestRegions[i];
                if (!OverlapsLookahead(region, carNode, span, count)) continue;

                if (best < 0 || region.Radius < bestRadius)
                {
                    best = i;
                    bestRadius = region.Radius;
                }
            }
            return best;
        }

        // Does the region's extent meet [car, car + span]? A region whose first node is ahead of its last wraps around
        // the car, which means the car is standing on it. Testing only the peak node loses the back half of every crest.
        static bool OverlapsLookahead(CrestRegion region, int carNode, int span, int count)
        {
            if (IsPointToPoint)
            {
                int first = region.FirstNode - carNode;
                int last = region.LastNode - carNode;
                return last >= 0 && (first <= 0 || first <= span);
            }

            int firstAhead = (region.FirstNode - carNode + count) % count;
            int lastAhead = (region.LastNode - carNode + count) % count;
            return firstAhead > lastAhead || firstAhead <= span;
        }

        public static float GetHillGripMultiplierAtCurrentTrackPoint(Racer r, float factor = 1f)
        {
            if (r == null || !CanWeUse(r.Car) || TrackPoints.Count < 2) return 1f;
            if (factor <= 0f) factor = 1f;

            int node = (int)Clamp(r.CurrentTrackPoint.Node, 0, TrackPoints.Count - 1);
            int forwardOffset = (int)Clamp((int)(Math.Max(r.Car.Velocity.Length(), 5f) * 0.5f), 1, 50);
            int aheadNode = TrackLoader.Wrap(node + forwardOffset, TrackPoints.Count);

            Vector3 from = TrackPoints[node].Position;
            Vector3 to = TrackPoints[aheadNode].Position;

            float horizontalDistance = Vector2.Distance(new Vector2(from.X, from.Y), new Vector2(to.X, to.Y));
            if (horizontalDistance <= 0.001f) return 1f;

            float climbAngleRad = (float)Math.Atan2(to.Z - from.Z, horizontalDistance);
            float slopeAngleRad = Math.Abs(climbAngleRad);
            float normalizedSlope = slopeAngleRad / ((float)Math.PI * 0.5f);
            float loss = normalizedSlope * factor;
            float multiplier = 1f - loss;
            if (float.IsNaN(multiplier) || float.IsInfinity(multiplier)) return 1f;
            return Clamp(multiplier, 0f, 1f);
        }

        public static float HillGripMultiplierFromVelocity(Racer r, float factor = 1f)
        {
            if (r == null || !CanWeUse(r.Car)) return 1f;
            if (factor <= 0f) factor = 1f;

            Vector3 v = r.Car.Velocity;
            float horizontalSpeed = new Vector2(v.X, v.Y).Length();
            if (horizontalSpeed <= 0.001f) return 1f;

            float climbAngleRad = (float)Math.Atan2(v.Z, horizontalSpeed);
            float slopeAngleRad = Math.Abs(climbAngleRad);
            float normalizedSlope = slopeAngleRad / ((float)Math.PI * 0.5f);
            float loss = normalizedSlope * factor;
            float multiplier = 1f - loss;
            if (float.IsNaN(multiplier) || float.IsInfinity(multiplier)) return 1f;
            return Clamp(multiplier, 0f, 1f);
        }
        const float HillGripKPerDegree = 0.693147f / 15f;
        const float HillGripMin = 0.5f;
        public static float HillGripFactorFromPitchAngle(float pitchDegrees)
        {
            // The hill grip loss is a ratio: traction and the along-slope pull both scale with whatever g
            // the car feels, so the pitch alone decides — the offroad flag's bigger g cancels and the
            // per-racer argument is gone (the gravity ratio here was double-counting the flag, 2.4-4.9
            // points at 3-8 degrees on top of the grip the flag already gives).
            float effectiveDeg = Math.Abs(pitchDegrees);
            float factor = (float)Math.Exp(-HillGripKPerDegree * effectiveDeg);
            if (float.IsNaN(factor) || float.IsInfinity(factor)) return 1f;
            factor = Clamp(factor, HillGripMin, 1f);
            return 1f - Math.Min((1f - factor) * HillGripEffect, 0.9f);
        }

        public const int CornerCrestWindowNodes = 30;
        public const float CrestNodeRouteRadiusMaxMeters = 500f;

        public static float CornerWorstCrestRadius(CornerPoint corner)
        {
            if (corner.WorstCrestRadiusM != -1f) return corner.WorstCrestRadiusM;
            int count = TrackPoints.Count;
            float worst = 0f;
            if (count > 0 && corner.Node >= 0 && corner.Node < count)
            {
                for (int offset = -CornerCrestWindowNodes; offset <= CornerCrestWindowNodes; offset++)
                {
                    int index = TrackLoader.Wrap(corner.Node + offset, count);
                    if (TrackPoints[index].SweepCurveRadius > CrestNodeRouteRadiusMaxMeters) continue;
                    float radius = TrackPoints[index].CrestDipRadius;
                    if (radius > 0f && (worst == 0f || radius < worst)) worst = radius;
                }
            }
            corner.WorstCrestRadiusM = worst;
            return worst;
        }

        /* Crest ceiling: the speed at which the crest unloads the car by MaxCrestLift g's. */
        public static float CrestCeilingFor(float crestRadius, float gravity)
        {
            return (float)Math.Sqrt(MaxCrestLift * gravity * crestRadius);
        }

        public static float CornerCrestCeiling(CornerPoint corner, Racer r)
        {
            if (!TrackSpeed.CrestGate) return 999f;
            float worst = CornerWorstCrestRadius(corner);
            if (worst <= 0f) return 999f;
            return CrestCeilingFor(worst, r.Handling.Gravity);
        }

        public const float TireDerateStartMps = 25f;
        public const float TireDerateEndMps = 55f;
        public const float TireDerateFloor = 0.75f;

        public static float AdjustForTire(float speedMps)
        {
            if (speedMps <= TireDerateStartMps) return speedMps;
            if (speedMps >= TireDerateEndMps) return speedMps * TireDerateFloor;
            float t = (speedMps - TireDerateStartMps) / (TireDerateEndMps - TireDerateStartMps);
            float s = t * t * (3f - 2f * t);
            return speedMps * (1f - (1f - TireDerateFloor) * s);
        }

        // The crest caps the corner's held speed: the unload lands where the tyre needs its normal
        // load most, so the sharpest crest within the window around the apex must survive it.
        public static float CornerApexSpeed(CornerPoint c, Racer r)
        {
            if (r == null) return AiConstants.MaxIntendedSpeedMps;

            float apexSpeed = CornerApexSpeedUncapped(c, r);
            float crestCeiling = CornerCrestCeiling(c, r);
            float speed;
            if (crestCeiling >= apexSpeed) speed = apexSpeed;
            else speed = Math.Max(crestCeiling, AiConstants.MinIntendedSpeedMps);
            // Inside entry: the transient subtraction comes last, after the crest comparison (the crest label
            // compares the cap against the untouched base) and floored like the cap above it.
            float entryOffset = r.InsideEntryOffsetMps(c.Node);
            return entryOffset > 0f ? Math.Max(speed - entryOffset, AiConstants.MinIntendedSpeedMps) : speed;
        }

        public static float CornerApexSpeedUncapped(CornerPoint c, Racer r)
        {

            float radius = c.ApexWindowRadius > 0f ? c.ApexWindowRadius : c.DetectedRadius;
            if (radius <= 0f) radius = c.GetPreciseRadius();

            if (float.IsInfinity(radius) || float.IsNaN(radius) || radius == 0f) return AiConstants.MaxIntendedSpeedMps;

            float vehicleGripGs = r.VehicleData.CurrentMechanicalGrip;

            float baseSpd = AdjustForTire((float)Math.Sqrt(vehicleGripGs * c.SurfaceGrip * r.Handling.Gravity * radius));
            if (float.IsNaN(baseSpd) || float.IsInfinity(baseSpd)) return AiConstants.MaxIntendedSpeedMps;

            float learnedCornerSpeed = r.CornerSpeedOffsetFor(c.Node);
            return ARS.Clamp(baseSpd + learnedCornerSpeed, AiConstants.MinIntendedSpeedMps, AiConstants.MaxIntendedSpeedMps);
        }

        static public float SlidingBoundingBoxWidth(Entity e)
        {
            if (!CanWeUse(e)) return 0f;

            return ARS.Remap(ARS.Clamp(Vector3.Angle(e.ForwardVector, e.Velocity.Normalized), 0f, 90f), 0f, 90f, e.Model.GetDimensions().X, e.Model.GetDimensions().Y);
        }
        const float DefaultWheelBase = 2.7f;
        const float MinWheelBase = 1f;
        const float MaxWheelBase = 6f;

        static public float GetWheelBase(Vehicle vehicle)
        {
            if (!CanWeUse(vehicle)) return DefaultWheelBase;
            Vector3 front, rear;
            if (!WheelAxleCentre(vehicle, "wheel_lf", "wheel_rf", out front)) return DefaultWheelBase;
            if (!WheelAxleCentre(vehicle, "wheel_lr", "wheel_rr", out rear)) return DefaultWheelBase;
            float length = Math.Abs(Vector3.Dot(front - rear, vehicle.ForwardVector));
            if (float.IsNaN(length) || length < MinWheelBase || length > MaxWheelBase) return DefaultWheelBase;
            return length;
        }

        static bool WheelAxleCentre(Vehicle vehicle, string leftBone, string rightBone, out Vector3 centre)
        {
            bool hasLeft = vehicle.HasBone(leftBone);
            bool hasRight = vehicle.HasBone(rightBone);
            centre = Vector3.Zero;
            if (hasLeft && hasRight) centre = (vehicle.GetBoneCoord(leftBone) + vehicle.GetBoneCoord(rightBone)) * 0.5f;
            else if (hasLeft) centre = vehicle.GetBoneCoord(leftBone);
            else if (hasRight) centre = vehicle.GetBoneCoord(rightBone);
            return hasLeft || hasRight;
        }

        static void ReportNullCar()
        {
            if (_nullCarReported) return;
            _nullCarReported = true;
            Log(LogImportance.Error, "[MEMORY] A racer reached the wheel reads with no vehicle handle; grip reads return the neutral value until it has one.");
        }

        static public unsafe ulong GetWheelsPtr(Vehicle handle)
        {
            if (handle == null) { ReportNullCar(); return 0; }
            var address = (ulong)handle.MemoryAddress;
            if (WheelsPtr == 0x0)
            {
                IntPtr addr = (IntPtr)VehicleMemory.FindPattern("\x3B\xB7\x48\x0B\x00\x00\x7D\x0D", "xx????xx");

                if (addr != null)
                {
                    WheelsPtr = *(uint*)(addr + 2) - 8;
                    Log(LogImportance.Info, "[MEMORY] Learned the handling offset: " + WheelsPtr);

                }
                else
                {

                    Log(LogImportance.Error, "[MEMORY] Wheels offset not found on this game build; wheel reads disabled.");
                    return 0;
                }
            }
            return *((ulong*)(address + WheelsPtr));
        }

        static public unsafe int GetNumWheels(Vehicle handle)
        {
            if (handle == null) { ReportNullCar(); return 0; }

            if (NumWheelsOffset == 0x0)
            {
                IntPtr addr = (IntPtr)VehicleMemory.FindPattern("\x3B\xB7\x48\x0B\x00\x00\x7D\x0D", "xx????xx");

                if (addr != null)
                {
                    NumWheelsOffset = *(uint*)(addr + 2);
                }
                else
                {
                    return 0;
                }
            }
            GameVersion gameVersion = Game.Version;
            var address = (ulong)handle.MemoryAddress;
            return *((int*)(address + NumWheelsOffset));
        }

        static public unsafe List<ulong> GetWheelPtrs(Vehicle handle)
        {
            var wheelPtr = GetWheelsPtr(handle);
            var numWheels = GetNumWheels(handle);
            List<ulong> wheelPtrs = new List<ulong>();

            if (wheelPtr == 0 || numWheels <= 0 || numWheels > 8) return wheelPtrs;
            for (int i = 0; i < numWheels; i++)
            {
                var wheelAddr = *((ulong*)(wheelPtr + 0x008 * (ulong)i));
                wheelPtrs.Add(wheelAddr);
            }
            return wheelPtrs;
        }

        static public unsafe float MeanWheelGripMultiplier(Vehicle handle)
        {
            List<ulong> wheelPtrs = GetWheelPtrs(handle);
            if (wheelPtrs.Count == 0) return 1f;
            ulong offset = 0x198;
            double total = 0d;
            foreach (var wheel in wheelPtrs)
            {
                total += Math.Round(*((float*)(wheel + offset)), 2);
            }
            return (float)(total / wheelPtrs.Count);
        }

        static public unsafe float BrakeLockSlip(Vehicle handle)
        {
            List<ulong> wheelPtrs = GetWheelPtrs(handle);
            float w = 0f;
            foreach (var wheel in wheelPtrs)
            {
                float slip = *((float*)(wheel + 0x174));
                if (slip > w) w = slip;
            }
            return w;
        }

        static public unsafe float MaxWheelSlip(Vehicle handle)
        {
            List<ulong> wheelPtrs = GetWheelPtrs(handle);
            ulong offset = 0x174;
            float w = 0f;
            foreach (var wheel in wheelPtrs)
            {
                float pos = (float)Math.Round(*((float*)(wheel + offset)), 2);
                if (Math.Abs(pos) > Math.Abs(w)) w = pos;
            }
            return w;
        }

        static public unsafe List<float> WheelPowers(Vehicle handle)
        {
            if (WheelPowerOffset == 0x0)
            {

                IntPtr addr = (IntPtr)VehicleMemory.FindPattern(
                    "\x0F\x2F\x00\x00\x00\x00\x00\x0F\x97\xC0\xEB\x00\xD1",
                    "xx???xx???x?x");
                if (addr != null)
                {
                    uint steerOffset = *(uint*)(addr + 3);
                    WheelPowerOffset = steerOffset + 8;
                    Log(LogImportance.Info, "[MEMORY] Learned wheel power offset: 0x" + WheelPowerOffset.ToString("X") + " (steer 0x" + steerOffset.ToString("X") + ")");
                }
                else
                {
                    WheelPowerOffset = 0x1D8;
                    Log(LogImportance.Info, "[MEMORY] Wheel power pattern not found, using fallback 0x1D8");
                }
            }

            List<ulong> wheelPtrs = GetWheelPtrs(handle);
            List<float> powers = new List<float>();
            foreach (var wheel in wheelPtrs)
            {
                float p = *((float*)(wheel + WheelPowerOffset));
                powers.Add(p);
            }
            return powers;
        }

        static public unsafe bool AnyWheelRotationBelow(Vehicle handle, float minRadPerSecond)
        {
            List<ulong> wheelPtrs = GetWheelPtrs(handle);
            if (wheelPtrs.Count == 0) return false;
            foreach (var wheel in wheelPtrs)
            {
                if (Math.Abs(*((float*)(wheel + 0x170))) < minRadPerSecond) return true;
            }
            return false;
        }

        static public unsafe float MinWheelRotation(Vehicle handle)
        {
            List<ulong> wheelPtrs = GetWheelPtrs(handle);
            float min = float.MaxValue;
            foreach (var wheel in wheelPtrs)
            {
                float spin = Math.Abs(*((float*)(wheel + 0x170)));
                if (spin < min) min = spin;
            }
            return min;
        }

        static public unsafe float MaxWheelSideSlip(Vehicle handle)
        {
            List<ulong> wheelPtrs = GetWheelPtrs(handle);
            float w = 0f;
            foreach (var wheel in wheelPtrs)
            {
                float slip = Math.Abs(*((float*)(wheel + 0x1C4)));
                if (slip > w) w = slip;
            }
            return w;
        }

        static public unsafe int WheelsOffGround(Vehicle handle)
        {
            List<ulong> wheelPtrs = GetWheelPtrs(handle);
            int off = 0;
            foreach (var wheel in wheelPtrs)
            {
                if (*((float*)(wheel + 0x1C4)) == 0f) off++;
            }
            return off;
        }

        static public unsafe List<float> WheelSideSlipAngles(Vehicle handle)
        {
            List<ulong> wheelPtrs = GetWheelPtrs(handle);
            List<float> slips = new List<float>();
            foreach (var wheel in wheelPtrs)
            {
                slips.Add(*((float*)(wheel + 0x1C4)));
            }
            return slips;
        }

        static public unsafe List<float> WheelSlips(Vehicle handle)
        {
            List<ulong> wheelPtrs = GetWheelPtrs(handle);
            ulong offset = 0x174;
            List<float> slips = new List<float>();
            foreach (var wheel in wheelPtrs)
            {
                float slip = (float)Math.Round(*((float*)(wheel + offset)), 3);
                slips.Add(slip);
            }
            return slips;
        }

        public static int ClosestNodeToPlace(Vector3 v, List<Vector3> PathRoute)
        {
            int closest = 0;
            float best = float.MaxValue;
            for (int i = 0; i < PathRoute.Count; i++)
            {
                float distance = PathRoute[i].DistanceTo(v);
                if (distance >= best) continue;
                best = distance;
                closest = i;
            }
            return closest;
        }

        static Random _random = new Random();

        public static int GetRandomInt(int min, int max)
        {
            return _random.Next(min, max);
        }
        const float ApexMarkHeight = 1.6f;
        const int LaneBlinkPeriodMs = 400;
        const int LaneBlinkOnMs = 200;
        const float LaneHeightCurrent = 0.100f;
        const float LaneHeightCarried = 0.125f;
        const float LaneHeightRequest = 0.150f;
        const bool DrawLaneRequest = false;
        static readonly bool DrawTrackAnalysisExtras = false;
        const float LaneHeightWalls = 0.175f;

        public static void DrawLine(Vector3 from, Vector3 to, Color color)
        {
            Function.Call(Hash.DRAW_LINE, from.X, from.Y, from.Z, to.X, to.Y, to.Z, color.R, color.G, color.B, color.A);
        }
        const float GLineMetresPerG = 1f;
        const float GLineMaxGs = 4f;
        const int GLineRestartMs = 200;
        readonly Vector3[] _playerAccelSamples = new Vector3[VehicleState.AccelWindow];
        int _playerAccelHead;
        int _playerAccelCount;
        int _playerAccelSampleTime;
        Vector3 _playerLastSpeed;

        void UpdatePlayerGLine(Vehicle car)
        {
            Vector3 speed = Function.Call<Vector3>(Hash.GET_ENTITY_SPEED_VECTOR, car, false);
            int now = Game.GameTime;
            int elapsed = now - _playerAccelSampleTime;
            if (elapsed > GLineRestartMs)
            {
                _playerAccelCount = 0;
                _playerAccelSampleTime = now;
                _playerLastSpeed = speed;
                return;
            }
            if (elapsed >= VehicleState.AccelIntervalMs)
            {
                float dt = Math.Max(elapsed * 0.001f, 0.001f);
                _playerAccelSamples[_playerAccelHead] = (speed - _playerLastSpeed) / dt;
                _playerAccelHead = (_playerAccelHead + 1) % VehicleState.AccelWindow;
                if (_playerAccelCount < VehicleState.AccelWindow) _playerAccelCount++;
                _playerLastSpeed = speed;
                _playerAccelSampleTime = now;
            }
            if (_playerAccelCount == 0) return;

            Vector3 sum = Vector3.Zero;
            for (int i = 0; i < _playerAccelCount; i++) sum += _playerAccelSamples[i];
            Vector3 g = new Vector3(sum.X, sum.Y, 0f) / (_playerAccelCount * 9.8f);
            float magnitude = g.Length();
            if (magnitude < 0.02f) return;
            if (magnitude > GLineMaxGs) g *= GLineMaxGs / magnitude;

            Vector3 origin = car.Position + Vector3.WorldUp * (car.Model.GetDimensions().Z + 0.2f);
            Vector3 side = Vector3.Cross(Vector3.WorldUp, g).Normalized;
            Vector3 tip = origin + g * GLineMetresPerG;
            DrawLine(origin - side * 0.3f, origin + side * 0.3f, Color.White);
            DrawLine(origin, tip, Color.Cyan);
            DrawText(tip + Vector3.WorldUp * 0.15f, magnitude.ToString("0.0", CultureInfo.InvariantCulture) + "Gs", Color.Cyan, 0.45f);
        }

        void OnAbort(object sourc, EventArgs e)
        {
            FlushLog();

            try
            {
            World.RenderingCamera = null;
            Function.Call(Hash._STOP_ALL_SCREEN_EFFECTS);
            if (_freeCam.IsActive)
            {
                _freeCam.Toggle();

            }
            Function.Call(Hash.DO_SCREEN_FADE_IN, 500);

            foreach (int fx in _flareFx) Function.Call(Hash.STOP_PARTICLE_FX_LOOPED, fx);
            if (CanWeUse(FreeCamRide)) FreeCamRide.Delete();

            foreach (Prop p in CustomProps) if (CanWeUse(p)) p.Delete();
            foreach (Prop p in AutoGeneratedProps) if (CanWeUse(p)) p.Delete();
            foreach (Prop p in StartLineFlares) if (CanWeUse(p)) p.Delete();
            foreach (Racer racer in Racers)
            {
                racer.Delete();
            }

            Racers.Clear();
            ClearCornerBlips();
            if (Racertext != null && Racertext.IsLoaded) Racertext.Unload();
            if (CountdownScaleform != null)
            {
                CountdownScaleform.Dispose();

            }
            InstructionalScaleform.Unload();
            InstructionalScaleform.Dispose();
            InstructionalScaleform = null;
            Function.Call(Hash._0x10D373323E5B9C0D);

            }
            catch (Exception abortError)
            {

                try { Log(LogImportance.Error, "Abort teardown failed: " + abortError.Message); } catch { }
            }
            finally
            {
                RaceStatus = RaceState.None;
                PlayerParticipating = false;
                LeaderboardFinish.Clear();
                _raceTimedFinishMs = 0;
                _routeEditorActive = false;
                _v2RouteEditorActive = false;
                _v2Anchors.Clear();
                _v2AnchorDirs.Clear();
                _v2SpanCounts.Clear();
                _v2SpanWidths.Clear();
                _v2DragAnchor = -1;
                _v2CircuitClosed = false;

                try
                {
                    Ped player = Game.Player.Character;
                    if (player != null)
                    {
                        player.HasGravity = true;
                        Vehicle vehicle = player.CurrentVehicle;
                        if (CanWeUse(vehicle))
                        {
                            VehicleMemory.SetThrottle(vehicle, 0f);
                            VehicleMemory.SetBrakes(vehicle, 0f);
                            VehicleMemory.SetSteerInput(vehicle, 0f);
                            VehicleMemory.SetSteerAngle(vehicle, 0f);
                        }
                    }
                }
                catch (Exception)
                {
                }
            }
        }

        public static bool WasCheatStringJustEntered(string cheat)
        {
            return Function.Call<bool>(Hash._0x557E43C447E700A8, Game.GenerateHash(cheat));
        }

        static string TcsShareFromSlip(string[] offers, string rawSlip)
        {
            float raw;
            if (rawSlip == null || !float.TryParse(rawSlip, NumberStyles.Float, CultureInfo.InvariantCulture, out raw)) return null;
            float share = raw * (100f / SlipPeakRatio);
            string best = offers[0];
            foreach (string offer in offers)
            {
                if (Math.Abs(int.Parse(offer, CultureInfo.InvariantCulture) - share) < Math.Abs(int.Parse(best, CultureInfo.InvariantCulture) - share)) best = offer;
            }
            return best;
        }

        void LoadSettings()
        {
            Thread.CurrentThread.CurrentCulture = CultureInfo.GetCultureInfo("en-US");

            Log(LogImportance.Info, "Checking the Settings folder ...");
            SettingsRepair.ResetOutdatedConfigs();

            ScriptSettings retiredDevToggles = ScriptSettings.Load(SettingsFolder + @"\Menu-DevSettings.ini");
            string legacyBrakeLearning = retiredDevToggles.GetValue<string>("MENU", "BrakeLearning", null);
            string legacyStagedSpawns = retiredDevToggles.GetValue<string>("MENU", "StagedSpawns", null);

            ScriptSettings retiredPaceSettings = ScriptSettings.Load(SettingsFolder + @"\Menu-Settings.ini");
            string legacyPaceMode = retiredPaceSettings.GetValue<string>("MENU", "PaceMode", null);
            string legacyTcsLimit = retiredPaceSettings.GetValue<string>("MENU", "TcsSlipThreshold", null);
            string legacyTcsSpan = retiredPaceSettings.GetValue<string>("MENU", "TcsTaperSpan", null);
            string legacyOverspeed = retiredPaceSettings.GetValue<string>("MENU", "OverspeedEnabled", null);

            SettingsRepair.CreateMissingFiles();
            SettingsRepair.PruneOwnedFiles();

            RaceMenuStore = new MenuSettings(SettingsFolder + @"\Menu-Race.ini");
            SettingsMenuStore = new MenuSettings(SettingsFolder + @"\Menu-Settings.ini");
            DebugMenuStore = new MenuSettings(SettingsFolder + @"\Menu-Debug.ini");
            DevelopmentMenuStore = new MenuSettings(SettingsFolder + @"\Menu-Development.ini");

            SettingsMenuStore.Migrate("TcsSlipLimitPct", TcsShareFromSlip(SettingsRepair.OptionsFor("TcsSlipLimitPct"), legacyTcsLimit));
            SettingsMenuStore.Migrate("TcsTaperSpanPct", TcsShareFromSlip(SettingsRepair.OptionsFor("TcsTaperSpanPct"), legacyTcsSpan));

            SettingsMenuStore.Migrate("OverspeedCut", legacyOverspeed == null ? null : (legacyOverspeed.Equals("True", StringComparison.OrdinalIgnoreCase) ? "0.2" : "Off"));

            Log(LogImportance.Info, "Loading per-menu settings (Menu-*.ini) ...");

            ScriptSettings legacySettings = ScriptSettings.Load(SettingsFolder + @"\Menu-Racers.ini");
            foreach (string key in SettingsRepair.DeclaredKeys("Menu-Settings.ini"))
                SettingsMenuStore.Migrate(key, legacySettings.GetValue<string>("MENU", key, null));
            ScriptSettings legacyDebug = ScriptSettings.Load(SettingsFolder + @"\Menu-DevSettings.ini");
            foreach (Options option in DebugToggles.Keys.ToArray())
                DebugMenuStore.Migrate(option.ToString(), legacyDebug.GetValue<string>("MENU", option.ToString(), null));
            ScriptSettings legacyRacers = ScriptSettings.Load(SettingsFolder + @"\Settings.ini");

            SettingsMenuStore.Migrate("GridSorting", legacyRacers.GetValue<string>("RACERS", "GridSorting", null));
            SettingsMenuStore.Migrate("TimeoutSeconds", legacyRacers.GetValue<string>("RACERS", "TimeoutSeconds", null));
            SettingsMenuStore.Migrate("AIRacerAutofix", legacyRacers.GetValue<string>("RACERS", "AIRacerAutofix", null));

            string storedAutofix = SettingsMenuStore.Get("AIRacerAutofix", null);
            if (storedAutofix == "0") SettingsMenuStore.Set("AIRacerAutofix", AutofixMode.Off.ToString());
            else if (storedAutofix == "1") SettingsMenuStore.Set("AIRacerAutofix", AutofixMode.AutoRepair.ToString());
            else if (storedAutofix == "2") SettingsMenuStore.Set("AIRacerAutofix", AutofixMode.Invincible.ToString());

            else if (storedAutofix == "DamageResistant") SettingsMenuStore.Set("AIRacerAutofix", AutofixMode.AutoRepair.ToString());
            Autofix = ParseEnum(SettingsMenuStore.Get("AIRacerAutofix", AutofixMode.AutoRepair.ToString()), AutofixMode.AutoRepair);
            SettingsMenuStore.Migrate("UseMenyooSkins", legacyRacers.GetValue<string>("RACERS", "UseMenyooSkins", null));
            UseMenyooSkins = SettingsMenuStore.GetBool("UseMenyooSkins", UseMenyooSkins);
            string legacyAiNitro = legacyRacers.GetValue<string>("RACERS", "AiNitro", null);
            if (legacyAiNitro != null) NitrousEnabled = !legacyAiNitro.Equals("Never", StringComparison.OrdinalIgnoreCase);
            NitrousEnabled = SettingsMenuStore.GetBool("NitrousEnabled", NitrousEnabled);
            RouteSpeedPoints = SettingsMenuStore.GetBool("RouteSpeedPoints", RouteSpeedPoints);
            ForceFillGrid = SettingsMenuStore.GetBool("ForceFillGrid", ForceFillGrid);
            UseV2Creator = SettingsMenuStore.GetBool("UseV2Creator", UseV2Creator);
            OverspeedCutPerTenthG = ParseOverspeedCut(SettingsMenuStore.Get("OverspeedCut", "0.2"));
            SmartTuning = SettingsMenuStore.GetBool("SmartTuning", SmartTuning);
            CornerOffsetMph = SettingsMenuStore.GetInt("CornerOffset", CornerOffsetMph);
            RouteOffsetMph = SettingsMenuStore.GetInt("RouteOffset", RouteOffsetMph);
            SteerDampingGain = SettingsMenuStore.GetFloat("SteerDampingGain", SteerDampingGain);
            DamperCountersteerMaxDeg = SettingsMenuStore.GetFloat("DamperCountersteerMaxDeg", DamperCountersteerMaxDeg);
            PeakSlipTarget = SettingsMenuStore.GetFloat("SteerCeilingFactor", PeakSlipTarget);
            PeakSlipTargetFullThrottle = SettingsMenuStore.GetFloat("PeakSlipTargetFullThrottle", PeakSlipTargetFullThrottle);
            PeakSlipToleranceDeg = SettingsMenuStore.GetFloat("PeakSlipToleranceDeg", PeakSlipToleranceDeg);
            SlipCutDepthPct = SettingsMenuStore.GetInt("SlipCutDepthPct", SlipCutDepthPct);
            SettingsMenuStore.Migrate("BrakeLearning", legacyBrakeLearning);
            SettingsMenuStore.Migrate("StagedSpawns", legacyStagedSpawns);
            BrakeLearning = SettingsMenuStore.GetBool("BrakeLearning", BrakeLearning);
            CornerSpeedLearning = SettingsMenuStore.GetBool("CornerSpeedLearning", CornerSpeedLearning);
            CornerSpeedLearnNotify = DevelopmentMenuStore.GetBool("CornerSpeedLearnNotify", CornerSpeedLearnNotify);
            SlideBrakeCap = SettingsMenuStore.GetBool("SlideBrakeCap", SlideBrakeCap);
            BrakeLearningNotify = DevelopmentMenuStore.GetBool("BrakeLearningNotify", BrakeLearningNotify);
            ARS.LaneErrorTelemetry = DevelopmentMenuStore.GetBool("LaneErrorTelemetry", ARS.LaneErrorTelemetry);
            SteerTrace = DevelopmentMenuStore.GetBool("SteerTrace", SteerTrace);
            SlipFromMemory = DevelopmentMenuStore.GetBool("SlipFromMemory", SlipFromMemory);
            RouteRadiusFar = SettingsMenuStore.GetBool("RouteRadiusFar", RouteRadiusFar);
            SlidRadiusLeadSeconds = SettingsMenuStore.GetFloat("SlidRadiusLeadSeconds", SlidRadiusLeadSeconds);
            TcsEnabled = SettingsMenuStore.GetBool("TcsEnabled", TcsEnabled);
            AbsEnabled = SettingsMenuStore.GetBool("AbsEnabled", AbsEnabled);
            TcsSlipLimitPct = SettingsMenuStore.GetInt("TcsSlipLimitPct", TcsSlipLimitPct);
            TcsTaperSpanPct = SettingsMenuStore.GetInt("TcsTaperSpanPct", TcsTaperSpanPct);
            DNFUnderTrack = SettingsMenuStore.GetBool("DNFUnderTrack", DNFUnderTrack);
            NoCollision = SettingsMenuStore.GetBool("NoCollision", NoCollision);
            MaxCrestLift = SettingsMenuStore.GetFloat("MaxCrestLift", MaxCrestLift);

            int legacyCrestEffect = retiredPaceSettings.GetValue<int>("MENU", "CrestEffect", -1);
            if (legacyCrestEffect > 0)
            {
                float legacyCap = legacyCrestEffect * 0.01f * 0.2f;
                string rounded = Math.Round(legacyCap, 1).ToString("0.0", CultureInfo.InvariantCulture);
                SettingsMenuStore.Migrate("MaxCrestLift", rounded);
                MaxCrestLift = SettingsMenuStore.GetFloat("MaxCrestLift", MaxCrestLift);
            }
            HillGripEffect = SettingsMenuStore.GetInt("HillGripEffect", 50) * 0.01f;
            RubberbandingPct = SettingsMenuStore.GetInt("Rubberbanding", 100);
            CurrentRubberbandMode = ParseEnum(SettingsMenuStore.Get("RubberbandMode", CurrentRubberbandMode.ToString()), CurrentRubberbandMode);

            StagedSpawns = false;
            TipRate = ParseEnum(SettingsMenuStore.Get("TipRate", TipRate.ToString()), TipRate);
            RaceMenuStore.Migrate("PaceMode", legacyPaceMode);

            string storedMode = RaceMenuStore.Get("PaceMode", null);
            if (string.Equals(storedMode, "Relative", StringComparison.OrdinalIgnoreCase) || string.Equals(storedMode, "Relative To Mine", StringComparison.OrdinalIgnoreCase)) RaceMenuStore.Set("PaceMode", PaceMode.RelativeToMine.ToString());
            CurrentPaceMode = ParseEnum(RaceMenuStore.Get("PaceMode", CurrentPaceMode.ToString()), CurrentPaceMode);
            PaceOffsetScale = RaceMenuStore.GetFloat("PaceOffset", PaceOffsetScale);
            PaceDeviationLimit = ParseDeviationLimit(RaceMenuStore.Get("PaceDeviation", "Off"));
            Log(LogImportance.Info, "Loaded per-menu settings.");

            ScriptSettings legacyDevConfig = ScriptSettings.Load(SettingsFolder + @"\DevConfig.ini");
            SettingsMenuStore.Migrate("Hotkeys", legacyDevConfig.GetValue<string>("GENERAL", "Hotkeys", null));
            SettingsMenuStore.Migrate("LogLevel", legacyDevConfig.GetValue<string>("GENERAL", "LogLevel", null));
            foreach (Options option in DebugToggles.Keys.ToArray())
                DebugMenuStore.Migrate(option.ToString(), legacyDevConfig.GetValue<string>("DEBUG", option.ToString(), null));

            HotkeysEnabled = SettingsMenuStore.GetBool("Hotkeys", HotkeysEnabled);
            MenuModifierKey = ParseMenuHotkey(SettingsMenuStore.GetInt("MenuModifierKey", (int)MenuModifierKey), MenuModifierKey);
            MenuKey = ParseMenuHotkey(SettingsMenuStore.GetInt("MenuKey", (int)MenuKey), MenuKey);
            LogLevel = ParseEnum(SettingsMenuStore.Get("LogLevel", LogLevel.ToString()), LogLevel);
            AiNitroPct = SettingsMenuStore.GetInt("AiNitroPct", AiNitroPct);
            foreach (Options option in DebugToggles.Keys.ToArray())
                DebugToggles[option] = DebugMenuStore.GetBool(option.ToString(), DebugToggles[option]);
            DebugToggles[Options.ReverseRoute] = RaceMenuStore.GetBool("ReverseRoute", DebugToggles[Options.ReverseRoute]);

            NearbyCars = ReadNearbyCarsMode();

            SettingsRepair.CompleteOwnedKeys(RaceMenuStore, SettingsMenuStore, DebugMenuStore, DevelopmentMenuStore);
            SettingsRepair.DeleteLegacyFiles();
            Log(LogImportance.Info, "Checked the Settings folder.");
        }

        public enum LogImportance { Info, Error, Fatal, None }

        public static AutofixMode Autofix = AutofixMode.AutoRepair;

        static int ParseDeviationLimit(string value)
        {
            int limit;
            return int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out limit) && limit > 0 ? limit : 0;
        }

        static float ParseOverspeedCut(string value)
        {
            float rate;
            return float.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out rate) && rate > 0f ? rate : 0f;
        }

        static T ParseEnum<T>(string value, T fallback) where T : struct
        {
            T parsed;
            return Enum.TryParse(value, true, out parsed) && Enum.IsDefined(typeof(T), parsed) ? parsed : fallback;
        }

        static Keys ParseMenuHotkey(int keyCode, Keys fallback)
        {
            Keys key = (Keys)keyCode;
            return MenuHotkeyKeys.Contains(key) ? key : fallback;
        }

        static string MenuHotkeyLabel(Keys key)
        {
            int keyCode = (int)key;
            if (keyCode >= 48 && keyCode <= 57) return ((char)keyCode).ToString() + " (" + keyCode + ")";
            if (keyCode >= 65 && keyCode <= 90) return ((char)keyCode).ToString() + " (" + keyCode + ")";
            if (key == Keys.LShiftKey) return "Left Shift (160)";
            if (key == Keys.RShiftKey) return "Right Shift (161)";
            if (key == Keys.LControlKey) return "Left Control (162)";
            if (key == Keys.RControlKey) return "Right Control (163)";
            if (key == Keys.LMenu) return "Left Alt (164)";
            if (key == Keys.RMenu) return "Right Alt (165)";
            return EnumLabel(key) + " (" + keyCode + ")";
        }

        static string EnumLabel(Enum value)
        {
            string name = value.ToString();
            string label = string.Empty;
            for (int i = 0; i < name.Length; i++)
            {
                if (i > 0 && char.IsUpper(name[i]) && !char.IsUpper(name[i - 1])) label += " ";
                label += name[i];
            }
            return label.Replace("Descendent", "Descending");
        }

        static string[] EnumLabels<T>() where T : struct
        {
            Array values = Enum.GetValues(typeof(T));
            string[] labels = new string[values.Length];
            for (int i = 0; i < values.Length; i++) labels[i] = EnumLabel((Enum)values.GetValue(i));
            return labels;
        }

        static NearbyCarsMode ReadNearbyCarsMode()
        {
            string raw = RaceMenuStore.Get("NearbyCars", NearbyCars.ToString());
            string migrated = raw;
            if (string.Equals(raw, "True", StringComparison.OrdinalIgnoreCase)) migrated = NearbyCarsMode.JoinAsIs.ToString();
            else if (string.Equals(raw, "False", StringComparison.OrdinalIgnoreCase)) migrated = NearbyCarsMode.Ignore.ToString();

            NearbyCarsMode mode = ParseEnum(migrated, NearbyCarsMode.Ignore);
            if (!string.Equals(raw, mode.ToString(), StringComparison.Ordinal)) RaceMenuStore.Set("NearbyCars", mode.ToString());
            return mode;
        }

        const int LogFlushMs = 1000;
        static readonly StringBuilder _logBuffer = new StringBuilder();
        static int _logFlushedAtMs;

        static void FlushLog()
        {
            _logFlushedAtMs = Environment.TickCount;
            if (_logBuffer.Length == 0) return;
            string pending = _logBuffer.ToString();
            _logBuffer.Length = 0;
            try { File.AppendAllText(LogPath, pending); }
            catch (Exception) { }
        }

        public static void Log(LogImportance i, string text)
        {
            if (LogLevel > i) return;
            _logBuffer.Append('\n').Append('[').Append(DateTime.Now).Append("](").Append(i.ToString()).Append("): ").Append(text);
            if (i >= LogImportance.Error || Environment.TickCount - _logFlushedAtMs >= LogFlushMs) FlushLog();
        }

        public static bool CanWeUse(Entity entity)
        {
            return entity != null && entity.Exists();
        }

        void GetPaceSpan(out float min, out float max)
        {
            min = float.MaxValue; max = float.MinValue;
            foreach (float value in ModelPaceIndexCache.Values)
            {
                if (value < min) min = value;
                if (value > max) max = value;
            }
            if (min > max) { min = 0f; max = 200f; }
        }

        bool TryComputePlayerCarPaceIndex(out float pace)
        {
            pace = 0f;
            Vehicle v = Game.Player.Character.CurrentVehicle;
            if (!CanWeUse(v)) return false;
            if (ModelPaceIndexCache.TryGetValue(v.Model.Hash.ToString(), out pace)) return true;
            Model model = v.Model;
            float grip = Function.Call<float>((Hash)0x539DE94D44FDFD0D, model.Hash);
            float topSpeedMph = MpsToMph(Function.Call<float>((Hash)0xF417C2502FFFED43, model.Hash));
            if (grip <= 0f || topSpeedMph <= 0f) return false;
            float accel = Function.Call<float>(Hash.GET_VEHICLE_MODEL_ACCELERATION, model.Hash);
            bool isElectric = IsElectricModel(model.Hash);
            pace = ComputePaceIndex(topSpeedMph, grip, accel, isElectric);
            return !float.IsNaN(pace) && !float.IsInfinity(pace);
        }

        void DisplayHelpTextThisFrame(string text)
        {
            if (HelpMessages.Count > 0) return;
            Function.Call(Hash._SET_TEXT_COMPONENT_FORMAT, "STRING");
            Function.Call(Hash._ADD_TEXT_COMPONENT_STRING, text);
            Function.Call(Hash._DISPLAY_HELP_TEXT_FROM_STRING_LABEL, 0, false, false, -1);
        }

        static bool World3DToScreen2d(Vector3 pos, out Vector2 screen)
        {
            var x2dp = new OutputArgument();
            var y2dp = new OutputArgument();

            bool onScreen = Function.Call<bool>(Hash._WORLD3D_TO_SCREEN2D, pos.X, pos.Y, pos.Z, x2dp, y2dp);
            screen = new Vector2(x2dp.GetResult<float>(), y2dp.GetResult<float>());
            return onScreen;
        }

        public enum DrawTextAlign { Center, Left, Right }

        public enum DrawTextFont { Standard = 0, Cursive = 1, Leaderboard = 3, Condensed = 4, FixedWidthNumbers = 5, Pricedown = 7 }

        static string CardLabel(Racer racer)
        {
            ManeuverType type = racer.ActiveManeuver.Type;
            if (type == ManeuverType.DiveBomb)
                return "DIVEBOMB~n~brake +" + Math.Round(racer.DivebombBrakeBonus * 100f).ToString(CultureInfo.InvariantCulture) + "%";
            if (type == ManeuverType.DefendLane) return "DEFEND";
            if (type == ManeuverType.Yield)
                return "YIELD~n~gas " + Math.Round(Racer.YieldThrottleLevel * 100f).ToString(CultureInfo.InvariantCulture) + "%";
            if (type == ManeuverType.ChillOut)
                return "CHILL~n~" + Math.Round(Racer.ChillStandoffDistance).ToString(CultureInfo.InvariantCulture) + " m";
            return string.Empty;
        }

        string _thrHudTop = string.Empty;
        int _thrHudAt;

        static string ThrottleReasonName(ThrottleReason reason)
        {
            switch (reason)
            {
                case ThrottleReason.Tcs: return "tcs";
                case ThrottleReason.Overspeed: return "off track";
                case ThrottleReason.Rival: return "rival";
                case ThrottleReason.ChillOut: return "chill";
                case ThrottleReason.Yield: return "yield";
                case ThrottleReason.Offtrack: return "off track";
                case ThrottleReason.GridWait: return "grid";
                case ThrottleReason.Countersteer: return "countersteer";
                case ThrottleReason.StuckRecovery: return "recovery";
                case ThrottleReason.Stability: return "stability";
                case ThrottleReason.Kick: return "kick";
                default: return "plan";
            }
        }

        public static string SpeedSourceName(Racer racer)
        {
            SpeedTerm term = racer.ThrottleTerm;
            if (term == SpeedTerm.Corner)
            {
                int index = -1;
                for (int i = 0; i < ARS.Corners.Count; i++)
                    if (ARS.Corners[i].Node == racer.SpeedSourceNode) { index = i; break; }
                return "corner " + (index >= 0 ? "#" + (index + 1) : "?")
                    + " @" + Math.Round(racer.SpeedSourceMetres).ToString(CultureInfo.InvariantCulture) + "m"
                    + " (R" + Math.Round(racer.SpeedSourceRadius).ToString(CultureInfo.InvariantCulture) + ")";
            }
            if (term == SpeedTerm.Route)
                return "route (R" + Math.Round(racer.SpeedSourceRadius).ToString(CultureInfo.InvariantCulture) + ")";
            if (term == SpeedTerm.Standoff) return "standoff";
            if (term == SpeedTerm.GridWait) return "grid";
            if (term == SpeedTerm.Finished) return "finished";
            return "no limit";
        }

        public static string ThrottleCause(ThrottleReason reason, float delta, float wanted, bool slew,
            SpeedTerm term)
        {
            string label;
            if (reason == ThrottleReason.Plan)
            {

                if (wanted >= 0.995f) label = "full";
                else if (delta <= 0f) label = "over " + SpeedTermName(term);
                else if (slew) label = "rising";
                else label = "error " + delta.ToString("0.0", CultureInfo.InvariantCulture) + "/"
                        + Racer.PedalSpeedScale(delta).ToString("0.0", CultureInfo.InvariantCulture);
            }
            else label = ThrottleReasonName(reason);
            return label;
        }

        static string SpeedNumber(float mps)
        {
            return mps >= 900f ? "-" : mps.ToString("0.0", CultureInfo.InvariantCulture);
        }

        static string SpeedTermName(SpeedTerm term)
        {
            switch (term)
            {
                case SpeedTerm.Corner: return "corner";
                case SpeedTerm.Route: return "route";
                case SpeedTerm.Standoff: return "standoff";
                case SpeedTerm.GridWait: return "grid";
                case SpeedTerm.Finished: return "finished";
                case SpeedTerm.Forced: return "forced";
                default: return "free";
            }
        }

        static Color ThrottleColour(float delta)
        {
            float t = Racer.PedalFromSpeedError(delta);
            int r, g, b;
            if (t <= 0f)
            {
                float k = -t;
                r = (int)(235f - 0f * k);
                g = (int)(210f - 150f * k);
                b = (int)(60f + 0f * k);
            }
            else
            {
                r = (int)(235f - 155f * t);
                g = (int)(210f + 15f * t);
                b = (int)(60f + 30f * t);
            }
            return Color.FromArgb(235, r, g, b);
        }

        void DrawThrottleReason(Racer racer)
        {
            if (racer == null || racer.ThrottleRaw >= 0.98f) return;
            if (Game.GameTime >= _thrHudAt)
            {
                _thrHudAt = Game.GameTime + 100;
                string source = SpeedSourceName(racer);
                _thrHudTop = source == "no limit" ? string.Empty : source;
            }
            if (_thrHudTop.Length == 0) return;
            DrawText(new Vector2(0.5f, 0.045f), _thrHudTop, ThrottleColour(racer.ThrottleDelta),
                DrawTextFont.Standard, DrawTextAlign.Center, 0.5f);
        }

        public static void DrawText(Vector3 pos, string t, Color c, float scale)
        {
            if (!World3DToScreen2d(pos, out Vector2 screenInfo)) return;
            Function.Call(Hash._SET_TEXT_ENTRY, "STRING");
            Function.Call(Hash.SET_TEXT_CENTRE, true);
            Function.Call(Hash.SET_TEXT_COLOUR, c.R, c.G, c.B, c.A);
            Function.Call(Hash.SET_TEXT_SCALE, 1f, scale);
            Function.Call(Hash.SET_TEXT_DROP_SHADOW, true);
            Function.Call(Hash.SET_TEXT_FONT, (int)DrawTextFont.Standard);
            Function.Call(Hash._ADD_TEXT_COMPONENT_STRING, t);
            Function.Call(Hash._DRAW_TEXT, screenInfo.X, screenInfo.Y);
        }

        public static void DrawText(Vector2 pos, string t, Color c, DrawTextFont font, DrawTextAlign align, float scale)
        {
            Function.Call(Hash._SET_TEXT_ENTRY, "STRING");
            Function.Call(Hash.SET_TEXT_COLOUR, c.R, c.G, c.B, c.A);
            Function.Call(Hash.SET_TEXT_SCALE, 1f, scale);
            Function.Call(Hash.SET_TEXT_DROP_SHADOW, true);
            Function.Call(Hash.SET_TEXT_JUSTIFICATION, (int)align);
            Function.Call(Hash.SET_TEXT_FONT, (int)font);
            Function.Call(Hash._ADD_TEXT_COMPONENT_STRING, t);
            Function.Call(Hash._DRAW_TEXT, pos.X, pos.Y);
        }

        public static float GetDownforceGsAtSpeed(Racer r, float forwardMs, float lateralMs)
        {
            if (lateralMs <= 0f || float.IsNaN(lateralMs)) return 0f;
            float df = r.Handling.Downforce;

            if (df <= 1.0f)
            {
                float basePerWheel = r.Car.HasBone("spoiler") ? 0.070f : 0.035f;
                return GsOrZero(basePerWheel * lateralMs / 9.8f);
            }

            float topSpeed = Function.Call<float>((Hash)0xF417C2502FFFED43, r.Car.Model.Hash);
            float maxVel = Math.Max(topSpeed, 1f);
            float vFactor = Math.Min(Math.Max(forwardMs, 0f) / (maxVel * 0.9f), 1f);
            vFactor *= vFactor;

            float downForceScale;
            if (df > 100f)
            {
                if (DebugToggles[Options.HighDownforceOnline])
                {
                    float vRatio = Math.Max(vFactor - 0.2f, 0f);
                    downForceScale = (0.3f + 0.7f * vRatio) * (df / 100f);
                }
                else
                {
                    downForceScale = 0.3f;
                }
            }
            else
            {
                downForceScale = vFactor * df;
            }

            bool hasSpoiler = r.Car.HasBone("spoiler") && !r.Car.HasBone("spflap_l") && !r.Car.HasBone("spflap_r");
            float perWheel = hasSpoiler ? 0.035f + 0.070f * downForceScale : 0.035f * downForceScale;

            return GsOrZero(perWheel * lateralMs / 9.8f);
        }

        private static float GsOrZero(float gs) => (float.IsNaN(gs) || gs > 5f) ? 0f : gs;

        public static float GetLateralSpeed(Vehicle v)
        {
            if (!CanWeUse(v)) return 0f;
            Vector3 right = v.RightVector;
            right.Z = 0f;
            float rightLen = right.Length();
            if (rightLen < 0.0001f) return 0f;
            right /= rightLen;
            return Math.Abs(Vector3.Dot(v.Velocity, right));
        }

        public static float GetForwardSpeed(Vehicle v)
        {
            if (!CanWeUse(v)) return 0f;
            Vector3 forward = v.ForwardVector;
            forward.Z = 0f;
            float forwardLen = forward.Length();
            if (forwardLen < 0.0001f) return 0f;
            forward /= forwardLen;
            return Vector3.Dot(v.Velocity, forward);
        }

        static public void DisplayHelpTextTimed(string text, int time)
        {

            Function.Call(Hash._SET_TEXT_COMPONENT_FORMAT, "STRING");
            Function.Call(Hash._ADD_TEXT_COMPONENT_STRING, text);
            Function.Call(Hash._DISPLAY_HELP_TEXT_FROM_STRING_LABEL, 0, false, false, time);
        }

        static public void DisplayHelpText(string text)
        {
            if (HelpMessages.Count > 0) return;
            Function.Call(Hash._SET_TEXT_COMPONENT_FORMAT, "STRING");
            Function.Call(Hash._ADD_TEXT_COMPONENT_STRING, text);
            Function.Call(Hash._DISPLAY_HELP_TEXT_FROM_STRING_LABEL, 0, false, false, -1f);
        }

        VehicleColor[] _randomColors = { VehicleColor.MetallicRed, VehicleColor.MetallicRaceYellow, VehicleColor.MetallicBlue, VehicleColor.MetallicOrange, VehicleColor.MetallicSteelGray };

        List<string> _cachedCandidates = new List<string>();

        enum GridFill { Filled, NoPaceIndex, NoneInBand }

        GridFill SelectGridCandidateModels(int maxcars)
        {
            if (HardcodedRoster != null && HardcodedRoster.Count > 0)
            {
                _cachedCandidates = VehicleSelector.SelectHardcoded(HardcodedRoster, maxcars, GetRandomInt, text => Log(LogImportance.Info, text));
            }
            else
            {

                GetPaceSpan(out float paceMin, out float paceMax);
                if (ModelPaceIndexCache.Count > 0 && !ARS.IsBetween(_resolvedPaceTarget, paceMin, paceMax))
                    Log(LogImportance.Info, "Pace target " + _resolvedPaceTarget + " outside fleet span " + paceMin + ".." + paceMax + " - ranking from the closest end");
                DateTime rankingStarted = DateTime.UtcNow;
                _cachedCandidates = VehicleSelector.SelectClosestByPace(_vehiclePool, ModelPaceIndexCache, maxcars, GetRandomInt, text => Log(LogImportance.Info, text), _resolvedPaceTarget, PaceDeviationLimit);
                Log(LogImportance.Info, "Ranking took " + (int)(DateTime.UtcNow - rankingStarted).TotalMilliseconds + " ms for " + _vehiclePool.Count + " pool files");
                if (_cachedCandidates.Count == 0 && maxcars > 0)
                {

                    if (PaceDeviationLimit > 0 && ModelPaceIndexCache.Count > 0)
                    {
                        Log(LogImportance.Error, "No vehicles within " + PaceDeviationLimit + " PI of the target " + Math.Round(_resolvedPaceTarget) + " - widen Max PI Deviation or the pool");
                        return GridFill.NoneInBand;
                    }
                    Log(LogImportance.Error, "No pace index loaded for the pool - " + _vehiclePool.Count + " pool files, " + ModelPaceIndexCache.Count + " indexed");
                    return GridFill.NoPaceIndex;
                }
                return GridFill.Filled;
            }
            return GridFill.Filled;
        }
        static readonly List<string> _driverNamePool = new List<string>();
        static readonly Random _sillyNameRandom = new Random();

        static void ResetSillyNames()
        {
            _driverNamePool.Clear();
            try
            {

                string names = Path.Combine(ScriptsFolder, "Drivers", "names.txt");
                if (!File.Exists(names)) names = Path.Combine(ScriptsFolder, "sillynames.txt");
                _driverNamePool.AddRange(File.ReadAllLines(names).Select(l => l.Trim()).Where(l => l.Length > 0));
            }
            catch (Exception) { }
            for (int i = _driverNamePool.Count - 1; i > 0; i--) { int j = _sillyNameRandom.Next(i + 1); string t = _driverNamePool[i]; _driverNamePool[i] = _driverNamePool[j]; _driverNamePool[j] = t; }
        }

        static string NextSillyName()
        {
            if (_driverNamePool.Count == 0) return null;
            string name = _driverNamePool[_driverNamePool.Count - 1];
            _driverNamePool.RemoveAt(_driverNamePool.Count - 1);
            return name;
        }

        void LoadGrid(int maxcars)
        {
            SetLoadingPromptText("Loading vehicles...");
            ResetSillyNames();
            Tips.Reset();

            Log(LogImportance.Info, "Loading vehicle models");
            Model LoadVehicleModel(string modelName)
            {
                int modelHash = 0;
                int.TryParse(modelName, out modelHash);
                if (modelHash == 0) Log(LogImportance.Info, "Loading Racer: " + modelName); else Log(LogImportance.Info, "Loading Racer: " + Function.Call<string>(Hash.GET_DISPLAY_NAME_FROM_VEHICLE_MODEL, modelHash));

                Model vehicleModel = new Model(modelName);
                Script.Wait(10);
                if (vehicleModel.IsValid)
                {
                    vehicleModel = new Model(modelName);
                }
                else
                {
                    int hashVehicleModel = 0;
                    int.TryParse(modelName, out hashVehicleModel);
                    vehicleModel = hashVehicleModel;
                }

                int loadTries = 0;
                while (!vehicleModel.IsLoaded && loadTries < 500)
                {
                    vehicleModel.Request();
                    Script.Wait(10);
                    loadTries++;
                }

                if (!vehicleModel.IsLoaded)
                {
                    Log(LogImportance.Error, "Model " + modelName + " failed to load after 5s, skipping.");
                    return vehicleModel;
                }

                return vehicleModel;
            }

            void RandomizeCarColour(Vehicle car)
            {
                if (car.ColorCombinationCount > 2) car.ColorCombination = GetRandomInt(0, car.ColorCombinationCount);
                else
                {
                    VehicleColor c = _randomColors[GetRandomInt(0, _randomColors.Length)];
                    car.PrimaryColor = c;
                    car.SecondaryColor = c;
                    car.PearlescentColor = c;
                }
            }

            bool SpawnRacer(string modelKey)
            {
                int before = Racers.Count;
                Vehicle car = null;
                Ped driverPed = null;
                try
                {
                    Model vehicleModel = LoadVehicleModel(modelKey);
                    if (!vehicleModel.IsLoaded)
                    {
                        Log(LogImportance.Error, "Skipping " + modelKey + " - model not loaded");
                        return false;
                    }

                    car = World.CreateVehicle(vehicleModel, RouteNodes[(Racers.Count + 1) * 10]);
                    car.Heading = (RouteNodes[2] - RouteNodes[0]).ToHeading();
                    car.InstallModKit();

                    RandomizeCarColour(car);
                    if (UseMenyooSkins)
                    {

                        MenyooAppearance.Apply(car);
                    }

                    driverPed = CreateDriverPed(car);
                    if (driverPed == null)
                    {
                        Log(LogImportance.Error, "Skipping " + modelKey + " - no driver ped.");
                        car.Delete();
                        return false;
                    }
                    AddRacer(car, driverPed);
                }
                catch (Exception ex)
                {
                    Log(LogImportance.Error, "Failed to load racer: " + ex.Message);
                    try { if (driverPed != null) driverPed.Delete(); } catch (Exception) { }
                    try { if (car != null) car.Delete(); } catch (Exception) { }
                }
                return Racers.Count > before;
            }

            List<Vehicle> markedCars = MarkedNearbyCars();

            List<string> spawnedKeys = new List<string>();
            foreach (string modelKey in _cachedCandidates)
            {
                if (Racers.Count >= maxcars) break;
                if (SpawnRacer(modelKey)) spawnedKeys.Add(modelKey);
            }

            int cycle = 0;
            int failures = 0;
            while (ForceFillGrid && Racers.Count < maxcars && failures < spawnedKeys.Count)
            {
                bool spawned = SpawnRacer(spawnedKeys[cycle % spawnedKeys.Count]);
                cycle++;
                failures = spawned ? 0 : failures + 1;
            }
            if (Racers.Count < maxcars) Log(LogImportance.Info, "Grid: " + Racers.Count + " of " + maxcars + " cars spawned from " + _cachedCandidates.Count + " candidate(s), Force-Fill " + (ForceFillGrid ? "on" : "off") + ".");
            else if (cycle > 0) Log(LogImportance.Info, "Force-Fill: repeated the pool's models " + cycle + " time(s) to reach the grid target of " + maxcars + ".");

            AdoptNearbyCars(markedCars, maxcars);

            RaceStatus = RaceState.None;
            PlayerParticipating = Racers.Any(r => r.Driver != null && r.Driver.IsPlayer);
            Function.Call(Hash._0x10D373323E5B9C0D);
        }

        Ped CreateDriverPed(Vehicle car, Vector3? spawnAt = null, int maxTries = 500)
        {
            Model driverModel = StreetRacerModels[GetRandomInt(0, StreetRacerModels.Length)];
            Ped driverPed = null;
            try
            {
                Vector3 spawnPos = spawnAt ?? (car.Position + car.RightVector * 5f + car.ForwardVector * 3f);
                driverModel.Request(500);
                int pedHandle = Function.Call<int>(Hash.CREATE_PED, 26, (int)driverModel.Hash, spawnPos.X, spawnPos.Y, spawnPos.Z, car.Heading, false, false);
                driverPed = pedHandle > 0 ? new Ped(pedHandle) : null;
            }
            catch (Exception ex)
            {
                Log(LogImportance.Error, "Failed to create ped: " + ex.Message);
                return null;
            }

            int p = 0;
            while (!CanWeUse(driverPed) && p < maxTries)
            {
                Script.Wait(10);
                try
                {
                    Vector3 retryPos = spawnAt ?? (car.Position + car.RightVector * ((p % 2 == 0 ? 1f : -1f) * 5f) + car.ForwardVector * (3f + (p / 2) * 0.4f));
                    int retryHandle = Function.Call<int>(Hash.CREATE_PED, 26, (int)driverModel.Hash, retryPos.X, retryPos.Y, retryPos.Z, car.Heading, false, false);
                    driverPed = retryHandle > 0 ? new Ped(retryHandle) : null;
                }
                catch (Exception)
                {

                }
                p++;
            }

            if (!CanWeUse(driverPed)) Log(LogImportance.Info, "Ped creation gave up after " + p + " tries for " + car.FriendlyName + " (" + driverModel.Hash + ").");
            return driverPed;
        }

        bool AddRacer(Vehicle car, Ped driverPed)
        {
            if (!CanWeUse(car)) return false;

            Racer r = new Racer(car, driverPed);

            if (car == Game.Player.Character.CurrentVehicle) r.Name = Game.Player.Name;
            else r.Name = NextSillyName() ?? r.Name;

            r._baseName = r.Name;
            r.DriverName = r.Name;

            Racers.Add(r);
            return true;
        }

        List<Vehicle> MarkedNearbyCars()
        {
            if (NearbyCars == NearbyCarsMode.Ignore) return new List<Vehicle>();

            if (_nearbyPreview.Count == 0)
            {
                List<Vehicle> scanned = DetectNearbyCars();
                Log(LogImportance.Info, "Nearby: no marked list (the menu was never open), a scan found " + scanned.Count + ".");
                return scanned;
            }

            List<Vehicle> marked = _nearbyPreview.FindAll(v => CanWeUse(v) && !Racers.Any(r => r.Car != null && r.Car.Exists() && r.Car.Handle == v.Handle));
            Log(LogImportance.Info, "Nearby: adopting from the marked list - " + marked.Count + " of " + _nearbyPreview.Count + " still valid, list is " + (Game.GameTime - _nearbyPreviewMs) + " ms old.");
            if (marked.Count > 0) return marked;

            marked = DetectNearbyCars();
            Log(LogImportance.Info, "Nearby: the marked list validated to nothing, fell back to a scan - " + marked.Count + " found.");
            return marked;
        }

        void AdoptNearbyCars(List<Vehicle> marked, int maxcars)
        {
            if (marked.Count == 0) return;

            int added = 0;
            int noDriver = 0;
            int ghostSeat = 0;
            int unhealthy = 0;
            foreach (Vehicle veh in marked)
            {
                if (Racers.Count >= maxcars + marked.Count) break;
                if (!Racer.IsRaceFit(veh)) { unhealthy++; continue; }
                Ped driver = veh.IsSeatFree(VehicleSeat.Driver) ? null : veh.GetPedOnSeat(VehicleSeat.Driver);
                if (driver != null && !CanWeUse(driver)) { ghostSeat++; driver = null; }
                if (driver == null) driver = CreateDriverPed(veh, null, 30);
                if (driver == null || !CanWeUse(driver) || driver.IsPlayer) { noDriver++; continue; }
                Function.Call(Hash.CLEAR_PED_TASKS_IMMEDIATELY, driver);
                if (AddRacer(veh, driver))
                {
                    Racers[Racers.Count - 1].FromNearby = true;
                    added++;
                }
            }

            Log(LogImportance.Info, "Added " + added + " nearby cars to the grid (" + ghostSeat + " seat(s) reported a driver that does not exist, " + noDriver + " skipped: no usable driver, " + unhealthy + " skipped: not race-fit).");
            if (added == 0) UI.Notify("~o~[ARS]:~w~ Nearby Cars is on, but no car around you could be added - the scan is in ARS.log.");
        }

    }

}
