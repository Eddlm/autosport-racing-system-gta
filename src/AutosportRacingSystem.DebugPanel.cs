// Developer panel: the screen-space bars for pedal, speed, margins and the Gs floor, plus the bottom-centre steering square.
using GTA;
using GTA.Math;
using GTA.Native;
using System;
using System.Drawing;
using System.Globalization;

namespace ARS
{
    public partial class ARS
    {
        const float DebugPanelLeft = 0.3875f;
        const float DebugPanelRight = 0.6125f;
        const float DebugPanelTop = 0f;
        const float DebugPanelBottom = 0.225f;
        const int PedalBars = 3;
        const float PanelBarGap = 0.003f;
        // APEX/ROUT difference bars: target speed minus current speed, centred on the midline, saturating
        // at ±30 mph (13.4112 m/s) in both directions from that centre.
        const float SpeedDeltaFullSpanMps = 13.4112f;
        static readonly Color ThrottleAppliedColour = Color.LimeGreen;
        static readonly Color NitrousThrottleColour = Color.FromArgb(80, 170, 255);
        static readonly Color ThrottleBoundColour = Color.FromArgb(235, 210, 60);
        static readonly Color BrakeBarColour = Color.Red;
        static readonly Color SpeedMarginColour = Color.Orange;
        static readonly Color FollowedSpeedColour = Color.DodgerBlue;
        static readonly Color PanelLabelColour = Color.White;
        const float SpeedSentinelMps = 998f;
        static readonly string[] PanelLabels = { "THR", "CONF", "STB", "APEX", "ROUT", "BRAKE" };
        // Bottom-centre steering square: the focus car's applied steering input, centre-out.
        const float SteerSquareLeft = 0.35f;
        const float SteerSquareRight = 0.65f;
        const float SteerSquareTop = 0.94f;
        const float SteerSquareBottom = 1.0f;

        public static void DrawScreenRect(float left, float top, float right, float bottom, Color colour)
        {

            // DRAW_RECT takes the centre and the full size, and arg 9 is bStereo: the engine takes 9, the docs list 8.
            Function.Call(Hash.DRAW_RECT, (left + right) * 0.5f, (top + bottom) * 0.5f, right - left, bottom - top, colour.R, colour.G, colour.B, colour.A, false);
        }

        public static void DrawDebugPanel(Racer racer)
        {
            DrawScreenRect(DebugPanelLeft, DebugPanelTop, DebugPanelRight, DebugPanelBottom, Color.Black);
            const int PanelColumns = 6;
            float barWidth = (DebugPanelRight - DebugPanelLeft - (PanelColumns - 1) * PanelBarGap) / PanelColumns;
            float speed = racer != null && CanWeUse(racer.Car) ? ARS.GetForwardSpeed(racer.Car) : 0f;
            DrawPanelBars(racer, barWidth, speed);
            DrawPanelLabels(racer, barWidth);
            DrawScreenRect(SteerSquareLeft, SteerSquareTop, SteerSquareRight, SteerSquareBottom, Color.Black);
            if (racer != null)
            {
                float targetFraction = Math.Min(Math.Max(racer.PeakSlipTargetCurrent, 0f), 1f);
                DrawSteerBar(racer.Control.SteerInput, targetFraction, racer.SteerSlipCapped);
            }
        }

        static void DrawSteerBar(float steerInput, float allowedFraction = 1f, bool slipCapped = false)
        {
            /* Centre-out bar - positive input fills left, negative fills right. */
            // Allowed-envelope band first, behind the applied steer.
            allowedFraction = Math.Min(Math.Max(allowedFraction, 0f), 1f);
            float centre = (SteerSquareLeft + SteerSquareRight) * 0.5f;
            float halfWidth = (SteerSquareRight - SteerSquareLeft) * 0.5f;
            float top = SteerSquareTop + (SteerSquareBottom - SteerSquareTop) * 0.0f;
            float bottom = SteerSquareTop + (SteerSquareBottom - SteerSquareTop) * 1.0f;
            float allowedHalf = halfWidth * allowedFraction;
            DrawScreenRect(centre - allowedHalf, top, centre + allowedHalf, bottom, Color.FromArgb(120, 0, 0, 255));
            /* Centre-out bar - positive input fills left, negative fills right */
            float level = Math.Min(Math.Max(steerInput, -1f), 1f);
            float edge = centre - level * halfWidth;
            Color inputColour = slipCapped ? Color.Red : Color.White;
            DrawScreenRect(Math.Min(centre, edge), top, Math.Max(centre, edge), bottom, inputColour);
            DrawScreenRect(centre - 0.0008f, top, centre + 0.0008f, bottom, Color.FromArgb(60, 60, 60));
        }

        static void DrawPanelBars(Racer racer, float barWidth, float speed)
        {
            if (racer == null) return;
            DrawBar(racer.ThrottleSmooth, racer.NitrousWouldAllow ? NitrousThrottleColour : ThrottleAppliedColour, barWidth, 0);
            DrawBar(racer.ThrottleConfidence, racer.ThrottleConfidenceApplying ? ThrottleAppliedColour : Color.Gray, barWidth, 1);
            DrawHangingBar(racer.TcsSmooth, ThrottleBoundColour, barWidth, 0);
            DrawBar(racer.StabSmooth, ThrottleBoundColour, barWidth, 2);
            SpeedTerm followed = racer.ThrottleTerm;
            // A fine readable midline across the two speed columns: the zero of "target differs from speed".
            // Drawn after the bars so it stays in front of them; dim grey, because black on the black
            // panel is invisible and a bright line would fight the bars it marks.
            float band = DebugPanelBottom - DebugPanelTop;
            float mid = (DebugPanelTop + DebugPanelBottom) * 0.5f;
            float speedLeft = DebugPanelLeft + PedalBars * (barWidth + PanelBarGap);
            float speedRight = DebugPanelLeft + (PedalBars + 2) * (barWidth + PanelBarGap) - PanelBarGap;
            // No corner in range: cornerArrival sits at its 998 sentinel, and a delta against it pins the
            // bar to "wants much more" — the honest draw is no bar at all until a corner plan exists.
            if (racer.CornerArrivalMps < 998f) DrawDeltaBar(racer.CornerArrivalMps - speed, followed == SpeedTerm.Corner ? FollowedSpeedColour : SpeedMarginColour, barWidth, PedalBars);
            DrawDeltaBar(racer.RouteTermMps - speed, followed == SpeedTerm.Route ? FollowedSpeedColour : SpeedMarginColour, barWidth, PedalBars + 1);
            DrawBar(racer.BrakeSmooth, BrakeBarColour, barWidth, PedalBars + 2);
            DrawScreenRect(speedLeft, mid - band * 0.008f, speedRight, mid + band * 0.008f, Color.FromArgb(60, 60, 60));
        }

        static void DrawBar(float input, Color colour, float barWidth, int bar)
        {
            float top = DebugPanelBottom - Math.Min(Math.Max(input, 0f), 1f) * (DebugPanelBottom - DebugPanelTop);
            float left = DebugPanelLeft + bar * (barWidth + PanelBarGap);
            DrawScreenRect(left, top, left + barWidth, DebugPanelBottom, colour);
        }

        static void DrawHangingBar(float level, Color colour, float barWidth, int bar)
        {
            float bottom = DebugPanelTop + (1f - Math.Min(Math.Max(level, 0f), 1f)) * (DebugPanelBottom - DebugPanelTop);
            float left = DebugPanelLeft + bar * (barWidth + PanelBarGap);
            DrawScreenRect(left, DebugPanelTop, left + barWidth, bottom, colour);
        }

        static void DrawDeltaBar(float marginMps, Color colour, float barWidth, int bar)
        {
            float clamped = Math.Min(Math.Max(marginMps, -SpeedDeltaFullSpanMps), SpeedDeltaFullSpanMps);
            float halfBand = (DebugPanelBottom - DebugPanelTop) * 0.5f;
            float mid = (DebugPanelTop + DebugPanelBottom) * 0.5f;
            float top = mid - (clamped >= 0f ? clamped / SpeedDeltaFullSpanMps : 0f) * halfBand;
            float bottom = mid + (clamped < 0f ? -clamped / SpeedDeltaFullSpanMps : 0f) * halfBand;
            float left = DebugPanelLeft + bar * (barWidth + PanelBarGap);
            DrawScreenRect(left, top, left + barWidth, bottom, colour);
        }

        static void DrawPanelLabels(Racer racer, float barWidth)
        {
            const float PanelLabelY = 0.204f;
            const float PanelLabelScale = 0.2625f;
            const float PanelIntendedY = 0.006f;
            const float PanelIntendedScale = 0.225f;
            const float PanelRadiusY = 0.024f;
            const float PanelRadiusScale = 0.195f;
            SpeedTerm followed = racer != null ? racer.ThrottleTerm : SpeedTerm.None;
            for (int i = 0; i < PanelLabels.Length; i++)
            {
                bool followedHere = i == PedalBars && followed == SpeedTerm.Corner
                    || i == PedalBars + 1 && followed == SpeedTerm.Route;
                Color colour = followedHere ? FollowedSpeedColour : PanelLabelColour;
                float centreX = DebugPanelLeft + i * (barWidth + PanelBarGap) + barWidth * 0.5f;
                DrawText(new Vector2(centreX, PanelLabelY), PanelLabels[i], colour, DrawTextFont.Standard, DrawTextAlign.Center, PanelLabelScale);
                if (racer == null || i != PedalBars && i != PedalBars + 1) continue;
                bool cornerColumn = i == PedalBars;
                float intended = cornerColumn ? racer.CornerArrivalMps : racer.RouteTermMps;
                string intendedMph = intended >= SpeedSentinelMps ? "-" : ARS.MpsToMph(intended).ToString("0", CultureInfo.InvariantCulture) + " MPH";
                DrawText(new Vector2(centreX, PanelIntendedY), intendedMph, colour, DrawTextFont.Standard, DrawTextAlign.Center, PanelIntendedScale);
                float radius = cornerColumn ? racer.CornerArrivalRadius : racer.LiveRouteRadius;
                string radiusText = radius >= SpeedSentinelMps || radius <= 0f ? "-" : Math.Round(radius).ToString("0", CultureInfo.InvariantCulture) + "r";
                DrawText(new Vector2(centreX, PanelRadiusY), radiusText, colour, DrawTextFont.Standard, DrawTextAlign.Center, PanelRadiusScale);
            }
        }

        void ProbeTopEnd()
        {
            int now = Game.GameTime;
            if (now - _probeLastMs < 1000) return;
            Vehicle car = Game.Player.Character.CurrentVehicle;
            if (!CanWeUse(car)) return;

            float mps = car.Speed;
            string dMps = "--";
            if (_probeLastMs >= 0)
            {
                float dt = (now - _probeLastMs) * 0.001f;
                dMps = ((mps - _probeLastMps) / dt).ToString("+0.00;-0.00", CultureInfo.InvariantCulture);
            }
            _probeLastMs = now;
            _probeLastMps = mps;

            string perWheel;
            float thrustG = VehicleMemory.DriveForceG(car, out perWheel);
            Log(LogImportance.Error, "[TOPEND] " + MpsToMph(mps).ToString("0.0", CultureInfo.InvariantCulture) + "mph"
                + " d" + dMps + "mps"
                + " thr " + VehicleMemory.GetThrottle(car).ToString("0.00", CultureInfo.InvariantCulture)
                + " thrustG " + thrustG.ToString("0.000", CultureInfo.InvariantCulture)
                + " wheelsG[" + perWheel + "]"
                + " drag " + VehicleMemory.GetDragCoeff(car).ToString("0.000000", CultureInfo.InvariantCulture)
                + " flatVel " + VehicleMemory.GetFlatVel(car).ToString("0.00", CultureInfo.InvariantCulture)
                + " estMph " + MpsToMph(EngineTopSpeed(car)).ToString("0.0", CultureInfo.InvariantCulture));
        }

        int _probeLastMs = -1;
        float _probeLastMps;

    }
}
