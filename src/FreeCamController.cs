// The free camera that flies the authored track without a car.
using GTA;
using GTA.Math;
using GTA.Native;
using System;

namespace ARS
{
    public class FreeCamController
    {
        readonly ARS _ars;
        bool _droneMode = true;
        bool _isActive = false;
        int _previousViewMode = -1;
        Vector3 _movement = Vector3.Zero;
        float _intendedHeight = 4f;

        public FreeCamController(ARS ars)
        {
            _ars = ars;
        }

        public bool IsActive => _isActive;

        public void Update(bool routeEditorActive, bool v2Editor, int routeNodeCount)
        {
            if (World.RenderingCamera == null && ARS.HideHudMode) ARS.HideHudMode = false;
            if (!ARS.CanWeUse(ARS.FreeCamRide)) return;

            if (!_isActive && ARS.FreeCamRide.Position.DistanceTo(Game.Player.Character.Position) > 100f)
                ARS.FreeCamRide.Position = Game.Player.Character.Position + new Vector3(0, 0, 20);

            if (!_isActive)
            {
                _movement = Vector3.Zero;
                return;
            }

            Ped ped = Game.Player.Character;
            if (ped == null || !ped.Exists() || ped.IsDead || ped.IsInVehicle())
            {
                Toggle();
                return;
            }

            Function.Call(Hash.HIDE_HUD_AND_RADAR_THIS_FRAME, true);
            if (Game.IsControlJustPressed(2, Control.Detonate)) ARS.HideHudMode = !ARS.HideHudMode;

            if (!DrawInstructions(routeEditorActive, v2Editor, routeNodeCount)) return;

            Game.DisableControlThisFrame(0, Control.Attack);
            Game.DisableControlThisFrame(0, Control.Aim);
            Game.DisableControlThisFrame(0, Control.NextCamera);
            Game.DisableControlThisFrame(0, Control.Sprint);
            Game.DisableControlThisFrame(0, Control.Jump);
            Game.DisableControlThisFrame(0, Control.Phone);

            if (Game.IsControlJustPressed(2, Control.Jump))
            {
                if (_ars.TimeScale < 1.0f)
                {
                    _ars.TimeScale = 1.0f;
                    Game.TimeScale = 1.0f;
                }
                else
                {
                    Function.Call(Hash._START_SCREEN_EFFECT, "FocusOut", 500, false);
                    _ars.TimeScale = 0.5f;
                    Game.TimeScale = 0.5f;
                }
            }

            ARS.FreeCamRide.Position += _movement * ARS.Clamp(60 / Game.FPS, 1, 10);
            ARS.FreeCamRide.Rotation = new Vector3(0f, 0f, ARS.FreeCamRide.Rotation.Z);
            ARS.FreeCamRide.Rotation += new Vector3(0, 0, GameplayCamera.RelativeHeading);

            float moveStep = 0.01f;
            float heightAboveGround = ARS.FreeCamRide.HeightAboveGround;
            Game.Player.Character.Position = ARS.FreeCamRide.Position + new Vector3(0, 0, -1.5f);
            Game.Player.Character.Rotation = ARS.FreeCamRide.Rotation + new Vector3(0, 0, 180f);

            bool decayMovement = true;
            if (_movement.Length() < 7f)
            {
                if (!_droneMode) moveStep = 0.02f;
                if (Game.IsControlPressed(2, Control.Sprint)) moveStep += 0.05f;

                if (GameplayCamera.IsRendering)
                {
                    if (Game.IsControlJustPressed(2, Control.NextCamera))
                    {
                        _droneMode = !_droneMode;
                        if (_droneMode) _intendedHeight = ARS.FreeCamRide.HeightAboveGround;
                    }

                    if (Game.IsControlPressed(2, Control.Context)) _intendedHeight += 0.2f;
                    if (Game.IsControlPressed(2, Control.Cover)) _intendedHeight -= 0.2f;
                    if (Game.IsControlPressed(2, Control.VehicleAccelerate))
                    {
                        decayMovement = false;
                        _movement += (_droneMode ? Game.Player.Character.ForwardVector : GameplayCamera.Direction) * moveStep;
                    }
                    if (Game.IsControlPressed(2, Control.VehicleBrake))
                    {
                        decayMovement = false;
                        _movement -= (_droneMode ? Game.Player.Character.ForwardVector : GameplayCamera.Direction) * moveStep;
                    }
                    if (Game.IsControlPressed(2, Control.MoveLeftOnly))
                    {
                        decayMovement = false;
                        _movement += Game.Player.Character.RightVector * -moveStep;
                    }
                    if (Game.IsControlPressed(2, Control.MoveRightOnly))
                    {
                        decayMovement = false;
                        _movement += Game.Player.Character.RightVector * moveStep;
                    }
                }

                if (_droneMode)
                {
                    if (_intendedHeight < 2f) _intendedHeight = 2f;
                    if (heightAboveGround > 0f)
                    {
                        float difference = _intendedHeight - heightAboveGround;
                        if (Math.Abs(difference) > 1f)
                        {
                            _movement += new Vector3(0, 0, ARS.Clamp(difference / 200, -0.1f, 0.1f));
                            _movement.Z = ARS.Clamp(_movement.Z, -0.5f, 0.5f);
                        }
                        _movement.Z *= 0.9f;
                    }
                }
            }

            if (decayMovement) ApplyMovementDecay(moveStep, heightAboveGround);
        }

        public void Toggle()
        {
            if (_isActive)
            {
                _isActive = false;

                if (_previousViewMode >= 0)
                {
                    Function.Call(Hash.SET_FOLLOW_PED_CAM_VIEW_MODE, _previousViewMode);
                    _previousViewMode = -1;
                }
                Game.Player.Character.Heading = ARS.FreeCamRide.Heading;
                Game.Player.Character.IsVisible = true;
                Game.Player.Character.HasGravity = true;
                Game.Player.Character.HasCollision = true;
                Game.Player.Character.Position = ARS.FreeCamRide.Position - new Vector3(0, 0, ARS.FreeCamRide.HeightAboveGround);
                _ars.TimeScale = 1.0f;
                Game.TimeScale = 1.0f;
                return;
            }

            if (!ARS.CanWeUse(ARS.FreeCamRide)) return;
            _previousViewMode = Function.Call<int>(Hash.GET_FOLLOW_PED_CAM_VIEW_MODE);

            if (_previousViewMode >= 0 && _previousViewMode != 4)
                Function.Call(Hash.SET_FOLLOW_PED_CAM_VIEW_MODE, 4);

            _isActive = true;
            ARS.FreeCamRide.HasGravity = false;
            Game.Player.Character.HasGravity = false;
            Game.Player.Character.IsVisible = false;
            Game.Player.Character.HasCollision = false;
        }

        bool DrawInstructions(bool routeEditorActive, bool v2Editor, int routeNodeCount)
        {
            if (ARS.InstructionalScaleform == null) ARS.InstructionalScaleform = new Scaleform("INSTRUCTIONAL_BUTTONS");
            if (!ARS.InstructionalScaleform.IsLoaded) return false;

            ARS.InstructionalScaleform.CallFunction("CLEAR_ALL", true);
            ARS.InstructionalScaleform.CallFunction("CREATE_CONTAINER");
            // The V2 creator's container carries its own instructions below; V1's are
            // skipped for it so the scaleform flow stays alive without advertising
            // V1 controls that do nothing in the V2 editor.
            if (routeEditorActive && !v2Editor)
            {
                if (routeNodeCount > 0)
                {
                    if (Game.IsControlPressed(2, Control.Sprint))
                        SetInstruction(0, Control.Aim, "Delete last ten nodes");
                    else
                    {
                        SetInstruction(2, Control.Attack, "Apply Section");
                        SetInstruction(1, Control.Aim, "Delete last node");
                        SetInstruction(0, Control.Sprint, "More options");
                    }
                }
                else
                {
                    SetInstruction(2, Control.Attack, "Place Start Line");
                    SetInstruction(1, Control.WeaponWheelPrev, "Widen");
                    SetInstruction(0, Control.WeaponWheelNext, "Tighten");
                }
            }
            else if (routeEditorActive && v2Editor)
            {
                SetInstruction(2, Control.Attack, "Place Anchor / Apply Span");
                SetInstruction(1, Control.Aim, "Delete Last Span");
                SetInstruction(0, Control.WeaponWheelPrev, "Widen / Tighten");
            }
            else
            {
                SetInstruction(0, Control.NextCamera, _droneMode ? "Freecam Mode" : "Drone Mode");
                SetInstruction(1, Control.Detonate, "Hide Hud");
                SetInstruction(2, Control.Jump, "Slow Mo");
            }
            ARS.InstructionalScaleform.CallFunction("DRAW_INSTRUCTIONAL_BUTTONS", 0);
            if (!ARS.HideHudMode) ARS.InstructionalScaleform.Render2D();
            return true;
        }

        void SetInstruction(int slot, Control control, string text)
        {
            ARS.InstructionalScaleform.CallFunction("SET_DATA_SLOT", slot,
                Function.Call<string>(Hash._0x0499D7B09FC9B407, 2, (int)control), text);
        }

        void ApplyMovementDecay(float moveStep, float heightAboveGround)
        {
            float multiplier = _droneMode && _movement.Length() > 0.2f ? 1 - (moveStep * 0.5f) : 1 - (moveStep * 2f);
            _movement.X *= multiplier;
            _movement.Y *= multiplier;
            if (!_droneMode || Math.Abs(heightAboveGround) < 1f) _movement.Z *= 1 - (moveStep * 2f);
        }
    }
}
