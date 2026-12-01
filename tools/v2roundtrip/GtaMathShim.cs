// Headless shim: the shipped BiarcGenerator.cs imports GTA.Math.Vector3, which lives in
// the game assembly. This provides exactly the surface the generator touches (a 3-float
// constructor and X/Y/Z fields) so the REAL generator links into an offline test and
// nothing about its behaviour is re-implemented here.
namespace GTA.Math
{
    public struct Vector3
    {
        public float X, Y, Z;
        public Vector3(float x, float y, float z) { X = x; Y = y; Z = z; }
    }
}
