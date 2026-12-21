#pragma once

#include "math/Vec3.h"
#include "math/Mat3.h"
#include "math/Quat.h"

// Frame conversions between PX4 (NED world, FRD body) and the simulator
// (ENU-like world, FLU body). See docs/conventions.md.
//
// These are pure maths. ONLY the future PX4 adapter may include this header:
// the simulation core never converts conventions.
//
// All conversions are changes of basis: the drone does not move, the same
// arrows just get renamed. Both matrices have determinant +1 (they are
// rotations, not mirrors) and are their own inverse.
namespace sim
{

    // FRD <-> FLU (body frames): (x, y, z) -> (x, -y, -z)
    inline Mat3 FrdToFluMatrix()
    {
        Mat3 C{};
        C.m[0][0] = 1.0;
        C.m[1][1] = -1.0;
        C.m[2][2] = -1.0;
        return C;
    }

    // NED <-> ENU (world frames): (n, e, d) -> (e, n, -d)
    inline Mat3 NedToEnuMatrix()
    {
        Mat3 C{};
        C.m[0][1] = 1.0;
        C.m[1][0] = 1.0;
        C.m[2][2] = -1.0;
        return C;
    }

    // ---- Vectors ----------------------------------------------------------------

    // Body-frame vectors (accelerometer, gyro, body velocity, ...)
    inline Vec3 FrdToFlu(const Vec3& v_FRD) { return Vec3{ v_FRD.x, -v_FRD.y, -v_FRD.z }; }
    inline Vec3 FluToFrd(const Vec3& v_FLU) { return Vec3{ v_FLU.x, -v_FLU.y, -v_FLU.z }; }

    // World-frame vectors (position, velocity, ...)
    inline Vec3 NedToEnu(const Vec3& v_NED) { return Vec3{ v_NED.y, v_NED.x, -v_NED.z }; }
    inline Vec3 EnuToNed(const Vec3& v_ENU) { return Vec3{ v_ENU.y, v_ENU.x, -v_ENU.z }; }

    // ---- Orientation ------------------------------------------------------------

    // PX4 gives R_NED_FRD (FRD body coordinates -> NED world coordinates).
    // We store R_ENU_FLU (FLU body coordinates -> ENU world coordinates).
    //   R_ENU_FLU = C_ENU_NED * R_NED_FRD * C_FRD_FLU
    // World conversion on the LEFT, body conversion on the RIGHT.
    inline Mat3 OrientationNedFrdToEnuFlu(const Mat3& R_NED_FRD)
    {
        return NedToEnuMatrix() * R_NED_FRD * FrdToFluMatrix();
    }

    // The reverse direction. Both conversion matrices are their own inverse, so the
    // formula has the same shape.
    inline Mat3 OrientationEnuFluToNedFrd(const Mat3& R_ENU_FLU)
    {
        return NedToEnuMatrix() * R_ENU_FLU * FrdToFluMatrix();
    }

    // Quaternion versions: go through the matrix.
    inline Quat OrientationNedFrdToEnuFlu(const Quat& q_NED_FRD)
    {
        return QuatFromMat3(OrientationNedFrdToEnuFlu(ToMat3(Normalized(q_NED_FRD))));
    }

    inline Quat OrientationEnuFluToNedFrd(const Quat& q_ENU_FLU)
    {
        return QuatFromMat3(OrientationEnuFluToNedFrd(ToMat3(Normalized(q_ENU_FLU))));
    }

} // namespace sim