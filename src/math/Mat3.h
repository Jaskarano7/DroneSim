#pragma once

#include <cmath>

#include "math/Vec3.h"

// 3x3 matrix, row-major storage, double precision.
// Convention: column vectors, v_out = M * v_in. For a rotation matrix R_WB,
// column j is body axis j written in world coordinates.
// This header must NOT include anything from DirectX or the graphics module.
namespace sim
{

    struct Mat3
    {
        // m[row][col]. Default is the ZERO matrix; use Identity() for identity.
        double m[3][3] = {};
    };

    // The identity matrix
    inline Mat3 Identity()
    {
        Mat3 I{};
        I.m[0][0] = 1.0;
        I.m[1][1] = 1.0;
        I.m[2][2] = 1.0;
        return I;
    }

    // Build a matrix whose columns are c0, c1, c2
    inline Mat3 FromColumns(const Vec3& c0, const Vec3& c1, const Vec3& c2)
    {
        Mat3 M{};
        M.m[0][0] = c0.x; M.m[1][0] = c0.y; M.m[2][0] = c0.z;
        M.m[0][1] = c1.x; M.m[1][1] = c1.y; M.m[2][1] = c1.z;
        M.m[0][2] = c2.x; M.m[1][2] = c2.y; M.m[2][2] = c2.z;
        return M;
    }

    // Column j (0..2) as a vector
    inline Vec3 Column(const Mat3& M, int j)
    {
        return Vec3{ M.m[0][j], M.m[1][j], M.m[2][j] };
    }

    // Row i (0..2) as a vector
    inline Vec3 Row(const Mat3& M, int i)
    {
        return Vec3{ M.m[i][0], M.m[i][1], M.m[i][2] };
    }

    // M * v : output component i is (row i of M) dot v
    inline Vec3 operator*(const Mat3& M, const Vec3& v)
    {
        return Vec3{ Dot(Row(M, 0), v), Dot(Row(M, 1), v), Dot(Row(M, 2), v) };
    }

    // A * B : entry (i, j) is (row i of A) dot (column j of B)
    inline Mat3 operator*(const Mat3& A, const Mat3& B)
    {
        Mat3 C{};
        for (int i = 0; i < 3; ++i)
        {
            for (int j = 0; j < 3; ++j)
            {
                for (int k = 0; k < 3; ++k)
                {
                    C.m[i][j] += A.m[i][k] * B.m[k][j];
                }
            }
        }
        return C;
    }

    // Swap rows and columns
    inline Mat3 Transpose(const Mat3& M)
    {
        Mat3 T{};
        for (int i = 0; i < 3; ++i)
        {
            for (int j = 0; j < 3; ++j)
            {
                T.m[i][j] = M.m[j][i];
            }
        }
        return T;
    }

    // det(M) = Dot(c0, Cross(c1, c2))
    inline double Determinant(const Mat3& M)
    {
        return Dot(Column(M, 0), Cross(Column(M, 1), Column(M, 2)));
    }

    // Rotation about +X by angleRad (radians), positive = right-hand rule.
    //   [ 1   0     0   ]
    //   [ 0  cos  -sin  ]
    //   [ 0  sin   cos  ]
    inline Mat3 RotX(double angleRad)
    {
        const double c = std::cos(angleRad);
        const double s = std::sin(angleRad);
        Mat3 R{};
        R.m[0][0] = 1.0;
        R.m[1][1] = c;   R.m[1][2] = -s;
        R.m[2][1] = s;   R.m[2][2] = c;
        return R;
    }

    // Rotation about +Y by angleRad (radians).
    //   [  cos  0  sin ]
    //   [   0   1   0  ]
    //   [ -sin  0  cos ]
    inline Mat3 RotY(double angleRad)
    {
        const double c = std::cos(angleRad);
        const double s = std::sin(angleRad);
        Mat3 R{};
        R.m[0][0] = c;   R.m[0][2] = s;
        R.m[1][1] = 1.0;
        R.m[2][0] = -s;  R.m[2][2] = c;
        return R;
    }

    // Rotation about +Z by angleRad (radians).
    //   [ cos  -sin  0 ]
    //   [ sin   cos  0 ]
    //   [  0     0   1 ]
    inline Mat3 RotZ(double angleRad)
    {
        const double c = std::cos(angleRad);
        const double s = std::sin(angleRad);
        Mat3 R{};
        R.m[0][0] = c;   R.m[0][1] = -s;
        R.m[1][0] = s;   R.m[1][1] = c;
        R.m[2][2] = 1.0;
        return R;
    }

} // namespace sim