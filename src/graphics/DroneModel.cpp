#include "graphics/DroneModel.h"

using namespace DirectX;

namespace
{
    // Dimensions in metres (roughly a 450-class frame).
    constexpr float kBodyHalfX = 0.06f, kBodyHalfY = 0.06f, kBodyHalfZ = 0.025f;
    constexpr float kNoseHalfX = 0.02f, kNoseHalfY = 0.04f, kNoseHalfZ = 0.015f;
    constexpr float kArmLength = 0.225f;                       // centre to motor axis
    constexpr float kArmHalfY = 0.010f, kArmHalfZ = 0.008f;
    constexpr float kMotorRadius = 0.08f, kMotorHalfHeight = 0.005f;
    constexpr float kMotorZ = 0.03f;                           // motor disc height above the arm plane

    const XMFLOAT4 kBodyColor = { 0.15f, 0.15f, 0.18f, 1.0f };
    const XMFLOAT4 kFrontColor = { 1.00f, 0.45f, 0.10f, 1.0f };   // nose + front arms (orange)
    const XMFLOAT4 kRearColor = { 0.30f, 0.30f, 0.36f, 1.0f };
    const XMFLOAT4 kMotorColor = { 0.65f, 0.72f, 0.80f, 1.0f };
}

DroneModel::DroneModel(ID3D11Device* device)
    : m_body(device, MakeBoxData(kBodyHalfX, kBodyHalfY, kBodyHalfZ))
    , m_nose(device, MakeBoxData(kNoseHalfX, kNoseHalfY, kNoseHalfZ))
    , m_arm(device, MakeBoxData(kArmLength * 0.5f, kArmHalfY, kArmHalfZ))
    , m_motor(device, MakeCylinderData(kMotorRadius, kMotorHalfHeight, 32))
{}

void DroneModel::Draw(MeshRenderer& r, FXMMATRIX bodyToWorld) const
{
    r.Draw(m_body, bodyToWorld, kBodyColor);
    r.Draw(m_nose, XMMatrixTranslation(kBodyHalfX + kNoseHalfX, 0.0f, 0.0f) * bodyToWorld, kFrontColor);

    // Motor angles measured from +X towards +Y: 45 = front-left, 135 = rear-left,
    // 225 = rear-right, 315 = front-right.
    for (int i = 0; i < 4; ++i)
    {
        const float angle = XMConvertToRadians(45.0f + 90.0f * i);
        const bool  front = (i == 0 || i == 3);

        // Row-vector convention: local transform first, then rotate about body Z, then body->world.
        const XMMATRIX arm = XMMatrixTranslation(kArmLength * 0.5f, 0.0f, 0.0f) * XMMatrixRotationZ(angle);
        const XMMATRIX motor = XMMatrixTranslation(kArmLength, 0.0f, kMotorZ) * XMMatrixRotationZ(angle);

        r.Draw(m_arm, arm * bodyToWorld, front ? kFrontColor : kRearColor);
        r.Draw(m_motor, motor * bodyToWorld, kMotorColor);
    }
}