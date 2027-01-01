#pragma once

#include <DirectXMath.h>
#include <algorithm>
#include <cmath>

enum class CameraView { Home, Top, Side, Back };

// Orbit camera for a right-handed, Z-up world.
// yaw   : rotation around +Z (radians)
// pitch : elevation above the XY plane (radians)
class Camera
{
public:
    DirectX::XMMATRIX View() const
    {
        using namespace DirectX;
        return XMMatrixLookAtRH(Position(), XMLoadFloat3(&m_target), XMVectorSet(0, 0, 1, 0));
    }

    DirectX::XMMATRIX Proj(float aspect) const
    {
        return DirectX::XMMatrixPerspectiveFovRH(m_fovY, aspect, m_near, m_far);
    }

    // Look at this point. Orbit angle and zoom distance stay the same.
    void Follow(const DirectX::XMFLOAT3& point) { m_target = point; }

    // Place the camera behind a drone that is heading 'yaw' [rad].
    void LookFromBehind(float yaw) { m_yaw = yaw + DirectX::XM_PI; }
    // Rotate around the target, keeping pitch and distance.
    void Turn(float radians) { m_yaw += radians; }

    // Jump to a fixed viewing angle. Home also resets target and zoom.
    void SetView(CameraView view)
    {
        switch (view)
        {
        case CameraView::Home:
            m_target = { 0.0f, 0.0f, 0.5f };
            m_distance = 6.0f;
            m_yaw = -2.4f;
            m_pitch = 0.5f;
            break;
        case CameraView::Top:  m_yaw = DirectX::XM_PI;      m_pitch = 1.55f; break;
        case CameraView::Side: m_yaw = -DirectX::XM_PIDIV2; m_pitch = 0.05f; break;
        case CameraView::Back: m_yaw = DirectX::XM_PI;      m_pitch = 0.3f;  break;
        }
    }

    // Mouse deltas are in pixels.
    void Orbit(float dx, float dy)
    {
        m_yaw -= dx * 0.005f;
        m_pitch += dy * 0.005f;
        m_pitch = std::clamp(m_pitch, -1.55f, 1.55f);   // stay just short of straight up/down
    }

    void Pan(float dx, float dy)
    {
        using namespace DirectX;
        XMVECTOR target = XMLoadFloat3(&m_target);
        XMVECTOR forward = XMVector3Normalize(target - Position());
        XMVECTOR right = XMVector3Normalize(XMVector3Cross(forward, XMVectorSet(0, 0, 1, 0)));
        XMVECTOR camUp = XMVector3Cross(right, forward);

        const float k = m_distance * 0.0015f;
        target = target - right * (dx * k) + camUp * (dy * k);
        XMStoreFloat3(&m_target, target);
    }

    // wheelNotches: +1 per notch scrolled forward (zoom in).
    void Zoom(float wheelNotches)
    {
        m_distance *= std::pow(0.9f, wheelNotches);
        m_distance = std::clamp(m_distance, 0.5f, 500.0f);
    }

private:
    DirectX::XMVECTOR Position() const
    {
        using namespace DirectX;
        const float cp = std::cos(m_pitch);
        XMVECTOR offset = XMVectorSet(cp * std::cos(m_yaw), cp * std::sin(m_yaw), std::sin(m_pitch), 0.0f);
        return XMLoadFloat3(&m_target) + offset * m_distance;
    }

    DirectX::XMFLOAT3 m_target = { 0.0f, 0.0f, 0.5f };
    float m_yaw = -2.4f;
    float m_pitch = 0.5f;
    float m_distance = 6.0f;
    float m_fovY = DirectX::XM_PIDIV4;   // 45 degrees
    float m_near = 0.1f;
    float m_far = 1000.0f;
};