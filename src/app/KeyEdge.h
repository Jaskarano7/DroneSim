#pragma once

// Turns "key is down" into "key was just pressed".
class KeyEdge
{
public:
    bool Pressed(bool down)
    {
        const bool pressed = down && !m_wasDown;
        m_wasDown = down;
        return pressed;
    }

private:
    bool m_wasDown = false;
};