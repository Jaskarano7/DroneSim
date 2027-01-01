#include "app/KeyEdge.h"
#include "sim/Simulation.h"

#include <cmath>
#include <cstdio>

static int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL line %d: %s\n", __LINE__, #c); ++failures; } } while (0)

int main()
{
    KeyEdge key;
    CHECK(key.Pressed(true));
    CHECK(!key.Pressed(true));    // held: no repeat
    CHECK(!key.Pressed(false));
    CHECK(key.Pressed(true));

    Simulation s(".");
    CHECK(!s.Armed() && s.Touching() && s.DragOn());

    s.Do(Action::ToggleDrag);
    CHECK(!s.DragOn());
    s.Do(Action::ToggleDrag);

    s.Do(Action::ToggleMission);  // not allowed on the ground
    CHECK(!s.Mission().Active());

    CHECK(!s.CanDo(Action::ToggleMission));
    CHECK(!s.CanDo(Action::StepTarget));

    PilotInput up;
    up.up = true;
    s.Update(up, 0.01);
    CHECK(s.Armed());
    for (int i = 0; i < 500; ++i) s.Update(PilotInput{}, 0.01);
    CHECK(!s.Touching() && s.State().p_W.z > 0.5);

    s.Do(Action::TogglePositionHold);

    CHECK(s.CanDo(Action::ToggleMission));
    CHECK(s.CanDo(Action::StepTarget));

    const double x = s.Target().x;
    s.Do(Action::StepTarget);
    CHECK(std::abs(s.Target().x - x - 1.0) < 1e-9);

    s.Do(Action::Reset);
    CHECK(!s.Armed() && !s.PositionHold() && s.Touching());

    // Defaults are inside their limits.
    SimParams defaults, clamped;
    ClampParams(clamped);
    CHECK(clamped.body.mass == defaults.body.mass);
    CHECK(clamped.motor.k_T == defaults.motor.k_T);

    // Values outside the limits are pulled back.
    s.Params().body.mass = 100.0;
    s.ApplyParams();
    CHECK(s.Params().body.mass == 3.0);

    History history;
    for (int i = 0; i < 700; ++i)
    {
        HistorySample sample{};
        sample[0] = i;
        history.Add(sample);
    }
    CHECK(history.Size() == History::kMax);
    CHECK(history.Get(Channel::Time).front() == 100.0);   // oldest were dropped

    Scene saved = DefaultScene(), loaded;
    CHECK(SaveScene("scene_test.txt", saved));
    CHECK(LoadScene("scene_test.txt", loaded));
    CHECK(loaded.boxes.size() == 3 && loaded.waypoints.size() == 4);
    CHECK(std::abs(loaded.boxes[0].hi.x - 3.4) < 1e-6);

    Simulation t(".");
    Scene empty;
    t.SetScene(empty);
    CHECK(t.Boxes().empty() && t.GetScene().waypoints.empty());

    return failures == 0 ? 0 : 1;
}