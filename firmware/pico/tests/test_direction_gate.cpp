#include <cassert>
#include <iostream>
#include "../src/direction_gate.h"

// The control loop runs every 100 ms and the designed dwell is 100 ms,
// so most tests step time in 100 ms increments, with a few sub-step
// probes to pin down the exact boundary.

void test_first_command_applies_immediately() {
    DirectionGate gate(100);
    assert(gate.apply(120, 0) == 120);

    DirectionGate gate_rev(100);
    assert(gate_rev.apply(-120, 0) == -120);
}

void test_same_direction_passes_through() {
    DirectionGate gate(100);
    assert(gate.apply(100, 0) == 100);
    assert(gate.apply(200, 50) == 200);
    assert(gate.apply(30, 80) == 30);
}

void test_stop_then_same_direction_applies_immediately() {
    DirectionGate gate(100);
    assert(gate.apply(100, 0) == 100);
    assert(gate.apply(0, 50) == 0);
    assert(gate.apply(100, 60) == 100);
}

void test_reversal_inserts_dwell() {
    DirectionGate gate(100);
    assert(gate.apply(150, 0) == 150);
    // Reversal requested: output goes to zero instead of flipping.
    assert(gate.apply(-150, 100) == 0);
    assert(gate.apply(-150, 199) == 0);
    // 100 ms of zero output have elapsed: reverse may be applied.
    assert(gate.apply(-150, 200) == -150);
}

void test_reversal_after_long_stop_applies_immediately() {
    DirectionGate gate(100);
    assert(gate.apply(150, 0) == 150);
    assert(gate.apply(0, 100) == 0);
    // The wheel has already been stopped for 150 ms, which covers
    // the dwell, so the reversal needs no extra stop.
    assert(gate.apply(-150, 250) == -150);
}

void test_reversal_after_short_stop_waits_for_full_dwell() {
    DirectionGate gate(100);
    assert(gate.apply(150, 0) == 150);
    assert(gate.apply(0, 100) == 0);
    // Only 50 ms of stop so far: still gated.
    assert(gate.apply(-150, 150) == 0);
    assert(gate.apply(-150, 199) == 0);
    assert(gate.apply(-150, 200) == -150);
}

void test_flip_back_during_dwell() {
    DirectionGate gate(100);
    assert(gate.apply(150, 0) == 150);
    assert(gate.apply(-150, 100) == 0);
    // Changing back to the original direction is not a reversal.
    assert(gate.apply(150, 150) == 150);
    // Reversing again starts a fresh dwell from this point.
    assert(gate.apply(-150, 200) == 0);
    assert(gate.apply(-150, 300) == -150);
}

void test_latest_request_wins_during_dwell() {
    DirectionGate gate(100);
    assert(gate.apply(150, 0) == 150);
    assert(gate.apply(-150, 100) == 0);
    assert(gate.apply(-60, 150) == 0);
    // When the dwell ends, the most recent request is applied.
    assert(gate.apply(-60, 200) == -60);
}

void test_zero_request_during_dwell_keeps_dwell_start() {
    DirectionGate gate(100);
    assert(gate.apply(150, 0) == 150);
    assert(gate.apply(-150, 100) == 0);
    assert(gate.apply(0, 150) == 0);
    // The output has been zero since t=100, so the dwell is already
    // satisfied at t=200; it is not restarted by the zero request.
    assert(gate.apply(-150, 200) == -150);
}

void test_notify_stopped_measures_dwell_from_external_stop() {
    DirectionGate gate(100);
    assert(gate.apply(150, 0) == 150);
    // The command watchdog stops the drive outside the gate.
    gate.notify_stopped(300);
    assert(gate.apply(-150, 350) == 0);
    assert(gate.apply(-150, 400) == -150);
}

void test_unreported_external_stop_stays_conservative() {
    DirectionGate gate(100);
    assert(gate.apply(150, 0) == 150);
    // Without notify_stopped() the gate cannot know the output was
    // zero during the silence, so it enforces a full dwell from the
    // reversal request. This fails safe, never the other way.
    assert(gate.apply(-150, 1000) == 0);
    assert(gate.apply(-150, 1100) == -150);
}

void test_wheels_are_independent() {
    DirectionGate left(100);
    DirectionGate right(100);
    assert(left.apply(100, 0) == 100);
    assert(right.apply(100, 0) == 100);
    // Only the left wheel reverses; the right wheel is unaffected.
    assert(left.apply(-100, 100) == 0);
    assert(right.apply(120, 100) == 120);
    assert(left.apply(-100, 200) == -100);
}

void test_reset_forgets_direction() {
    DirectionGate gate(100);
    assert(gate.apply(150, 0) == 150);
    gate.reset();
    assert(gate.apply(-150, 10) == -150);
}

void test_zero_dwell_passes_reversal_through() {
    DirectionGate gate(0);
    assert(gate.apply(150, 0) == 150);
    assert(gate.apply(-150, 10) == -150);
}

int main() {
    test_first_command_applies_immediately();
    test_same_direction_passes_through();
    test_stop_then_same_direction_applies_immediately();
    test_reversal_inserts_dwell();
    test_reversal_after_long_stop_applies_immediately();
    test_reversal_after_short_stop_waits_for_full_dwell();
    test_flip_back_during_dwell();
    test_latest_request_wins_during_dwell();
    test_zero_request_during_dwell_keeps_dwell_start();
    test_notify_stopped_measures_dwell_from_external_stop();
    test_unreported_external_stop_stays_conservative();
    test_wheels_are_independent();
    test_reset_forgets_direction();
    test_zero_dwell_passes_reversal_through();
    std::cout << "All direction gate tests passed!" << std::endl;
    return 0;
}
