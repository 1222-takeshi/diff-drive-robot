#include <cassert>
#include <iostream>
#include "../src/encoder_diag.h"
#include "../src/protocol.h"

// --- EncoderDiag: cumulative counting ---

void test_initially_inactive_and_zero() {
    EncoderDiag diag;
    assert(!diag.active());
    assert(diag.left_total() == 0);
    assert(diag.right_total() == 0);
}

void test_add_while_inactive_is_ignored() {
    EncoderDiag diag;
    diag.add(20, 20);
    assert(diag.left_total() == 0);
    assert(diag.right_total() == 0);
}

void test_enter_activates_and_zeroes() {
    EncoderDiag diag;
    diag.enter();
    assert(diag.active());
    assert(diag.left_total() == 0);
    assert(diag.right_total() == 0);
}

void test_add_accumulates_both_sides() {
    EncoderDiag diag;
    diag.enter();
    diag.add(3, 5);
    diag.add(17, 15);
    diag.add(0, 1);
    assert(diag.left_total() == 20);
    assert(diag.right_total() == 21);
}

void test_zero_clears_totals_and_stays_active() {
    EncoderDiag diag;
    diag.enter();
    diag.add(20, 20);
    diag.zero();
    assert(diag.active());
    assert(diag.left_total() == 0);
    assert(diag.right_total() == 0);
    diag.add(20, 19);
    assert(diag.left_total() == 20);
    assert(diag.right_total() == 19);
}

void test_exit_keeps_totals_readable_and_stops_counting() {
    EncoderDiag diag;
    diag.enter();
    diag.add(20, 20);
    diag.exit();
    assert(!diag.active());
    assert(diag.left_total() == 20);
    assert(diag.right_total() == 20);
    diag.add(5, 5);
    assert(diag.left_total() == 20);
    assert(diag.right_total() == 20);
}

void test_reenter_zeroes_totals() {
    EncoderDiag diag;
    diag.enter();
    diag.add(20, 20);
    diag.exit();
    diag.enter();
    assert(diag.active());
    assert(diag.left_total() == 0);
    assert(diag.right_total() == 0);
}

// --- parse_diag_command ---

void test_parse_on() {
    assert(parse_diag_command("DIAG ON") == DiagCommand::kOn);
}

void test_parse_off() {
    assert(parse_diag_command("DIAG OFF") == DiagCommand::kOff);
}

void test_parse_zero() {
    assert(parse_diag_command("DIAG ZERO") == DiagCommand::kZero);
}

void test_parse_read() {
    assert(parse_diag_command("DIAG READ") == DiagCommand::kRead);
}

void test_parse_vel_line_is_none() {
    assert(parse_diag_command("VEL 100 100") == DiagCommand::kNone);
}

void test_parse_unknown_diag_is_none() {
    assert(parse_diag_command("DIAG FOO") == DiagCommand::kNone);
    assert(parse_diag_command("DIAG") == DiagCommand::kNone);
}

void test_parse_trailing_space_is_none() {
    assert(parse_diag_command("DIAG ON ") == DiagCommand::kNone);
}

void test_parse_empty_and_null_are_none() {
    assert(parse_diag_command("") == DiagCommand::kNone);
    assert(parse_diag_command(nullptr) == DiagCommand::kNone);
}

int main() {
    test_initially_inactive_and_zero();
    test_add_while_inactive_is_ignored();
    test_enter_activates_and_zeroes();
    test_add_accumulates_both_sides();
    test_zero_clears_totals_and_stays_active();
    test_exit_keeps_totals_readable_and_stops_counting();
    test_reenter_zeroes_totals();

    test_parse_on();
    test_parse_off();
    test_parse_zero();
    test_parse_read();
    test_parse_vel_line_is_none();
    test_parse_unknown_diag_is_none();
    test_parse_trailing_space_is_none();
    test_parse_empty_and_null_are_none();

    std::cout << "All 15 encoder diag tests passed." << std::endl;
    return 0;
}
