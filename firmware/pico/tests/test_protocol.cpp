#include <cassert>
#include <cstring>
#include <iostream>
#include "../src/protocol.h"

void test_valid_forward() {
    auto cmd = parse_velocity_command("VEL 200 200");
    assert(cmd.valid);
    assert(cmd.left == 200);
    assert(cmd.right == 200);
}

void test_valid_reverse() {
    auto cmd = parse_velocity_command("VEL -100 -100");
    assert(cmd.valid);
    assert(cmd.left == -100);
    assert(cmd.right == -100);
}

void test_valid_turn() {
    auto cmd = parse_velocity_command("VEL -100 100");
    assert(cmd.valid);
    assert(cmd.left == -100);
    assert(cmd.right == 100);
}

void test_valid_zero() {
    auto cmd = parse_velocity_command("VEL 0 0");
    assert(cmd.valid);
    assert(cmd.left == 0);
    assert(cmd.right == 0);
}

void test_valid_max() {
    auto cmd = parse_velocity_command("VEL 255 -255");
    assert(cmd.valid);
    assert(cmd.left == 255);
    assert(cmd.right == -255);
}

void test_invalid_out_of_range_high() {
    auto cmd = parse_velocity_command("VEL 256 0");
    assert(!cmd.valid);
}

void test_invalid_out_of_range_low() {
    auto cmd = parse_velocity_command("VEL 0 -256");
    assert(!cmd.valid);
}

void test_invalid_prefix() {
    auto cmd = parse_velocity_command("STOP 0 0");
    assert(!cmd.valid);
}

void test_invalid_empty() {
    auto cmd = parse_velocity_command("");
    assert(!cmd.valid);
}

void test_invalid_null() {
    auto cmd = parse_velocity_command(nullptr);
    assert(!cmd.valid);
}

void test_invalid_missing_args() {
    auto cmd = parse_velocity_command("VEL 100");
    assert(!cmd.valid);
}

void test_invalid_non_numeric() {
    auto cmd = parse_velocity_command("VEL abc def");
    assert(!cmd.valid);
}

int main() {
    test_valid_forward();
    test_valid_reverse();
    test_valid_turn();
    test_valid_zero();
    test_valid_max();
    test_invalid_out_of_range_high();
    test_invalid_out_of_range_low();
    test_invalid_prefix();
    test_invalid_empty();
    test_invalid_null();
    test_invalid_missing_args();
    test_invalid_non_numeric();

    std::cout << "All 12 protocol tests passed." << std::endl;
    return 0;
}
