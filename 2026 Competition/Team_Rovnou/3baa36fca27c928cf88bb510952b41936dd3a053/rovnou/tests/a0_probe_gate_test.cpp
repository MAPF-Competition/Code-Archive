#include <cassert>

#include "../../src/dp_fork/a0_oracle_probe.h"

namespace {

using DPFork::A0Oracle::Mode;
using DPFork::A0Oracle::ProbeConfigError;

constexpr const char* kRecordConfig =
    "a0_record:120:3:9:0123456789abcdef";
constexpr const char* kInjectConfig =
    "a0_inject:120:7:3:9:0123456789abcdef:"
    "0123456789abcdef:fedcba9876543210:"
    "0000:00010123456789abcdef:00010201";

void test_new_probe_knob_owns_record_and_inject_modes() {
    const auto record = DPFork::A0Oracle::resolve_probe_config(
        kRecordConfig, nullptr);
    assert(record.error == ProbeConfigError::kNone);
    assert(record.config.valid);
    assert(record.config.mode == Mode::kRecord);
    assert(DPFork::A0Oracle::probe_banner_state(record) ==
           std::string_view("record"));

    const auto inject = DPFork::A0Oracle::resolve_probe_config(
        kInjectConfig, "near_commit");
    assert(inject.error == ProbeConfigError::kNone);
    assert(inject.config.valid);
    assert(inject.config.mode == Mode::kInject);
    assert(DPFork::A0Oracle::probe_banner_state(inject) ==
           std::string_view("inject"));
}

void test_unset_and_explicit_off_are_default_off() {
    const auto unset = DPFork::A0Oracle::resolve_probe_config(nullptr, nullptr);
    assert(unset.error == ProbeConfigError::kNone);
    assert(unset.config.valid);
    assert(unset.config.mode == Mode::kOff);
    assert(DPFork::A0Oracle::probe_banner_state(unset) ==
           std::string_view("off"));

    const auto off = DPFork::A0Oracle::resolve_probe_config("off", "p90");
    assert(off.error == ProbeConfigError::kNone);
    assert(off.config.valid);
    assert(off.config.mode == Mode::kOff);
}

void test_old_admission_prefix_is_an_explicit_fail_closed_error() {
    const auto legacy = DPFork::A0Oracle::resolve_probe_config(
        nullptr, kRecordConfig);
    assert(legacy.error == ProbeConfigError::kLegacyAdmissionPrefix);
    assert(!legacy.config.valid);
    assert(legacy.config.mode == Mode::kOff);
    assert(DPFork::A0Oracle::probe_banner_state(legacy) ==
           std::string_view("error"));

    const auto conflicting = DPFork::A0Oracle::resolve_probe_config(
        kInjectConfig, kRecordConfig);
    assert(conflicting.error == ProbeConfigError::kLegacyAdmissionPrefix);
    assert(!conflicting.config.valid);
}

void test_invalid_new_probe_value_fails_closed() {
    const auto invalid = DPFork::A0Oracle::resolve_probe_config(
        "on", "near_commit");
    assert(invalid.error == ProbeConfigError::kInvalidProbeValue);
    assert(!invalid.config.valid);
    assert(invalid.config.mode == Mode::kOff);
    assert(DPFork::A0Oracle::probe_banner_state(invalid) ==
           std::string_view("error"));
}

}  // namespace

int main() {
    test_new_probe_knob_owns_record_and_inject_modes();
    test_unset_and_explicit_off_are_default_off();
    test_old_admission_prefix_is_an_explicit_fail_closed_error();
    test_invalid_new_probe_value_fails_closed();
    return 0;
}
