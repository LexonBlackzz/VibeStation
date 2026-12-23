#pragma once

#include <string>

// Checks the GTE, MDEC, timers, SPU and controller port against documented
// PlayStation behaviour. The GTE and MDEC cases compare with values logged on a
// real console (hw_accuracy_vectors.inc). No BIOS or disc needed.
// Returns 0 when every test passes.
int run_hw_accuracy_tests();
