
#pragma once

#define STATS 1
#define METRICS 0
#define WATCHPOINTS 1
#define BREAKPOINTS 1
#define SYSLOG 1
#define DSPDMA 1
#define HISTORY 1

// Runs the steps that DSPInterpreter::run would skip in an idle loop and
// reports a difference
#define DSP_IDLE_CHECK 0

// PPC JIT: run up to 100 instructions per call into the translated code
// (0: one instruction per call, as reference for comparisons)
#define PPC_BLOCK_JIT 1

// Saves the SPIR-V of the Vulkan renderer to gpu_spirv/ (for spirv-val)
#define GPU_SPIRV_DUMP 0

// Logs where the time of the Vulkan renderer goes: host GPU time per pixel
// shader (timestamp queries), CPU time per part of a draw
#define GPU_VULKAN_PROFILE 0

// Test of the overlapping batches: small ones, whose end is seen a few
// milliseconds late, so that all of them are in use
#define GPU_VULKAN_STRESS 0

// Runs the interpreter for every vertex of GPUVertexShader and compares the
// exports
#define GPU_VERTEX_CHECK 0
