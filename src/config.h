
#pragma once

#define STATS 1
#define METRICS 0
#define WATCHPOINTS 1
#define BREAKPOINTS 1
#define SYSLOG 1
#define DSPDMA 1
#define HISTORY 1

// PPC JIT: run up to 100 instructions per call into the translated code
// (0: one instruction per call, as reference for comparisons)
#define PPC_BLOCK_JIT 1

// Saves the SPIR-V of the Vulkan renderer to gpu_spirv/ (for spirv-val)
#define GPU_SPIRV_DUMP 0
