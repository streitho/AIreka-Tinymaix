/* Copyright 2022 Sipeed Technology Co., Ltd. All Rights Reserved.
 * Adapted for AIreka-Tinymaix on Sipeed M0sense (Bouffalo Lab BL702 RV32IMAFC @ 144 MHz).
 * Licensed under the Apache License, Version 2.0.
 */

#ifndef __TM_PORT_H
#define __TM_PORT_H

#define TM_ARCH_CPU         (0) // pure CPU compute (BL702 RV32IMAFC + HW FPU)
#define TM_ARCH_ARM_SIMD    (1)
#define TM_ARCH_ARM_NEON    (2)
#define TM_ARCH_ARM_MVEI    (3)
#define TM_ARCH_RV32P       (4) // RISC-V P-ext DSP
#define TM_ARCH_RV64V       (5)
#define TM_ARCH_CSKYV2      (6)
#define TM_ARCH_X86_SSE2    (7)

#define TM_OPT0             (0) // least code and RAM
#define TM_OPT1             (1) // speed-optimized unrolled loops
#define TM_OPT2             (2)

/******************************* PORT CONFIG (M0SENSE BL702) **************************/
#ifndef TM_ARCH
#define TM_ARCH         TM_ARCH_CPU
#endif

#ifndef TM_OPT_LEVEL
#define TM_OPT_LEVEL    TM_OPT1
#endif

#ifndef TM_MDL_TYPE
#define TM_MDL_TYPE     TM_MDL_INT8
#endif

#define TM_FASTSCALE    (0)         // BL702 has hardware single-precision RV32F FPU!
#define TM_LOCAL_MATH   (1)         // fast inline _exp() for softmax without heavy libm
#define TM_ENABLE_STAT  (1)         // enable tm_stat() layer & MACs profiler
#define TM_MAX_CSIZE    (256)       // max channels (256 * 4B = 1 KB static BSS)
#define TM_MAX_KSIZE    (5*5)       // max kernel area (5x5)
#define TM_MAX_KCSIZE   (3*3*256)   // max kernel_area * channels (2.3 KB static BSS)

#define TM_INLINE       __attribute__((always_inline)) static inline
#define TM_WEAK         __attribute__((weak))

#define tm_malloc(x)    malloc(x)
#define tm_free(x)      free(x)

#define TM_PRINTF(...)  printf(__VA_ARGS__)
#define TM_DBG(...)     TM_PRINTF("###L%d: ",__LINE__);TM_PRINTF(__VA_ARGS__);
#define TM_DBGL()       TM_PRINTF("###L%d\r\n",__LINE__);

/******************************* HARDWARE MICROSECOND TIMER ***************************/
#if defined(ARCH_RISCV) && !defined(__linux__)
#include <stdint.h>
extern uint64_t bflb_platform_get_time_us(void);
#define TM_GET_US()     ((uint32_t)bflb_platform_get_time_us())
#else
#include <sys/time.h>
#include <time.h>
static inline uint32_t _tm_host_us(void) {
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (uint32_t)((uint64_t)tv.tv_sec * 1000000ULL + (uint64_t)tv.tv_usec);
}
#define TM_GET_US()     (_tm_host_us())
#endif

#define TM_DBGT_INIT()     uint32_t _start,_finish;float _time;_start=TM_GET_US();
#define TM_DBGT_START()    _start=TM_GET_US();
#define TM_DBGT(x)         {_finish=TM_GET_US();\
                            _time = (float)(_finish-_start)/1000.0f;\
                            TM_PRINTF("=== %s: %.3f ms (%lu us)\r\n", (x), _time, (unsigned long)(_finish-_start));\
                            _start=TM_GET_US();}

/******************************* CYCLE PERFORMANCE COUNTER ****************************/
#define TM_EN_PERF 0

#if TM_EN_PERF
    #define TM_GET_TICK(x)     __asm volatile("csrr %0, mcycle" : "=r"(x));
    #define TM_TICK_PERUS      (144) // BL702 @ 144 MHz
    #define TM_PERF_REG(x)     uint64_t x=0;
    #define TM_PERF_EXTREG(x)  extern uint64_t x;
    #define TM_PERF_INIT(x)    uint64_t _##x##_t0, _##x##_t1;
    #define TM_PERF_START(x)   TM_GET_TICK(_##x##_t0);
    #define TM_PERF_ADD(x)     {TM_GET_TICK(_##x##_t1);(x)+=(_##x##_t1-_##x##_t0);TM_GET_TICK(_##x##_t0);};
    #define TM_PERF_PRINT(x)   TM_PRINTF("PERF "#x": %lu us\r\n", (unsigned long)((x)/TM_TICK_PERUS))
#else
    #define TM_GET_TICK(x)
    #define TM_TICK_PERUS
    #define TM_PERF_REG(x)
    #define TM_PERF_EXTREG(x)
    #define TM_PERF_INIT(x)
    #define TM_PERF_START(x)
    #define TM_PERF_ADD(x)
    #define TM_PERF_PRINT(x)
#endif

#endif /* __TM_PORT_H */
