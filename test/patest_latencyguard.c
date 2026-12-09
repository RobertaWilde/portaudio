/** @file
 @brief Deterministic tests for the latency-budget guard.

 The test does not open audio hardware. It validates the frame planner,
 runtime counters, a two-hour simulated performance run under bounded
 scheduling spikes, and the per-callback CPU overhead.
*/

#include <math.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "portaudio.h"
#include "pa_latencyguard.h"
#include "pa_util.h"

#define CHECK( condition ) do { \
        if( !(condition) ) { \
            printf( "FAIL line %d: %s\n", __LINE__, #condition ); \
            ++gFailures; \
        } \
    } while( 0 )

static int gFailures = 0;

static unsigned long gRandomState = 74572UL;

static unsigned long RandomUint( unsigned long limit )
{
    gRandomState = gRandomState * 6364136223846793005UL + 1442695040888963407UL;
    if( limit == 0 )
        return 0;
    return ( gRandomState >> 33 ) % limit;
}


static void TestPlanMathematics( void )
{
    PaUtilLatencyGuardPlan plan;
    PaError error;

    printf( "Test: latency budget planning\n" );

    error = PaUtil_LatencyGuardMakePlan( &plan,
            48000.0, 0.012, 128, 128,
            0.006, 0.0008, 0.002 );
    CHECK( error == paNoError );
    CHECK( plan.budgetFrames == 576 );
    CHECK( plan.periodFrames == 128 );
    CHECK( plan.schedulingFrames == 288 );
    CHECK( plan.callbackWorkFrames == 39 );
    CHECK( plan.safetyFrames == 96 );
    CHECK( plan.requiredMarginFrames == 423 );
    CHECK( plan.latencyFrames == 423 );
    CHECK( plan.bufferFrames == 551 );
    CHECK( plan.feasible != 0 );
    CHECK( fabs( PaUtil_LatencyGuardGetLatencySeconds( &plan )
            - 423.0 / 48000.0 ) < 1e-12 );

    error = PaUtil_LatencyGuardMakePlan( &plan,
            48000.0, 0.002, 64, 64,
            0.006, 0.0008, 0.002 );
    CHECK( error == paBufferTooSmall );
    CHECK( plan.feasible == 0 );
    CHECK( plan.latencyFrames == 423 );
    CHECK( plan.budgetFrames == 96 );

    error = PaUtil_LatencyGuardMakePlan( &plan,
            44100.0, 0.0, 0, 256,
            0.001, 0.0001, 0.0005 );
    CHECK( error == paNoError );
    CHECK( plan.periodFrames == 256 );
    CHECK( plan.budgetFrames == ULONG_MAX );
    CHECK( plan.feasible != 0 );
    CHECK( plan.latencyFrames >= 256 );

    error = PaUtil_LatencyGuardMakePlan( &plan,
            0.0, 0.02, 64, 64, 0.001, 0.0001, 0.001 );
    CHECK( error == paInvalidSampleRate );

    error = PaUtil_LatencyGuardMakePlan( NULL,
            48000.0, 0.02, 64, 64, 0.001, 0.0001, 0.001 );
    CHECK( error == paBadBufferPtr );

    PaUtil_LatencyGuardMakePlan( &plan,
            48000.0, 0.012, 128, 128, 0.006, 0.0008, 0.002 );
    CHECK( fabs( PaUtil_LatencyGuardEffectiveLatencySeconds( &plan, 0.002 )
            - 423.0 / 48000.0 ) < 1e-12 );
    CHECK( PaUtil_LatencyGuardEffectiveLatencySeconds( &plan, 0.020 ) == 0.020 );
    CHECK( PaUtil_LatencyGuardEffectiveLatencySeconds( &plan, 0.0 )
            == PaUtil_LatencyGuardGetLatencySeconds( &plan ) );

    setenv( "PA_LATENCY_GUARD_POLICY", "monitor", 1 );
    CHECK( PaUtil_LatencyGuardReadPolicy() == paUtilLatencyGuardPolicyMonitor );
    setenv( "PA_LATENCY_GUARD_POLICY", "strict", 1 );
    CHECK( PaUtil_LatencyGuardReadPolicy() == paUtilLatencyGuardPolicyStrict );
    setenv( "PA_LATENCY_GUARD_POLICY", "off", 1 );
    CHECK( PaUtil_LatencyGuardReadPolicy() == paUtilLatencyGuardPolicyOff );
    setenv( "PA_LATENCY_GUARD_POLICY", "unknown", 1 );
    CHECK( PaUtil_LatencyGuardReadPolicy() == paUtilLatencyGuardPolicyFloor );
    unsetenv( "PA_LATENCY_GUARD_POLICY" );
    CHECK( PaUtil_LatencyGuardReadPolicy() == paUtilLatencyGuardPolicyFloor );
}


static void TestMonitorStatistics( void )
{
    PaUtilLatencyGuardPlan plan;
    PaUtilLatencyGuardMonitor monitor;
    int i;

    printf( "Test: runtime monitor counters\n" );

    PaUtil_LatencyGuardMakePlan( &plan,
            48000.0, 0.020, 256, 256,
            0.002, 0.0002, 0.001 );
    PaUtil_LatencyGuardInitializeMonitor( &monitor, &plan );

    for( i = 1; i <= 100; ++i )
    {
        double now = (double)i * ( 256.0 / 48000.0 );
        PaUtil_LatencyGuardRecordCallback( &monitor, 256, now, 0.00008, 0 );
    }

    CHECK( monitor.callbackCount == 100 );
    CHECK( monitor.outputUnderflowCount == 0 );
    CHECK( monitor.inputOverflowCount == 0 );
    CHECK( monitor.lateCallbackCount == 0 );
    CHECK( monitor.deadlineMissCount == 0 );
    CHECK( PaUtil_LatencyGuardIsHealthy( &monitor ) );
    CHECK( monitor.workEmaSeconds > 0.0 );
    CHECK( fabs( monitor.maxIntervalSeconds - 256.0 / 48000.0 ) < 1e-12 );

    PaUtil_LatencyGuardRecordCallback( &monitor, 256, 0.5, 0.0001,
            paOutputUnderflow );
    CHECK( monitor.outputUnderflowCount == 1 );
    CHECK( !PaUtil_LatencyGuardIsHealthy( &monitor ) );

    PaUtil_LatencyGuardRecordOutputUnderflow( &monitor );
    PaUtil_LatencyGuardRecordInputOverflow( &monitor );
    CHECK( monitor.outputUnderflowCount == 2 );
    CHECK( monitor.inputOverflowCount == 1 );

    PaUtil_LatencyGuardInitializeMonitor( &monitor, &plan );
    PaUtil_LatencyGuardRecordCallback( &monitor, 256, 1.0, 1.0, 0 );
    CHECK( monitor.deadlineMissCount == 1 );
    CHECK( monitor.observedMaxDemandFrames > plan.latencyFrames );
    CHECK( !PaUtil_LatencyGuardIsHealthy( &monitor ) );

    PaUtil_LatencyGuardRecordCallback( &monitor, 256, -1.0, -1.0, 0 );
    CHECK( monitor.callbackCount == 2 );
}


static unsigned long SimulateMarginRun( unsigned long marginFrames,
        unsigned long periodFrames, unsigned long cycles,
        unsigned long schedulingFramesMax, unsigned long workFramesMax,
        PaUtilLatencyGuardMonitor *monitor )
{
    unsigned long underruns = 0;
    unsigned long i;

    gRandomState = 0x12345678UL ^ ( marginFrames * 2654435761UL );

    for( i = 0; i < cycles; ++i )
    {
        unsigned long workFrames = 4 + RandomUint( workFramesMax > 4
                ? workFramesMax - 4 + 1 : 1 );
        unsigned long schedulingFrames = 1 + RandomUint( schedulingFramesMax );
        unsigned long demandFrames = schedulingFrames + workFrames;
        double now = (double)i * ( (double)periodFrames / 48000.0 );
        double workSeconds = (double)workFrames / 48000.0;

        if( demandFrames > marginFrames )
        {
            ++underruns;
            if( monitor )
                PaUtil_LatencyGuardRecordOutputUnderflow( monitor );
        }

        if( monitor )
            PaUtil_LatencyGuardRecordCallback( monitor, periodFrames, now,
                    workSeconds, 0 );
    }

    return underruns;
}


static void TestTwoHourStress( void )
{
    PaUtilLatencyGuardPlan guardedPlan;
    PaUtilLatencyGuardMonitor guardedMonitor;
    unsigned long guardedCycles;
    unsigned long guardedUnderruns;
    unsigned long naiveCycles;
    unsigned long naiveUnderruns;
    PaError error;

    printf( "Test: two-hour deterministic performance run\n" );

    error = PaUtil_LatencyGuardMakePlan( &guardedPlan,
            48000.0, 0.012, 128, 128,
            0.006, 0.0008, 0.002 );
    CHECK( error == paNoError );

    guardedCycles = (unsigned long)( 2.0 * 3600.0 * 48000.0
            / (double)guardedPlan.periodFrames );
    CHECK( guardedCycles == 2700000UL );

    PaUtil_LatencyGuardInitializeMonitor( &guardedMonitor, &guardedPlan );
    guardedUnderruns = SimulateMarginRun(
            guardedPlan.latencyFrames, guardedPlan.periodFrames,
            guardedCycles, guardedPlan.schedulingFrames,
            guardedPlan.callbackWorkFrames, &guardedMonitor );

    printf( "  guarded: %lu cycles, margin=%lu frames (%.3f ms), "
            "underruns=%lu, max work=%.3f ms\n",
            guardedCycles, guardedPlan.latencyFrames,
            1000.0 * PaUtil_LatencyGuardGetLatencySeconds( &guardedPlan ),
            guardedUnderruns, guardedMonitor.maxWorkSeconds * 1000.0 );

    CHECK( guardedUnderruns == 0 );
    CHECK( guardedMonitor.callbackCount == guardedCycles );
    CHECK( guardedMonitor.outputUnderflowCount == 0 );
    CHECK( PaUtil_LatencyGuardIsHealthy( &guardedMonitor ) );

    /* The old aggressive setting uses a 64-frame (~1.33 ms) queue margin with
       the same bounded scheduler spikes. It must reproduce the failure mode,
       proving that the stress harness can distinguish the two configurations. */
    naiveCycles = (unsigned long)( 2.0 * 3600.0 * 48000.0 / 64.0 );
    naiveUnderruns = SimulateMarginRun( 64, 64, naiveCycles,
            guardedPlan.schedulingFrames, guardedPlan.callbackWorkFrames,
            NULL );
    printf( "  naive  : %lu cycles, margin=64 frames, underruns=%lu\n",
            naiveCycles, naiveUnderruns );
    CHECK( naiveCycles == 5400000UL );
    CHECK( naiveUnderruns > 100000UL );
}


static volatile float gCpuBenchmarkSink = 0.0f;

static float RunSyntheticCallbackCycle( float *phase )
{
    static const float table[256] = { 0 };
    int sample;

    float left = 0.0f;
    float right = 0.0f;

    for( sample = 0; sample < 128; ++sample )
    {
        unsigned int index = (unsigned int)( *phase ) & 255U;
        float value = table[index] + 0.01f * (float)sample;
        left += value;
        right += value * 0.999f;
        *phase += 1.7f;
    }

    return left + right;
}


static void TestCpuOverhead( int detailed )
{
    PaUtilLatencyGuardPlan plan;
    PaUtilLatencyGuardMonitor monitor;
    PaTime start;
    PaTime end;
    double baselineSeconds;
    double guardedSeconds;
    double ratio;
    int iterations = detailed ? 2000000 : 200000;
    int i;
    float baselinePhase = 0.0f;
    float guardedPhase = 0.0f;

    printf( "Test: CPU overhead%s\n", detailed ? " (detailed)" : "" );

    PaUtil_LatencyGuardMakePlan( &plan,
            48000.0, 0.012, 128, 128, 0.006, 0.0008, 0.002 );
    PaUtil_LatencyGuardInitializeMonitor( &monitor, &plan );

    gCpuBenchmarkSink = 0.0f;
    for( i = 0; i < 10000; ++i )
        gCpuBenchmarkSink += RunSyntheticCallbackCycle( &baselinePhase );
    for( i = 0; i < 10000; ++i )
        PaUtil_LatencyGuardRecordCallback( &monitor, 128,
                (double)i * 0.0026667, 0.0001, 0 );

    gCpuBenchmarkSink = 0.0f;
    start = PaUtil_GetTime();
    for( i = 0; i < iterations; ++i )
        gCpuBenchmarkSink += RunSyntheticCallbackCycle( &baselinePhase );
    end = PaUtil_GetTime();
    baselineSeconds = end - start;

    gCpuBenchmarkSink = 0.0f;
    start = PaUtil_GetTime();
    for( i = 0; i < iterations; ++i )
    {
        gCpuBenchmarkSink += RunSyntheticCallbackCycle( &guardedPhase );
        PaUtil_LatencyGuardRecordCallback( &monitor, 128,
                (double)i * 0.0026667, 0.0001, 0 );
    }
    end = PaUtil_GetTime();
    guardedSeconds = end - start;

    /* Both loops execute the same synthetic callback cycle; the guarded loop
       additionally records one O(1) latency-guard sample per cycle. */
    ratio = guardedSeconds / baselineSeconds;
    printf( "  %d cycles: baseline=%.3f ms, guarded=%.3f ms, ratio=%.4f\n",
            iterations, baselineSeconds * 1000.0,
            guardedSeconds * 1000.0, ratio );
    printf( "  guard records=%lu, max work EMA=%.6f ms\n",
            monitor.callbackCount, monitor.workEmaSeconds * 1000.0 );

    CHECK( monitor.callbackCount >= (unsigned long)iterations + 10000 );
    CHECK( ratio < 1.25 );

    if( detailed )
    {
        CHECK( ratio <= 1.10 );
        if( ratio > 1.10 )
            printf( "WARNING: CPU overhead ratio %.4f exceeds 1.10 in this run\n",
                    ratio );
    }
}


int main( int argc, char **argv )
{
    int detailed = ( argc > 1 && strcmp( argv[1], "--bench" ) == 0 );

    TestPlanMathematics();
    TestMonitorStatistics();
    TestTwoHourStress();
    TestCpuOverhead( detailed );

    if( gFailures == 0 )
    {
        printf( "All latency guard tests PASSED.\n" );
        return 0;
    }

    printf( "%d latency guard test check(s) FAILED.\n", gFailures );
    return 1;
}
