/** @file
 @brief Unit test for device clock drift estimation (pa_clockdrift.c).

 Covers zero drift, device pause, callback latency jitter, device switching,
 out-of-bounds alarms, drift compensation, non-monotonic timestamps, buffer
 processor integration and the per-callback performance budget.

 The test uses simulated time and does not require audio hardware.
*/

#include <math.h>
#include <stdio.h>

#include "portaudio.h"
#include "pa_clockdrift.h"
#include "pa_process.h"
#include "pa_util.h"

#define SAMPLE_RATE 48000.0
#define BYTES_PER_FRAME 4.0                      /* 2 channels * 16 bit */
#define NOMINAL_BPS (SAMPLE_RATE * BYTES_PER_FRAME)
#define CALLBACK_PERIOD 0.01                     /* 100 callbacks per second */
#define CALLBACK_FRAMES (SAMPLE_RATE * CALLBACK_PERIOD)
#define CALLBACK_BYTES (NOMINAL_BPS * CALLBACK_PERIOD)

#define DEVICE_A 3
#define DEVICE_B 7

static int gTestFailures = 0;

#define CHECK(cond) do { \
        if( !(cond) ) { \
            printf( "FAIL line %d: %s\n", __LINE__, #cond ); \
            ++gTestFailures; \
        } \
    } while( 0 )


/* ---- alarm callback recording ---- */

#define MAX_ALARM_EVENTS 32

typedef struct {
    PaDeviceIndex device;
    double driftRate;
    int outOfBounds;
} AlarmEvent;

static AlarmEvent gAlarmEvents[MAX_ALARM_EVENTS];
static int gAlarmEventCount;

static void AlarmCallback( PaDeviceIndex device, double driftRate,
        int outOfBounds, void *userData )
{
    (void)userData;
    if( gAlarmEventCount < MAX_ALARM_EVENTS )
    {
        gAlarmEvents[gAlarmEventCount].device = device;
        gAlarmEvents[gAlarmEventCount].driftRate = driftRate;
        gAlarmEvents[gAlarmEventCount].outOfBounds = outOfBounds;
    }
    ++gAlarmEventCount;
}


/* Deterministic pseudo-random in [0,1) for jitter simulation. */
static unsigned long gRandomState = 12345;
static double Random01( void )
{
    gRandomState = gRandomState * 6364136223846793005UL + 1442695040888963407UL;
    return (double)( gRandomState >> 33 ) / 2147483648.0;
}


/* Simulate @p seconds of callbacks where the device clock runs at
 @p deviceRate relative to the system clock (1.0 = no drift). Latency jitter
 is bounded noise on each callback timestamp: the callback fires early or
 late, but the noise does not accumulate over time. Returns the simulated
 system time after the run. */
static double RunCallbacks( PaUtilClockDriftTable *table, PaDeviceIndex device,
        double startTime, double seconds, double deviceRate, double jitter )
{
    double deviceTime = 0.0;
    double t = startTime;

    while( deviceTime < seconds )
    {
        double noise = 0.0;

        deviceTime += CALLBACK_PERIOD;
        if( jitter > 0.0 )
            noise = jitter * CALLBACK_PERIOD * ( 2.0 * Random01() - 1.0 );

        t = startTime + deviceTime / deviceRate + noise;
        PaUtil_ClockDriftUpdate( table, device, CALLBACK_FRAMES, CALLBACK_BYTES,
                NOMINAL_BPS, t );
    }

    return t;
}


static void TestZeroDrift( void )
{
    PaUtilClockDriftTable table;
    const PaUtilClockDriftEntry *entry;
    double t;

    printf( "Test: zero drift\n" );
    PaUtil_ClockDriftInitializeTable( &table, 0, 0, AlarmCallback, 0 );
    gAlarmEventCount = 0;

    /* No estimate yet: the rate defaults to 1.0 and compensation is a no-op. */
    CHECK( PaUtil_ClockDriftGetRate( &table, DEVICE_A ) == 1.0 );
    CHECK( PaUtil_ClockDriftCompensateFrames( &table, DEVICE_A, 1000 ) == 1000 );
    CHECK( !PaUtil_ClockDriftIsOutOfBounds( &table, DEVICE_A ) );

    t = RunCallbacks( &table, DEVICE_A, 1.0, 30.0, 1.0, 0.0 );
    (void)t;

    entry = PaUtil_ClockDriftGetEntry( &table, DEVICE_A );
    CHECK( entry != 0 );
    CHECK( entry->device == DEVICE_A );
    CHECK( fabs( entry->driftRate - 1.0 ) < 1e-9 );
    CHECK( fabs( entry->sampleCount - CALLBACK_FRAMES * 3000 ) < 1.0 );
    CHECK( fabs( entry->byteCount - CALLBACK_BYTES * 3000 ) < 1.0 );
    CHECK( entry->systemTime > 30.0 && entry->systemTime <= 31.0 + CALLBACK_PERIOD );
    CHECK( !PaUtil_ClockDriftIsOutOfBounds( &table, DEVICE_A ) );
    CHECK( gAlarmEventCount == 0 );
    CHECK( PaUtil_ClockDriftCompensateFrames( &table, DEVICE_A, 1000 ) == 1000 );
}


static void TestDevicePause( void )
{
    PaUtilClockDriftTable table;
    double t;

    printf( "Test: device pause\n" );
    PaUtil_ClockDriftInitializeTable( &table, 0, 0, AlarmCallback, 0 );
    gAlarmEventCount = 0;

    t = RunCallbacks( &table, DEVICE_A, 1.0, 10.0, 1.0, 0.0 );
    CHECK( fabs( PaUtil_ClockDriftGetRate( &table, DEVICE_A ) - 1.0 ) < 1e-9 );

    /* The device pauses for 60 seconds: no callbacks arrive, then the system
       time jumps forward. The pause must not corrupt the estimate. */
    t += 60.0;
    t = RunCallbacks( &table, DEVICE_A, t, 10.0, 1.0, 0.0 );
    (void)t;

    CHECK( fabs( PaUtil_ClockDriftGetRate( &table, DEVICE_A ) - 1.0 ) < 1e-9 );
    CHECK( !PaUtil_ClockDriftIsOutOfBounds( &table, DEVICE_A ) );
    CHECK( gAlarmEventCount == 0 );
}


static void TestCallbackJitter( void )
{
    PaUtilClockDriftTable table;
    double rate;

    printf( "Test: callback latency jitter\n" );
    PaUtil_ClockDriftInitializeTable( &table, 0, 0, AlarmCallback, 0 );
    gAlarmEventCount = 0;

    /* +/-40% callback latency jitter with a perfectly nominal device clock. */
    RunCallbacks( &table, DEVICE_A, 1.0, 60.0, 1.0, 0.4 );

    rate = PaUtil_ClockDriftGetRate( &table, DEVICE_A );
    CHECK( fabs( rate - 1.0 ) < 0.002 );
    CHECK( !PaUtil_ClockDriftIsOutOfBounds( &table, DEVICE_A ) );
    CHECK( gAlarmEventCount == 0 );
}


static void TestDeviceSwitch( void )
{
    PaUtilClockDriftTable table;
    double t;

    printf( "Test: device switch\n" );
    PaUtil_ClockDriftInitializeTable( &table, 0, 0, AlarmCallback, 0 );
    gAlarmEventCount = 0;

    /* Device A runs 2% fast and goes out of bounds. */
    t = RunCallbacks( &table, DEVICE_A, 1.0, 10.0, 1.02, 0.0 );
    CHECK( PaUtil_ClockDriftIsOutOfBounds( &table, DEVICE_A ) );

    /* Switching to device B creates an independent row; it must not inherit
       device A's estimate or alarm. */
    t = RunCallbacks( &table, DEVICE_B, t, 10.0, 1.0, 0.0 );

    CHECK( fabs( PaUtil_ClockDriftGetRate( &table, DEVICE_B ) - 1.0 ) < 1e-9 );
    CHECK( !PaUtil_ClockDriftIsOutOfBounds( &table, DEVICE_B ) );
    CHECK( PaUtil_ClockDriftGetRate( &table, DEVICE_A ) > 1.01 );
    CHECK( PaUtil_ClockDriftIsOutOfBounds( &table, DEVICE_A ) );

    /* An explicit reset clears only the selected device. */
    PaUtil_ClockDriftResetDevice( &table, DEVICE_A );
    CHECK( PaUtil_ClockDriftGetRate( &table, DEVICE_A ) == 1.0 );
    CHECK( !PaUtil_ClockDriftIsOutOfBounds( &table, DEVICE_A ) );
    CHECK( PaUtil_ClockDriftGetEntry( &table, DEVICE_A )->sampleCount == 0.0 );
    CHECK( fabs( PaUtil_ClockDriftGetRate( &table, DEVICE_B ) - 1.0 ) < 1e-9 );
}


static void TestOutOfBoundsAlarm( void )
{
    PaUtilClockDriftTable table;
    double t;

    printf( "Test: out-of-bounds alarm\n" );
    PaUtil_ClockDriftInitializeTable( &table, 0, 0, AlarmCallback, 0 );
    gAlarmEventCount = 0;

    /* Device 2% fast with the default 0.5% threshold. */
    t = RunCallbacks( &table, DEVICE_A, 1.0, 5.0, 1.02, 0.0 );
    CHECK( PaUtil_ClockDriftIsOutOfBounds( &table, DEVICE_A ) );
    CHECK( gAlarmEventCount == 1 );
    CHECK( gAlarmEvents[0].device == DEVICE_A );
    CHECK( gAlarmEvents[0].outOfBounds == 1 );
    CHECK( gAlarmEvents[0].driftRate > 1.01 );

    /* Returning to nominal must clear the alarm exactly once. */
    t = RunCallbacks( &table, DEVICE_A, t, 30.0, 1.0, 0.0 );
    (void)t;
    CHECK( !PaUtil_ClockDriftIsOutOfBounds( &table, DEVICE_A ) );
    CHECK( gAlarmEventCount == 2 );
    CHECK( gAlarmEvents[1].outOfBounds == 0 );

    /* A 1% slow device also trips the alarm. */
    gAlarmEventCount = 0;
    RunCallbacks( &table, DEVICE_B, 1.0, 5.0, 0.99, 0.0 );
    CHECK( PaUtil_ClockDriftIsOutOfBounds( &table, DEVICE_B ) );
    CHECK( gAlarmEventCount == 1 );
    CHECK( gAlarmEvents[0].driftRate < 0.995 );
}


static void TestCompensation( void )
{
    PaUtilClockDriftTable table;

    printf( "Test: drift compensation\n" );
    PaUtil_ClockDriftInitializeTable( &table, 0, 0, 0, 0 );

    /* A 1% slow device delivers 1000 device frames in the time that would
       nominally contain 1010 frames. */
    RunCallbacks( &table, DEVICE_A, 1.0, 10.0, 0.99, 0.0 );
    CHECK( PaUtil_ClockDriftCompensateFrames( &table, DEVICE_A, 1000 ) == 1010 );

    RunCallbacks( &table, DEVICE_B, 1.0, 10.0, 1.01, 0.0 );
    CHECK( PaUtil_ClockDriftCompensateFrames( &table, DEVICE_B, 1000 ) == 990 );
}


static void TestNonMonotonicTime( void )
{
    PaUtilClockDriftTable table;
    double rate;

    printf( "Test: zero/negative time deltas\n" );
    PaUtil_ClockDriftInitializeTable( &table, 0, 0, 0, 0 );

    PaUtil_ClockDriftUpdate( &table, DEVICE_A, CALLBACK_FRAMES, CALLBACK_BYTES,
            NOMINAL_BPS, 1.0 );
    PaUtil_ClockDriftUpdate( &table, DEVICE_A, CALLBACK_FRAMES, CALLBACK_BYTES,
            NOMINAL_BPS, 1.0 ); /* same timestamp */
    PaUtil_ClockDriftUpdate( &table, DEVICE_A, CALLBACK_FRAMES, CALLBACK_BYTES,
            NOMINAL_BPS, 0.5 ); /* backwards */
    RunCallbacks( &table, DEVICE_A, 1.0, 5.0, 1.0, 0.0 );

    rate = PaUtil_ClockDriftGetRate( &table, DEVICE_A );
    CHECK( rate == rate ); /* no NaN */
    CHECK( fabs( rate - 1.0 ) < 1e-9 );
}


/* ---- buffer processor integration ---- */

#define MAX_OBSERVED_CALLBACKS 8

static double gObservedSampleCounts[MAX_OBSERVED_CALLBACKS];
static int gObservedCallbackCount;

static int RecordingCallback( const void *input, void *output, unsigned long frameCount,
        const PaStreamCallbackTimeInfo *timeInfo, PaStreamCallbackFlags statusFlags,
        void *userData )
{
    PaUtilClockDriftTable *table = (PaUtilClockDriftTable *)userData;
    const PaUtilClockDriftEntry *entry;

    (void)input;
    (void)output;
    (void)frameCount;
    (void)timeInfo;
    (void)statusFlags;

    entry = PaUtil_ClockDriftGetEntry( table, DEVICE_A );
    if( entry && gObservedCallbackCount < MAX_OBSERVED_CALLBACKS )
        gObservedSampleCounts[gObservedCallbackCount] = entry->sampleCount;
    ++gObservedCallbackCount;

    return paContinue;
}


static void TestBufferProcessorIntegration( void )
{
    PaUtilBufferProcessor bp;
    PaUtilClockDriftTable table;
    PaStreamCallbackTimeInfo timeInfo = { 0, 0, 0 };
    const PaUtilClockDriftEntry *entry;
    float input[480];
    PaError result;
    int i;
    int callbackResult;
    unsigned long framesProcessed;

    printf( "Test: buffer processor integration\n" );
    PaUtil_ClockDriftInitializeTable( &table, 0, 0, 0, 0 );
    gObservedCallbackCount = 0;

    result = PaUtil_InitializeBufferProcessor( &bp,
            1, paFloat32, paFloat32,       /* input */
            0, paFloat32, paFloat32,       /* no output */
            SAMPLE_RATE, paNoFlag,
            240, 480, paUtilFixedHostBufferSize,
            RecordingCallback, &table );
    CHECK( result == paNoError );
    if( result != paNoError )
        return;

    PaUtil_SetBufferProcessorClockDrift( &bp, &table, DEVICE_A );

    for( i = 0; i < 480; ++i )
        input[i] = 0.0f;

    PaUtil_SetInputFrameCount( &bp, 480 );
    PaUtil_SetInterleavedInputChannels( &bp, 0, input, 1 );
    PaUtil_BeginBufferProcessing( &bp, &timeInfo, 0 );
    callbackResult = paContinue;
    framesProcessed = PaUtil_EndBufferProcessing( &bp, &callbackResult );
    CHECK( framesProcessed == 480 );

    /* The 480-frame host buffer is split into two 240-frame user callbacks.
       The table must be updated before each callback, not once per host
       buffer. */
    CHECK( gObservedCallbackCount == 2 );
    CHECK( fabs( gObservedSampleCounts[0] - 240.0 ) < 1.0 );
    CHECK( fabs( gObservedSampleCounts[1] - 480.0 ) < 1.0 );

    entry = PaUtil_ClockDriftGetEntry( &table, DEVICE_A );
    CHECK( entry != 0 );
    CHECK( fabs( entry->sampleCount - 480.0 ) < 1.0 );
    CHECK( fabs( entry->byteCount - 480.0 * (double)( sizeof(float) ) ) < 1.0 );

    PaUtil_TerminateBufferProcessor( &bp );
}


static void TestPerformance( void )
{
    PaUtilClockDriftTable table;
    PaTime t0, t1, elapsed;
    double perCallbackUs;
    int i;
    const int iterations = 20000;

    printf( "Test: performance budget\n" );
    PaUtil_ClockDriftInitializeTable( &table, 0, 0, 0, 0 );

    t0 = PaUtil_GetTime();
    for( i = 0; i < iterations; ++i )
    {
        PaUtil_ClockDriftUpdate( &table, DEVICE_A, CALLBACK_FRAMES,
                CALLBACK_BYTES, NOMINAL_BPS, 1000.0 + i * CALLBACK_PERIOD );
    }
    t1 = PaUtil_GetTime();

    elapsed = t1 - t0;
    perCallbackUs = elapsed / iterations * 1e6;
    printf( "  %d updates in %.3f ms -> %.3f us per callback "
            "(budget: 0.1 ms per 100 callbacks = 1 us)\n",
            iterations, elapsed * 1e3, perCallbackUs );

    /* 100 callbacks must cost no more than 0.1 ms in total. */
    CHECK( elapsed / iterations * 100.0 <= 0.0001 );
}


int main( void )
{
    TestZeroDrift();
    TestDevicePause();
    TestCallbackJitter();
    TestDeviceSwitch();
    TestOutOfBoundsAlarm();
    TestCompensation();
    TestNonMonotonicTime();
    TestBufferProcessorIntegration();
    TestPerformance();

    if( gTestFailures == 0 )
    {
        printf( "All clock drift tests PASSED.\n" );
        return 0;
    }

    printf( "%d clock drift test(s) FAILED.\n", gTestFailures );
    return 1;
}
