#include <limits.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "pa_latencyguard.h"


static int IsFiniteNonNegative( double value )
{
    return value >= 0.0 && value == value && value < 1.0e18;
}


static unsigned long SecondsToFramesCeil( double seconds, double sampleRate )
{
    double frames;

    if( !IsFiniteNonNegative( seconds ) || !( sampleRate > 0.0 ) )
        return 0;

    frames = seconds * sampleRate;
    if( frames >= (double)ULONG_MAX )
        return ULONG_MAX;

    return (unsigned long)ceil( frames );
}


static unsigned long AddFramesSaturating( unsigned long left, unsigned long right )
{
    if( left > ULONG_MAX - right )
        return ULONG_MAX;
    return left + right;
}


PaError PaUtil_LatencyGuardMakePlan(
        PaUtilLatencyGuardPlan *plan,
        double sampleRate,
        double budgetSeconds,
        unsigned long requestedPeriodFrames,
        unsigned long minimumPeriodFrames,
        double schedulingJitterSeconds,
        double callbackWorkSeconds,
        double safetySeconds )
{
    unsigned long budgetFrames;
    unsigned long periodFrames;
    unsigned long schedulingFrames;
    unsigned long callbackWorkFrames;
    unsigned long safetyFrames;
    unsigned long requiredMarginFrames;

    if( plan == NULL )
        return paBadBufferPtr;

    memset( plan, 0, sizeof( *plan ) );

    if( !( sampleRate >= 1000.0 && sampleRate <= 768000.0 ) )
        return paInvalidSampleRate;

    if( !IsFiniteNonNegative( budgetSeconds )
            || !IsFiniteNonNegative( schedulingJitterSeconds )
            || !IsFiniteNonNegative( callbackWorkSeconds )
            || !IsFiniteNonNegative( safetySeconds ) )
    {
        return paInternalError;
    }

    plan->sampleRate = sampleRate;
    plan->budgetSeconds = budgetSeconds;
    plan->requestedPeriodFrames = requestedPeriodFrames;
    plan->minimumPeriodFrames = minimumPeriodFrames;
    plan->schedulingJitterSeconds = schedulingJitterSeconds;
    plan->callbackWorkSeconds = callbackWorkSeconds;
    plan->safetySeconds = safetySeconds;

    budgetFrames = ( budgetSeconds > 0.0 )
            ? SecondsToFramesCeil( budgetSeconds, sampleRate )
            : ULONG_MAX;
    plan->budgetFrames = budgetFrames;

    periodFrames = requestedPeriodFrames;
    if( periodFrames == 0 )
        periodFrames = SecondsToFramesCeil( 0.002, sampleRate );
    if( minimumPeriodFrames > periodFrames )
        periodFrames = minimumPeriodFrames;
    if( periodFrames == 0 )
        periodFrames = 1;
    plan->periodFrames = periodFrames;

    schedulingFrames = SecondsToFramesCeil( schedulingJitterSeconds, sampleRate );
    callbackWorkFrames = SecondsToFramesCeil( callbackWorkSeconds, sampleRate );
    safetyFrames = SecondsToFramesCeil( safetySeconds, sampleRate );

    plan->schedulingFrames = schedulingFrames;
    plan->callbackWorkFrames = callbackWorkFrames;
    plan->safetyFrames = safetyFrames;

    requiredMarginFrames = AddFramesSaturating( schedulingFrames, callbackWorkFrames );
    requiredMarginFrames = AddFramesSaturating( requiredMarginFrames, safetyFrames );

    /* ALSA and similar queue implementations need at least one period of
       queued margin in addition to the period currently being refilled. */
    if( periodFrames > requiredMarginFrames )
        requiredMarginFrames = periodFrames;

    plan->requiredMarginFrames = requiredMarginFrames;
    plan->latencyFrames = requiredMarginFrames;
    plan->bufferFrames = AddFramesSaturating( plan->latencyFrames, periodFrames );
    plan->feasible = ( budgetSeconds == 0.0 || plan->latencyFrames <= budgetFrames ) ? 1 : 0;

    if( !plan->feasible )
        return paBufferTooSmall;

    return paNoError;
}


void PaUtil_LatencyGuardInitializeMonitor(
        PaUtilLatencyGuardMonitor *monitor,
        const PaUtilLatencyGuardPlan *plan )
{
    if( monitor == NULL )
        return;

    memset( monitor, 0, sizeof( *monitor ) );
    if( plan != NULL )
        monitor->plan = *plan;
}


void PaUtil_LatencyGuardRecordCallback(
        PaUtilLatencyGuardMonitor *monitor,
        unsigned long frames,
        double nowSeconds,
        double workSeconds,
        PaStreamCallbackFlags statusFlags )
{
    double nominalPeriodSeconds;
    double intervalSeconds;

    if( monitor == NULL )
        return;

    ++monitor->callbackCount;

    if( ( statusFlags & paOutputUnderflow ) != 0 )
        ++monitor->outputUnderflowCount;
    if( ( statusFlags & paInputOverflow ) != 0 )
        ++monitor->inputOverflowCount;

    if( IsFiniteNonNegative( workSeconds ) && workSeconds < 10.0 )
    {
        if( monitor->workEmaSeconds == 0.0 )
            monitor->workEmaSeconds = workSeconds;
        else
            monitor->workEmaSeconds += PA_UTIL_LATENCY_GUARD_EMA_ALPHA
                    * ( workSeconds - monitor->workEmaSeconds );

        if( workSeconds > monitor->maxWorkSeconds )
            monitor->maxWorkSeconds = workSeconds;

        if( monitor->plan.sampleRate > 0.0 && frames > 0 )
        {
            unsigned long workFrames = SecondsToFramesCeil( workSeconds,
                    monitor->plan.sampleRate );
            if( workFrames > monitor->observedMaxDemandFrames )
                monitor->observedMaxDemandFrames = workFrames;

            if( workFrames > monitor->plan.latencyFrames )
                ++monitor->deadlineMissCount;
        }
    }

    if( !IsFiniteNonNegative( nowSeconds ) )
        return;

    if( monitor->lastCallbackTime > 0.0 )
    {
        intervalSeconds = nowSeconds - monitor->lastCallbackTime;
        if( intervalSeconds > 0.0 && intervalSeconds < 10.0 )
        {
            if( monitor->intervalEmaSeconds == 0.0 )
                monitor->intervalEmaSeconds = intervalSeconds;
            else
                monitor->intervalEmaSeconds += PA_UTIL_LATENCY_GUARD_EMA_ALPHA
                        * ( intervalSeconds - monitor->intervalEmaSeconds );

            if( intervalSeconds > monitor->maxIntervalSeconds )
                monitor->maxIntervalSeconds = intervalSeconds;

            nominalPeriodSeconds = ( monitor->plan.periodFrames > 0
                    && monitor->plan.sampleRate > 0.0 )
                    ? (double)monitor->plan.periodFrames / monitor->plan.sampleRate
                    : ( frames > 0 && monitor->plan.sampleRate > 0.0 )
                        ? (double)frames / monitor->plan.sampleRate
                        : 0.0;

            if( nominalPeriodSeconds > 0.0
                    && intervalSeconds > nominalPeriodSeconds
                            * PA_UTIL_LATENCY_GUARD_LATE_INTERVAL_RATIO )
            {
                ++monitor->lateCallbackCount;
            }
        }
    }

    monitor->lastCallbackTime = nowSeconds;
}


void PaUtil_LatencyGuardRecordOutputUnderflow( PaUtilLatencyGuardMonitor *monitor )
{
    if( monitor != NULL )
        ++monitor->outputUnderflowCount;
}


void PaUtil_LatencyGuardRecordInputOverflow( PaUtilLatencyGuardMonitor *monitor )
{
    if( monitor != NULL )
        ++monitor->inputOverflowCount;
}


int PaUtil_LatencyGuardIsHealthy( const PaUtilLatencyGuardMonitor *monitor )
{
    if( monitor == NULL )
        return 0;

    return monitor->outputUnderflowCount == 0
            && monitor->inputOverflowCount == 0
            && monitor->deadlineMissCount == 0;
}


double PaUtil_LatencyGuardGetLatencySeconds( const PaUtilLatencyGuardPlan *plan )
{
    if( plan == NULL || !( plan->sampleRate > 0.0 ) )
        return 0.0;

    return (double)plan->latencyFrames / plan->sampleRate;
}


PaUtilLatencyGuardPolicy PaUtil_LatencyGuardReadPolicy( void )
{
    const char *policy = getenv( "PA_LATENCY_GUARD_POLICY" );

    if( policy == NULL || policy[0] == '\0' )
        return paUtilLatencyGuardPolicyFloor;
    if( strcmp( policy, "monitor" ) == 0 )
        return paUtilLatencyGuardPolicyMonitor;
    if( strcmp( policy, "strict" ) == 0 )
        return paUtilLatencyGuardPolicyStrict;
    if( strcmp( policy, "off" ) == 0 )
        return paUtilLatencyGuardPolicyOff;

    return paUtilLatencyGuardPolicyFloor;
}


double PaUtil_LatencyGuardEffectiveLatencySeconds(
        const PaUtilLatencyGuardPlan *plan, double requestedLatencySeconds )
{
    double safeSeconds = PaUtil_LatencyGuardGetLatencySeconds( plan );

    if( !( requestedLatencySeconds > 0.0 ) )
        return safeSeconds;

    return requestedLatencySeconds > safeSeconds
            ? requestedLatencySeconds : safeSeconds;
}
