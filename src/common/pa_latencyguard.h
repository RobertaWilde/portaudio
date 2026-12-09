#ifndef PA_LATENCYGUARD_H
#define PA_LATENCYGUARD_H

#include "portaudio.h"

#ifdef __cplusplus
extern "C"
{
#endif

/**
 @file
 @ingroup common_src

 @brief Latency-budget planner and real-time underrun monitor.

 A very small host period reduces nominal latency, but the audio queue must
 still contain enough frames to absorb operating-system wake-up latency and
 the time spent in the user callback. This module expresses that trade-off in
 frames and provides an allocation-free O(1) monitor for callback timing and
 underflow/overflow events.

 For a pull-based output stream, PortAudio's reported output latency is the
 number of frames already queued ahead of the current period (for ALSA this is
 approximately ``bufferSize - periodSize``). A safe budget therefore satisfies:

 @code
     latencyFrames >= ceil((schedulingJitterSeconds +
                            callbackWorkSeconds +
                            safetySeconds) * sampleRate)
 @endcode

 The planner also keeps at least one period of queue margin so that the host
 can maintain double buffering. When a hard @p budgetSeconds is supplied and
 the minimum safe margin does not fit, PaUtil_LatencyGuardMakePlan() returns
 paBufferTooSmall and leaves the recommended plan in @p plan. Callers may use
 that recommendation to choose a larger budget, reduce callback work, or run
 in best-effort mode.
*/

/** Conservative default worst-case scheduler/wake-up delay in seconds. */
#define PA_UTIL_LATENCY_GUARD_DEFAULT_JITTER_SECONDS 0.0020

/** Default callback work estimate per requested frame, in seconds/frame. */
#define PA_UTIL_LATENCY_GUARD_DEFAULT_WORK_PER_FRAME_SECONDS 0.000002

/** Additional safety margin beyond measured/estimated deadline demand. */
#define PA_UTIL_LATENCY_GUARD_DEFAULT_SAFETY_SECONDS 0.0015

/** A callback interval more than this multiple of its nominal period is late. */
#define PA_UTIL_LATENCY_GUARD_LATE_INTERVAL_RATIO 1.5

/** Maximum EMA smoothing alpha used by the runtime monitor. */
#define PA_UTIL_LATENCY_GUARD_EMA_ALPHA 0.125

/** Planned buffer configuration in frames. All frame counts are inclusive. */
typedef struct PaUtilLatencyGuardPlan
{
    double sampleRate;             /**< Stream sample rate in Hz. */
    double budgetSeconds;          /**< Hard latency budget; zero means unbounded. */
    unsigned long budgetFrames;    /**< Hard budget converted to frames. */

    unsigned long requestedPeriodFrames; /**< User/requested callback period. */
    unsigned long minimumPeriodFrames;   /**< Host/device minimum period. */
    unsigned long periodFrames;   /**< Selected period used by the planner. */

    double schedulingJitterSeconds; /**< Worst-case wake-up/scheduling delay. */
    double callbackWorkSeconds;     /**< Worst-case callback processing time. */
    double safetySeconds;           /**< Extra margin for rare stalls. */

    unsigned long schedulingFrames; /**< Scheduling demand in frames. */
    unsigned long callbackWorkFrames; /**< Callback work demand in frames. */
    unsigned long safetyFrames;     /**< Extra safety margin in frames. */
    unsigned long requiredMarginFrames; /**< Minimum queue margin required. */
    unsigned long latencyFrames;   /**< Planned queued latency (B - period). */
    unsigned long bufferFrames;    /**< Planned total host buffer (B). */

    int feasible;                  /**< Non-zero when the plan fits the budget. */
} PaUtilLatencyGuardPlan;

/**
 Allocation-free per-stream runtime statistics.

 The structure may be embedded in a host stream structure. Only the callback
 thread updates it; outside the callback path it may be read for diagnostics.
*/
typedef struct PaUtilLatencyGuardMonitor
{
    PaUtilLatencyGuardPlan plan;

    unsigned long callbackCount;       /**< Number of recorded processing cycles. */
    unsigned long lateCallbackCount;    /**< Cycles whose interval exceeded the period. */
    unsigned long deadlineMissCount;     /**< Cycles with demand beyond planned margin. */
    unsigned long outputUnderflowCount;  /**< Output underflow/underrun observations. */
    unsigned long inputOverflowCount;    /**< Input overflow observations. */

    double lastCallbackTime;             /**< Timestamp of the previous record, seconds. */
    double intervalEmaSeconds;          /**< Smoothed inter-callback interval. */
    double workEmaSeconds;               /**< Smoothed processing time. */
    double maxIntervalSeconds;           /**< Largest observed inter-callback interval. */
    double maxWorkSeconds;               /**< Largest observed processing time. */
    unsigned long observedMaxDemandFrames; /**< Largest observed deadline demand. */
} PaUtilLatencyGuardMonitor;

/** Backend policy for applying a planned safety floor. */
typedef enum PaUtilLatencyGuardPolicy
{
    /** Keep the host's requested buffer and only record timing/underruns. */
    paUtilLatencyGuardPolicyMonitor = 0,

    /** Raise an overly small requested latency to the planned safe minimum. */
    paUtilLatencyGuardPolicyFloor = 1,

    /** Fail stream opening when the hard budget cannot cover the plan. */
    paUtilLatencyGuardPolicyStrict = 2,

    /** Disable policy adjustments; monitoring structures remain initialized. */
    paUtilLatencyGuardPolicyOff = 3
} PaUtilLatencyGuardPolicy;

/**
 Build a latency-budget plan.

 @param plan Receives the plan. Must be non-NULL.
 @param sampleRate Stream sample rate. Must be finite and positive.
 @param budgetSeconds Maximum acceptable queued latency in seconds. Zero means
        no hard cap. Negative values are rejected.
 @param requestedPeriodFrames Preferred callback/host period. Zero selects a
        two-millisecond default period.
 @param minimumPeriodFrames Minimum period accepted by the host/device. Zero is
        treated as one frame.
 @param schedulingJitterSeconds Worst-case scheduling/wake-up delay to absorb.
 @param callbackWorkSeconds Worst-case time needed by one processing cycle.
 @param safetySeconds Additional conservative margin.

 @return paNoError when the plan is valid and fits the budget,
         paBufferTooSmall when the minimum safe margin exceeds the budget, or
         paInvalidSampleRate for invalid arguments. The plan is still filled
         when paBufferTooSmall is returned so the caller can report the
         recommended budget.
*/
PaError PaUtil_LatencyGuardMakePlan(
        PaUtilLatencyGuardPlan *plan,
        double sampleRate,
        double budgetSeconds,
        unsigned long requestedPeriodFrames,
        unsigned long minimumPeriodFrames,
        double schedulingJitterSeconds,
        double callbackWorkSeconds,
        double safetySeconds );

/** Initialize a monitor from a plan. Zeroes all runtime counters. */
void PaUtil_LatencyGuardInitializeMonitor(
        PaUtilLatencyGuardMonitor *monitor,
        const PaUtilLatencyGuardPlan *plan );

/**
 Record one processing cycle.

 This is O(1), performs no allocation and may be called from the audio callback
 thread. Timestamps use the same clock as PaUtil_GetTime().

 @param monitor The monitor.
 @param frames Number of host frames processed in this cycle.
 @param nowSeconds Current monotonic time in seconds.
 @param workSeconds Elapsed time for buffer processing and the user callback.
 @param statusFlags PaStreamCallbackFlags supplied to the callback.
*/
void PaUtil_LatencyGuardRecordCallback(
        PaUtilLatencyGuardMonitor *monitor,
        unsigned long frames,
        double nowSeconds,
        double workSeconds,
        PaStreamCallbackFlags statusFlags );

/** Record an asynchronously reported output underrun, e.g. a PulseAudio event. */
void PaUtil_LatencyGuardRecordOutputUnderflow( PaUtilLatencyGuardMonitor *monitor );

/** Record an asynchronously reported input overflow. */
void PaUtil_LatencyGuardRecordInputOverflow( PaUtilLatencyGuardMonitor *monitor );

/** Return non-zero if no underflow/overflow or deadline miss has been observed. */
int PaUtil_LatencyGuardIsHealthy( const PaUtilLatencyGuardMonitor *monitor );

/** Return the planned latency budget in seconds. */
double PaUtil_LatencyGuardGetLatencySeconds( const PaUtilLatencyGuardPlan *plan );

/** Read PA_LATENCY_GUARD_POLICY. Unknown/unset values select the floor policy. */
PaUtilLatencyGuardPolicy PaUtil_LatencyGuardReadPolicy( void );

/**
 Return the latency to request from the host: the larger of the caller's
 requested latency and the plan's minimum safe latency. A zero requested
 latency means the caller did not specify a value.
*/
double PaUtil_LatencyGuardEffectiveLatencySeconds(
        const PaUtilLatencyGuardPlan *plan, double requestedLatencySeconds );

#ifdef __cplusplus
}
#endif

#endif /* PA_LATENCYGUARD_H */
