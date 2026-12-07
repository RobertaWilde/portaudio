#ifndef PA_CLOCKDRIFT_H
#define PA_CLOCKDRIFT_H
/*
 * Portable Audio I/O Library
 * device clock drift estimation and compensation
 *
 * Permission is hereby granted, free of charge, to any person obtaining
 * a copy of this software and associated documentation files
 * (the "Software"), to deal in the Software without restriction,
 * including without limitation the rights to use, copy, modify, merge,
 * publish, distribute, sublicense, and/or sell copies of the Software,
 * and to permit persons to whom the Software is furnished to do so,
 * subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be
 * included in all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.
 * IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY
 * CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,
 * TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE
 * SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 */

/** @file
 @ingroup common_src

 @brief Device clock drift estimation, compensation and out-of-bounds alarm.

 A sound device derives its sample clock from its own oscillator, which is
 not exactly the host's system clock. Over long recordings this causes the
 number of frames delivered per wall-clock second to differ slightly from the
 nominal sample rate: a slow device makes recordings shorter than the elapsed
 wall-clock time, a fast device makes them longer.

 This module keeps a small, fixed-size table with one row per device:

     device | cumulative samples | cumulative bytes | system time | drift rate

 The table is updated from the stream callback path with the byte count
 delivered by the device and the current system time. The ratio of the
 observed byte rate to the nominal byte rate is the drift rate (1.0 means no
 drift). A sliding window rejects callback timing jitter and an exponential
 moving average smooths the window-to-window estimate. When the estimated
 rate leaves the configured bounds an optional alarm callback is invoked.

 All per-callback operations are O(1) and allocation-free. With the default
 2 second window the estimator performs a few double-precision operations and
 at most PA_UTIL_CLOCK_DRIFT_MAX_DEVICES comparisons per callback, which is
 far below 1 us on current hardware (0.1 ms per 100 callbacks).
*/

#include "portaudio.h"

#ifdef __cplusplus
extern "C"
{
#endif /* __cplusplus */


/** Maximum number of devices tracked by one PaUtilClockDriftTable. */
#define PA_UTIL_CLOCK_DRIFT_MAX_DEVICES 16

/** Default length of the estimation window in seconds. */
#define PA_UTIL_CLOCK_DRIFT_DEFAULT_WINDOW_SECONDS 2.0

/** Default out-of-bounds threshold: |driftRate - 1.0| above this relative
 deviation raises the alarm. 0.005 means 0.5%. */
#define PA_UTIL_CLOCK_DRIFT_DEFAULT_ALARM_THRESHOLD 0.005

/** Smoothing factor for the exponential moving average of window estimates. */
#define PA_UTIL_CLOCK_DRIFT_EMA_ALPHA 0.3

/** A callback gap is treated as a device pause when it is both longer than
 PA_UTIL_CLOCK_DRIFT_PAUSE_FACTOR times the duration of the delivered bytes
 and longer than PA_UTIL_CLOCK_DRIFT_MIN_PAUSE_SECONDS. A pause carries no
 drift information, so the estimation window is restarted at the next
 callback. */
#define PA_UTIL_CLOCK_DRIFT_PAUSE_FACTOR 4.0
#define PA_UTIL_CLOCK_DRIFT_MIN_PAUSE_SECONDS 0.25


/** One row of the device / sample-count / system-time / drift-rate table. */
typedef struct PaUtilClockDriftEntry
{
    PaDeviceIndex device;          /**< Device tracked by this row. */
    int active;                    /**< Non-zero once the row is in use. */

    double sampleCount;            /**< Cumulative frames delivered by the device. */
    double byteCount;              /**< Cumulative bytes delivered by the device. */
    PaTime systemTime;             /**< System time of the most recent update. */
    double driftRate;              /**< Smoothed device byte rate divided by the
                                        nominal byte rate. 1.0 means no drift;
                                        < 1.0 means the device is slow and
                                        recordings become shorter; > 1.0 means
                                        the device is fast. 0 until an estimate
                                        is available. */

    double nominalBytesPerSecond;  /**< Configured sample rate times bytes per frame. */

    PaTime windowStartTime;        /**< System time at the start of the current window. */
    double windowStartBytes;       /**< byteCount at the start of the current window. */

    int outOfBounds;               /**< Non-zero while |driftRate - 1.0| exceeds
                                        the alarm threshold. */
}
PaUtilClockDriftEntry;


/** Called when the out-of-bounds state of a device changes.

 @param device The device whose state changed.
 @param driftRate The current smoothed drift rate.
 @param outOfBounds Non-zero if the rate just went out of bounds, zero if it
        returned to normal.
 @param userData The user data passed to PaUtil_ClockDriftInitializeTable.
*/
typedef void PaUtilClockDriftAlarmCallback( PaDeviceIndex device,
        double driftRate, int outOfBounds, void *userData );


/** The drift estimation table. One row per device, updated from the stream
 callback path. All fields are owned by the table; no allocation is performed
 after PaUtil_ClockDriftInitializeTable.
*/
typedef struct PaUtilClockDriftTable
{
    PaUtilClockDriftEntry entries[PA_UTIL_CLOCK_DRIFT_MAX_DEVICES];
    double windowSeconds;          /**< Estimation window length. */
    double alarmThreshold;         /**< Relative deviation that raises the alarm. */
    PaUtilClockDriftAlarmCallback *alarmCallback; /**< May be NULL. */
    void *alarmUserData;
}
PaUtilClockDriftTable;


/** Initialize a drift table.

 @param table The table to initialize.
 @param windowSeconds Estimation window length in seconds. Pass 0 for the
        default. Longer windows reject callback jitter better but react to
        drift changes more slowly.
 @param alarmThreshold Relative out-of-bounds threshold. Pass 0 for the
        default (0.5%).
 @param alarmCallback Called on out-of-bounds transitions. May be NULL.
 @param alarmUserData Passed to @p alarmCallback.
*/
void PaUtil_ClockDriftInitializeTable( PaUtilClockDriftTable *table,
        double windowSeconds, double alarmThreshold,
        PaUtilClockDriftAlarmCallback *alarmCallback, void *alarmUserData );


/** Update the table for one callback. O(1), no allocation, safe for the
 real-time callback path.

 @param table The drift table.
 @param device Device that produced/consumed the samples. A device not yet
        present in the table gets a fresh row, so switching devices is
        handled by passing the new device index.
 @param frames Number of frames processed by this callback.
 @param bytes Number of bytes processed by this callback (frames times
        bytes-per-frame). The estimate is based on this byte count versus
        elapsed system time.
 @param nominalBytesPerSecond Nominal byte rate: sample rate times bytes
        per frame. If this changes for a tracked device, for example because
        the device was reopened at a different rate, the estimate and the
        window are restarted.
 @param systemTime Current system time in seconds, for example from
        PaUtil_GetTime().
*/
void PaUtil_ClockDriftUpdate( PaUtilClockDriftTable *table,
        PaDeviceIndex device, double frames, double bytes,
        double nominalBytesPerSecond, PaTime systemTime );


/** Reset the row for one device, for example after switching a stream to a
 different device or reopening a device. Clears the sample/byte counts, the
 drift estimate and the out-of-bounds flag for that device only.
*/
void PaUtil_ClockDriftResetDevice( PaUtilClockDriftTable *table, PaDeviceIndex device );


/** Return the row for a device, or NULL if the device is not tracked.

 The returned pointer remains valid until the table is modified or
 re-initialized. It is intended for inspecting the table outside the
 real-time callback path.
*/
const PaUtilClockDriftEntry* PaUtil_ClockDriftGetEntry(
        const PaUtilClockDriftTable *table, PaDeviceIndex device );


/** Return the current smoothed drift rate for a device, or 1.0 (no drift)
 if the device is unknown or no estimate is available yet.
*/
double PaUtil_ClockDriftGetRate( const PaUtilClockDriftTable *table, PaDeviceIndex device );


/** Return non-zero if the device's drift rate is currently out of bounds. */
int PaUtil_ClockDriftIsOutOfBounds( const PaUtilClockDriftTable *table, PaDeviceIndex device );


/** Compensate a frame count for the measured drift: convert a count of
 device frames into the corresponding count at the nominal rate, i.e.
 round(frames / driftRate). Use this to stretch or shrink recorded audio so
 its duration matches wall-clock time. Returns @p frames unchanged when no
 estimate is available (driftRate <= 0).
*/
unsigned long PaUtil_ClockDriftCompensateFrames( const PaUtilClockDriftTable *table,
        PaDeviceIndex device, unsigned long frames );


#ifdef __cplusplus
}
#endif /* __cplusplus */
#endif /* PA_CLOCKDRIFT_H */
