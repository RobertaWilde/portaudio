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
 See pa_clockdrift.h for an overview.
*/

#include <limits.h>
#include <math.h>
#include <string.h>

#include "pa_clockdrift.h"


static PaUtilClockDriftEntry* findEntry( PaUtilClockDriftTable *table,
        PaDeviceIndex device )
{
    int i;

    for( i = 0; i < PA_UTIL_CLOCK_DRIFT_MAX_DEVICES; ++i )
    {
        if( table->entries[i].active && table->entries[i].device == device )
            return &table->entries[i];
    }

    return 0;
}


static PaUtilClockDriftEntry* findOrCreateEntry( PaUtilClockDriftTable *table,
        PaDeviceIndex device )
{
    PaUtilClockDriftEntry *entry;
    int i;

    entry = findEntry( table, device );
    if( entry )
        return entry;

    for( i = 0; i < PA_UTIL_CLOCK_DRIFT_MAX_DEVICES; ++i )
    {
        if( !table->entries[i].active )
        {
            entry = &table->entries[i];
            memset( entry, 0, sizeof(*entry) );
            entry->device = device;
            entry->active = 1;
            return entry;
        }
    }

    /* The table is deliberately fixed-size so that no memory is allocated
       from the callback path. A full table simply stops tracking new
       devices until an existing row is reset. */
    return 0;
}


static void resetEntry( PaUtilClockDriftEntry *entry, PaDeviceIndex device )
{
    memset( entry, 0, sizeof(*entry) );
    entry->device = device;
    entry->active = 1;
}


static void restartWindow( PaUtilClockDriftEntry *entry, PaTime systemTime )
{
    entry->windowStartTime = systemTime;
    entry->windowStartBytes = entry->byteCount;
}


void PaUtil_ClockDriftInitializeTable( PaUtilClockDriftTable *table,
        double windowSeconds, double alarmThreshold,
        PaUtilClockDriftAlarmCallback *alarmCallback, void *alarmUserData )
{
    memset( table, 0, sizeof(*table) );

    table->windowSeconds = ( windowSeconds > 0.0 )
            ? windowSeconds : PA_UTIL_CLOCK_DRIFT_DEFAULT_WINDOW_SECONDS;
    table->alarmThreshold = ( alarmThreshold > 0.0 )
            ? alarmThreshold : PA_UTIL_CLOCK_DRIFT_DEFAULT_ALARM_THRESHOLD;
    table->alarmCallback = alarmCallback;
    table->alarmUserData = alarmUserData;
}


void PaUtil_ClockDriftUpdate( PaUtilClockDriftTable *table,
        PaDeviceIndex device, double frames, double bytes,
        double nominalBytesPerSecond, PaTime systemTime )
{
    PaUtilClockDriftEntry *entry;
    double dt, expectedDuration, windowDt, windowBytes, instantRate;
    int freshStart = 0;
    int outOfBounds;

    /* Reject negative and non-finite inputs. The "value >= 0" form also
       rejects NaN without requiring isfinite() in the callback path. */
    if( !(frames >= 0.0) || !(bytes >= 0.0)
            || !(nominalBytesPerSecond > 0.0) || !(systemTime >= 0.0) )
        return;

    entry = findOrCreateEntry( table, device );
    if( !entry )
        return;

    if( entry->nominalBytesPerSecond != nominalBytesPerSecond )
    {
        /* A device opened at a different nominal rate is a new measurement:
           its old estimate is no longer comparable. */
        resetEntry( entry, device );
        entry->nominalBytesPerSecond = nominalBytesPerSecond;
        freshStart = 1;
    }

    entry->sampleCount += frames;
    entry->byteCount += bytes;

    dt = systemTime - entry->systemTime;

    if( freshStart )
    {
        /* The first callback of a run carries bytes but no elapsed time.
           Start the window after it so bytes and time cover the same span. */
        entry->systemTime = systemTime;
        restartWindow( entry, systemTime );
        return;
    }

    if( dt < 0.0 )
    {
        /* The time source moved backwards, for example because the stream
           was restarted with a different clock base. The old window cannot
           be compared with the new timestamps. */
        entry->systemTime = systemTime;
        restartWindow( entry, systemTime );
        return;
    }

    if( dt == 0.0 )
    {
        /* Several callbacks may share a timestamp. Count the bytes, but do
           not divide by zero; the next callback with a positive dt carries
           the elapsed time for them. */
        entry->systemTime = systemTime;
        return;
    }

    entry->systemTime = systemTime;

    if( bytes == 0.0 )
    {
        /* No device bytes were delivered: this callback cannot contribute a
           rate sample. Move the window start forward so a silent/paused
           interval never dilutes the next estimate. */
        restartWindow( entry, systemTime );
        return;
    }

    expectedDuration = bytes / nominalBytesPerSecond;
    if( expectedDuration > 0.0
            && dt > expectedDuration * PA_UTIL_CLOCK_DRIFT_PAUSE_FACTOR
            && dt > PA_UTIL_CLOCK_DRIFT_MIN_PAUSE_SECONDS )
    {
        /* The device was paused (or the stream was suspended): no samples
           were produced during the gap, so it carries no drift information.
           Keep the old estimate and start a new measurement window. */
        restartWindow( entry, systemTime );
        return;
    }

    windowDt = systemTime - entry->windowStartTime;
    if( windowDt < table->windowSeconds )
        return;

    windowBytes = entry->byteCount - entry->windowStartBytes;
    if( windowBytes <= 0.0 )
    {
        restartWindow( entry, systemTime );
        return;
    }

    instantRate = ( windowBytes / nominalBytesPerSecond ) / windowDt;
    if( entry->driftRate <= 0.0 )
        entry->driftRate = instantRate;
    else
        entry->driftRate += PA_UTIL_CLOCK_DRIFT_EMA_ALPHA
                * ( instantRate - entry->driftRate );

    restartWindow( entry, systemTime );

    outOfBounds = ( fabs( entry->driftRate - 1.0 ) > table->alarmThreshold ) ? 1 : 0;
    if( outOfBounds != entry->outOfBounds )
    {
        entry->outOfBounds = outOfBounds;
        if( table->alarmCallback )
        {
            table->alarmCallback( device, entry->driftRate,
                    outOfBounds, table->alarmUserData );
        }
    }
}


void PaUtil_ClockDriftResetDevice( PaUtilClockDriftTable *table, PaDeviceIndex device )
{
    PaUtilClockDriftEntry *entry = findEntry( table, device );

    if( entry )
        resetEntry( entry, device );
}


const PaUtilClockDriftEntry* PaUtil_ClockDriftGetEntry(
        const PaUtilClockDriftTable *table, PaDeviceIndex device )
{
    int i;

    for( i = 0; i < PA_UTIL_CLOCK_DRIFT_MAX_DEVICES; ++i )
    {
        if( table->entries[i].active && table->entries[i].device == device )
            return &table->entries[i];
    }

    return 0;
}


double PaUtil_ClockDriftGetRate( const PaUtilClockDriftTable *table, PaDeviceIndex device )
{
    const PaUtilClockDriftEntry *entry = PaUtil_ClockDriftGetEntry( table, device );

    if( !entry || entry->driftRate <= 0.0 )
        return 1.0;

    return entry->driftRate;
}


int PaUtil_ClockDriftIsOutOfBounds( const PaUtilClockDriftTable *table, PaDeviceIndex device )
{
    const PaUtilClockDriftEntry *entry = PaUtil_ClockDriftGetEntry( table, device );

    return entry ? entry->outOfBounds : 0;
}


unsigned long PaUtil_ClockDriftCompensateFrames( const PaUtilClockDriftTable *table,
        PaDeviceIndex device, unsigned long frames )
{
    const PaUtilClockDriftEntry *entry = PaUtil_ClockDriftGetEntry( table, device );
    double compensated;

    if( !entry || entry->driftRate <= 0.0 )
        return frames;

    compensated = (double)frames / entry->driftRate + 0.5;
    if( compensated > (double)ULONG_MAX )
        return ULONG_MAX;

    return (unsigned long)compensated;
}
