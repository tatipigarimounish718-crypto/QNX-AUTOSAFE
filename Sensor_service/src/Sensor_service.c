
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <pthread.h>
#include <errno.h>
#include <string.h>
#include <time.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>

#include "autosafe.h"

/* Configuration */
#define SAMPLE_INTERVAL_MS   500
#define STALE_LIMIT_MS       1500
#define HEALTH_CHECK_MS      500

/*
 * Shared sensor data.
 * All accesses to sensor_cache must be protected
 * by sensor_mutex.
 */
static SharedSensorData sensor_cache;

/* Indicates whether Acquisition has produced its first sample.
 * Access only while holding sensor_mutex.
 */
static int sample_initialized = 0;

/* Synchronization objects */
static pthread_mutex_t sensor_mutex =
    PTHREAD_MUTEX_INITIALIZER;

static pthread_cond_t data_updated =
    PTHREAD_COND_INITIALIZER;

static pthread_cond_t health_updated =
    PTHREAD_COND_INITIALIZER;


/* Function declarations */
void *acquisition_thread(void *arg);
void *ipc_server_thread(void *arg);
void *health_monitor_thread(void *arg);


/* Get monotonic time */
static void get_current_time(struct timespec *ts)
{
    clock_gettime(CLOCK_MONOTONIC, ts);
}


/* Calculate elapsed milliseconds */
static long elapsed_ms(
    struct timespec start,
    struct timespec end)
{
    return (end.tv_sec - start.tv_sec) * 1000L +
           (end.tv_nsec - start.tv_nsec) / 1000000L;
}


/*
 * Generate an absolute CLOCK_REALTIME deadline
 * for pthread_cond_timedwait().
 *
 * The condition variables use their default clock,
 * CLOCK_REALTIME.
 */
static void get_wait_deadline(struct timespec *deadline)
{
    clock_gettime(CLOCK_REALTIME, deadline);

    deadline->tv_nsec += HEALTH_CHECK_MS * 1000000L;

    if (deadline->tv_nsec >= 1000000000L)
    {
        deadline->tv_sec++;
        deadline->tv_nsec -= 1000000000L;
    }
}


/* =====================================================
   THREAD 1: SENSOR ACQUISITION
   ===================================================== */

void *acquisition_thread(void *arg)
{
    int count = 0;

    (void)arg;

    while (1)
    {
        SharedSensorData new_data;

        /*
         * Generate simulated sensor readings.
         * This work is performed outside the critical section.
         */

        switch (count % 4)
        {
            case 0:
                new_data.distance_cm = -100;
                new_data.temperature_c = 40;
                new_data.speed_kph = 40;
                break;

            case 1:
                new_data.distance_cm = 75;
                new_data.temperature_c = 60;
                new_data.speed_kph = 60;
                break;

            case 2:
                new_data.distance_cm = 25;
                new_data.temperature_c = 75;
                new_data.speed_kph = 80;
                break;

            default:
                new_data.distance_cm = -120;
                new_data.temperature_c = 40;
                new_data.speed_kph = 30;
                break;
        }

        new_data.sequence_number = count + 1;
        new_data.valid = 1;

        get_current_time(&new_data.last_update);

        /*
         * CRITICAL SECTION
         *
         * Update shared sensor data while holding mutex.
         */

        pthread_mutex_lock(&sensor_mutex);

        sensor_cache = new_data;

        sample_initialized = 1;

        /*
         * Notify IPC and Health Monitor that
         * sensor data has been updated.
         *
         * The waiting threads must check their
         * conditions while holding the same mutex.
         */

        pthread_cond_broadcast(&data_updated);

        pthread_cond_broadcast(&health_updated);

        pthread_mutex_unlock(&sensor_mutex);

        /* Logging outside critical section */
        printf(
            "[ACQUISITION] Sample %u: Distance=%d cm, "
            "Temp=%d C, Speed=%d km/h\n",
            new_data.sequence_number,
            new_data.distance_cm,
            new_data.temperature_c,
            new_data.speed_kph
        );

        count++;

        /* Wait before generating the next sample */
        usleep(SAMPLE_INTERVAL_MS * 1000);
    }

    return NULL;
}


/* =====================================================
   THREAD 2: IPC SERVER
   ===================================================== */

void *ipc_server_thread(void *arg)
{
    name_attach_t *attach;

    AppMessage msg;
    SensorData reply;

    int rcvid;

    (void)arg;

    /*
     * Register SensorService as a QNX named service.
     */

    attach = name_attach(NULL, "SensorService", 0);

    if (attach == NULL)
    {
        perror("[IPC] name_attach failed");
        return NULL;
    }

    printf("[IPC] SensorService registered.\n");

    while (1)
    {
        /*
         * Receive request from another process.
         */

        rcvid = MsgReceive(
            attach->chid,
            &msg,
            sizeof(msg),
            NULL
        );

        if (rcvid == -1)
        {
            perror("[IPC] MsgReceive failed");
            continue;
        }

        /*
         * Ignore pulses in this phase.
         */

        if (rcvid == 0)
        {
            continue;
        }

        if (msg.type == MSG_GET_SENSOR)
        {
            int valid_snapshot = 0;

            /*
             * Wait until Acquisition produces
             * the first sensor sample.
             *
             * pthread_cond_wait atomically releases
             * sensor_mutex while waiting and
             * reacquires it before returning.
             */

            pthread_mutex_lock(&sensor_mutex);

            while (!sample_initialized)
            {
                pthread_cond_wait(
                    &data_updated,
                    &sensor_mutex
                );
            }

            /*
             * Copy a consistent snapshot.
             */

            if (sensor_cache.valid)
            {
                reply.distance_cm =
                    sensor_cache.distance_cm;

                reply.temperature_c =
                    sensor_cache.temperature_c;

                reply.speed_kph =
                    sensor_cache.speed_kph;

                valid_snapshot = 1;
            }

            pthread_mutex_unlock(&sensor_mutex);

            /*
             * Do not return stale or invalid data.
             */

            if (!valid_snapshot)
            {
                printf(
                    "[IPC] Request rejected: "
                    "sensor data is invalid or stale.\n"
                );

                MsgReply(rcvid, EAGAIN, NULL, 0);
                continue;
            }

            /*
             * Reply to ControlManager.
             *
             * The IPC protocol remains unchanged.
             */

            if (MsgReply(
                    rcvid,
                    0,
                    &reply,
                    sizeof(reply)) == -1)
            {
                perror("[IPC] MsgReply failed");
            }
            else
            {
                printf(
                    "[IPC] Sensor data sent to client.\n"
                );
            }
        }
        else
        {
            /*
             * Unsupported message type.
             */

            MsgReply(rcvid, EINVAL, NULL, 0);
        }
    }

    return NULL;
}


/* =====================================================
   THREAD 3: HEALTH MONITOR
   ===================================================== */

void *health_monitor_thread(void *arg)
{
    (void)arg;

    while (1)
    {
        struct timespec now;
        struct timespec last_update;
        struct timespec deadline;

        long age;

        int valid;
        unsigned int sequence;
        int wait_result;

        pthread_mutex_lock(&sensor_mutex);

        /*
         * Wait for an update or a timeout.
         *
         * If Acquisition stops sending updates,
         * the timeout still wakes this thread.
         */

        get_wait_deadline(&deadline);

        wait_result = pthread_cond_timedwait(
            &health_updated,
            &sensor_mutex,
            &deadline
        );

        /*
         * ETIMEDOUT is expected.
         * Other errors are reported.
         */

        if (wait_result != 0 &&
            wait_result != ETIMEDOUT)
        {
            pthread_mutex_unlock(&sensor_mutex);

            fprintf(
                stderr,
                "[HEALTH] Condition wait failed: %s\n",
                strerror(wait_result)
            );

            continue;
        }

        /*
         * Take a consistent snapshot and calculate
         * freshness while holding the mutex.
         */

        if (!sample_initialized)
        {
            pthread_mutex_unlock(&sensor_mutex);

            printf(
                "[HEALTH] Waiting for first sensor sample.\n"
            );

            continue;
        }

        get_current_time(&now);

        last_update = sensor_cache.last_update;
        valid = sensor_cache.valid;
        sequence = sensor_cache.sequence_number;

        age = elapsed_ms(last_update, now);

        /*
         * Mark the shared sample invalid if stale.
         *
         * Acquisition will restore validity when
         * it publishes the next fresh sample.
         */

        if (age > STALE_LIMIT_MS)
        {
            sensor_cache.valid = 0;
            valid = 0;
        }

        pthread_mutex_unlock(&sensor_mutex);

        /*
         * Logging outside critical section.
         */

        if (!valid || age > STALE_LIMIT_MS)
        {
            printf(
                "[HEALTH] WARNING: Sensor data stale! "
                "Age=%ld ms, Sequence=%u\n",
                age,
                sequence
            );
        }
        else
        {
            printf(
                "[HEALTH] Sensor data healthy. "
                "Age=%ld ms, Sequence=%u\n",
                age,
                sequence
            );
        }
    }

    return NULL;
}


/* =====================================================
   MAIN PROCESS
   ===================================================== */

int main(void)
{
    pthread_t acquisition_tid;
    pthread_t ipc_tid;
    pthread_t health_tid;

    int rc;

    printf(
        "\n====================================\n"
        " QNX AutoSafe - SensorService\n"
        " Phase 3: Synchronization Integrated\n"
        "====================================\n"
    );

    /*
     * Shared data and synchronization objects
     * are initialized before thread creation.
     */

    memset(&sensor_cache, 0, sizeof(sensor_cache));

    /*
     * Create Acquisition Thread.
     */

    rc = pthread_create(
        &acquisition_tid,
        NULL,
        acquisition_thread,
        NULL
    );

    if (rc != 0)
    {
        fprintf(
            stderr,
            "Acquisition thread creation failed: %s\n",
            strerror(rc)
        );

        return EXIT_FAILURE;
    }

    /*
     * Create IPC Server Thread.
     */

    rc = pthread_create(
        &ipc_tid,
        NULL,
        ipc_server_thread,
        NULL
    );

    if (rc != 0)
    {
        fprintf(
            stderr,
            "IPC thread creation failed: %s\n",
            strerror(rc)
        );

        return EXIT_FAILURE;
    }

    /*
     * Create Health Monitor Thread.
     */

    rc = pthread_create(
        &health_tid,
        NULL,
        health_monitor_thread,
        NULL
    );

    if (rc != 0)
    {
        fprintf(
            stderr,
            "Health thread creation failed: %s\n",
            strerror(rc)
        );

        return EXIT_FAILURE;
    }

    printf(
        "[MAIN] All three SensorService threads started.\n"
    );

    /*
     * Wait for threads.
     * These threads run continuously in this phase.
     */

    pthread_join(acquisition_tid, NULL);
    pthread_join(ipc_tid, NULL);
    pthread_join(health_tid, NULL);

    return EXIT_SUCCESS;
}
