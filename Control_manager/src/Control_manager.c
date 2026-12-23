
#define _POSIX_C_SOURCE 200809L

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <time.h>
#include <unistd.h>
#include <pthread.h>

#include <sys/dispatch.h>
#include <sys/neutrino.h>

#include "autosafe.h"

/* =====================================================
   CONFIGURATION
   ===================================================== */

#define CONTROL_PERIOD_MS    500
#define HEALTH_CHECK_MS      500
#define HEARTBEAT_LIMIT_MS   1500

#define EVENT_QUEUE_SIZE     32

#define SYSTEM_ARMED         1

/* Simulated control commands */

#define CMD_ENABLE           0
#define CMD_LIMIT_SPEED      1
#define CMD_STOP             2
#define CMD_INHIBIT          3

/* Internal value: no valid safety decision received */

#define SAFETY_UNKNOWN      -1


/* =====================================================
   DATA STRUCTURES
   ===================================================== */

typedef struct
{
    unsigned long sequence;

    int distance;
    int temperature;
    int speed;

    int safety_state;
    int command;

    int sensor_ok;
    int safety_ok;

    int error_code;

} LogEvent;


typedef struct
{
    int distance;
    int temperature;
    int speed;

    int safety_state;
    int command;

    int sensor_healthy;
    int safety_healthy;

    int fault_latched;

    unsigned long heartbeat_ms;
    unsigned long cycle_count;

} ControlState;


/* =====================================================
   GLOBAL VARIABLES
   ===================================================== */

/* QNX connection IDs */

static int sensor_coid = -1;
static int safety_coid = -1;

/* System arming configuration */

static const int system_armed = SYSTEM_ARMED;

/* Shared control state */

static ControlState control_state =
{
    .distance = 0,
    .temperature = 0,
    .speed = 0,

    .safety_state = SAFETY_UNKNOWN,
    .command = CMD_INHIBIT,

    .sensor_healthy = 0,
    .safety_healthy = 0,

    .fault_latched = 1,

    .heartbeat_ms = 0,
    .cycle_count = 0
};

static pthread_mutex_t state_mutex =
    PTHREAD_MUTEX_INITIALIZER;

static pthread_cond_t state_changed =
    PTHREAD_COND_INITIALIZER;


/* Diagnostic event queue */

static LogEvent event_queue[EVENT_QUEUE_SIZE];

static int queue_read = 0;
static int queue_write = 0;
static int queue_count = 0;

static unsigned long dropped_events = 0;

static pthread_mutex_t queue_mutex =
    PTHREAD_MUTEX_INITIALIZER;

static pthread_cond_t queue_not_empty =
    PTHREAD_COND_INITIALIZER;


/* =====================================================
   TIME UTILITIES
   ===================================================== */

static unsigned long monotonic_ms(void)
{
    struct timespec ts;

    if (clock_gettime(CLOCK_MONOTONIC, &ts) == -1)
    {
        return 0;
    }

    return (unsigned long)(ts.tv_sec * 1000UL)
         + (unsigned long)(ts.tv_nsec / 1000000UL);
}


static void add_ms(struct timespec *ts, long ms)
{
    ts->tv_sec += ms / 1000;

    ts->tv_nsec += (ms % 1000) * 1000000L;

    if (ts->tv_nsec >= 1000000000L)
    {
        ts->tv_sec++;

        ts->tv_nsec -= 1000000000L;
    }
}


static int timespec_reached(const struct timespec *now,
                            const struct timespec *deadline)
{
    if (now->tv_sec > deadline->tv_sec)
        return 1;

    if (now->tv_sec == deadline->tv_sec &&
        now->tv_nsec >= deadline->tv_nsec)
        return 1;

    return 0;
}


static void sleep_ms(long ms)
{
    struct timespec delay;

    delay.tv_sec = ms / 1000;

    delay.tv_nsec = (ms % 1000) * 1000000L;

    while (nanosleep(&delay, &delay) == -1 &&
           errno == EINTR)
    {
        /* Continue remaining sleep */
    }
}


/* =====================================================
   SERVICE CONNECTIONS
   ===================================================== */

static int connect_service(const char *service_name)
{
    int coid;

    for (int attempt = 1; attempt <= 20; attempt++)
    {
        coid = name_open(service_name, 0);

        if (coid != -1)
        {
            printf("[CONTROL] Connected to %s\n",
                   service_name);

            return coid;
        }

        printf("[CONTROL] Waiting for %s (%d/20)\n",
               service_name, attempt);

        sleep_ms(500);
    }

    fprintf(stderr,
            "[CONTROL] Connection failed: %s : %s\n",
            service_name,
            strerror(errno));

    return -1;
}


/* =====================================================
   DIAGNOSTIC EVENT QUEUE
   ===================================================== */

static void enqueue_log(const LogEvent *event)
{
    pthread_mutex_lock(&queue_mutex);

    if (queue_count >= EVENT_QUEUE_SIZE)
    {
        /*
         * Never block the periodic control thread
         * waiting for diagnostic queue space.
         */

        dropped_events++;

        pthread_mutex_unlock(&queue_mutex);

        return;
    }

    event_queue[queue_write] = *event;

    queue_write =
        (queue_write + 1) % EVENT_QUEUE_SIZE;

    queue_count++;

    pthread_cond_signal(&queue_not_empty);

    pthread_mutex_unlock(&queue_mutex);
}


static int dequeue_log(LogEvent *event,
                       unsigned long *dropped)
{
    pthread_mutex_lock(&queue_mutex);

    while (queue_count == 0)
    {
        pthread_cond_wait(&queue_not_empty,
                          &queue_mutex);
    }

    *event = event_queue[queue_read];

    queue_read =
        (queue_read + 1) % EVENT_QUEUE_SIZE;

    queue_count--;

    *dropped = dropped_events;

    dropped_events = 0;

    pthread_mutex_unlock(&queue_mutex);

    return 0;
}


/* =====================================================
   CONTROL COMMAND SELECTION
   ===================================================== */

static int select_command(int safety_state,
                          int fault_latched,
                          int sensor_ok,
                          int safety_ok)
{
    /*
     * Communication or service failure:
     * normal operation is prohibited.
     */

    if (!sensor_ok || !safety_ok)
    {
        return CMD_INHIBIT;
    }

    /*
     * A valid emergency decision must produce STOP.
     */

    if (safety_state == EMERGENCY_STOP)
    {
        return CMD_STOP;
    }

    /*
     * A previous fault remains latched until
     * a valid SAFE decision is received.
     */

    if (fault_latched)
    {
        return CMD_INHIBIT;
    }

    if (!system_armed)
    {
        return CMD_INHIBIT;
    }

    if (safety_state == CAUTION)
    {
        return CMD_LIMIT_SPEED;
    }

    if (safety_state == SAFE)
    {
        return CMD_ENABLE;
    }

    return CMD_INHIBIT;
}


/* =====================================================
   UPDATE SHARED CONTROL STATE
   ===================================================== */

static void publish_result(const SensorData *sensor,
                           int sensor_ok,
                           int safety_ok,
                           int safety_state,
                           int error_code)
{
    LogEvent event;

    memset(&event, 0, sizeof(event));

    pthread_mutex_lock(&state_mutex);

    /*
     * Any communication failure latches a fault.
     */

    if (!sensor_ok || !safety_ok)
    {
        control_state.fault_latched = 1;
    }

    /*
     * Recovery requires a successful sensor request
     * and a successful, valid SAFE decision.
     */

    if (sensor_ok &&
        safety_ok &&
        safety_state == SAFE)
    {
        control_state.fault_latched = 0;
    }

    /*
     * Update sensor information only when valid.
     */

    if (sensor_ok)
    {
        control_state.distance = sensor->distance_cm;

        control_state.temperature =
            sensor->temperature_c;

        control_state.speed = sensor->speed_kph;
    }

    control_state.sensor_healthy = sensor_ok;

    control_state.safety_healthy = safety_ok;

    control_state.safety_state = safety_state;

    control_state.command =
        select_command(safety_state,
                       control_state.fault_latched,
                       sensor_ok,
                       safety_ok);

    control_state.cycle_count++;

    /*
     * Prepare an independent diagnostic event.
     */

    event.sequence = control_state.cycle_count;

    event.distance = control_state.distance;

    event.temperature = control_state.temperature;

    event.speed = control_state.speed;

    event.safety_state = safety_state;

    event.command = control_state.command;

    event.sensor_ok = sensor_ok;

    event.safety_ok = safety_ok;

    event.error_code = error_code;

    pthread_cond_broadcast(&state_changed);

    pthread_mutex_unlock(&state_mutex);

    /*
     * Logging happens outside the state mutex.
     */

    enqueue_log(&event);
}


/* =====================================================
   ONE COMPLETE CONTROL CYCLE
   ===================================================== */

static void perform_control_cycle(void)
{
    AppMessage sensor_request;

    SensorData sensor_reply;

    AppMessage safety_request;

    SafetyReply safety_reply;

    int error_code = 0;

    int sensor_ok = 0;

    int safety_ok = 0;

    int safety_state = SAFETY_UNKNOWN;


    memset(&sensor_request, 0, sizeof(sensor_request));

    memset(&sensor_reply, 0, sizeof(sensor_reply));

    sensor_request.type = MSG_GET_SENSOR;


    /*
     * STEP 1:
     * Request sensor information.
     */

    if (MsgSend(sensor_coid,
                &sensor_request,
                sizeof(sensor_request),
                &sensor_reply,
                sizeof(sensor_reply)) == -1)
    {
        error_code = errno;

        fprintf(stderr,
                "[CONTROL] Sensor request failed: %s\n",
                strerror(error_code));

        publish_result(&sensor_reply,
                       0,
                       0,
                       SAFETY_UNKNOWN,
                       error_code);

        return;
    }

    sensor_ok = 1;


    /*
     * STEP 2:
     * Prepare safety evaluation request.
     */

    memset(&safety_request, 0, sizeof(safety_request));

    memset(&safety_reply, 0, sizeof(safety_reply));

    safety_request.type = MSG_EVALUATE;

    safety_request.distance_cm =
        sensor_reply.distance_cm;

    safety_request.temperature_c =
        sensor_reply.temperature_c;

    safety_request.speed_kph =
        sensor_reply.speed_kph;


    /*
     * STEP 3:
     * Request evaluation from SafetySupervisor.
     */

    if (MsgSend(safety_coid,
                &safety_request,
                sizeof(safety_request),
                &safety_reply,
                sizeof(safety_reply)) == -1)
    {
        error_code = errno;

        fprintf(stderr,
                "[CONTROL] Safety request failed: %s\n",
                strerror(error_code));

        publish_result(&sensor_reply,
                       sensor_ok,
                       0,
                       SAFETY_UNKNOWN,
                       error_code);

        return;
    }


    /*
     * STEP 4:
     * Validate the returned safety state.
     */

    safety_state = safety_reply.state;

    if (safety_state != SAFE &&
        safety_state != CAUTION &&
        safety_state != EMERGENCY_STOP)
    {
        error_code = EINVAL;

        fprintf(stderr,
                "[CONTROL] Invalid safety response\n");

        publish_result(&sensor_reply,
                       sensor_ok,
                       0,
                       SAFETY_UNKNOWN,
                       error_code);

        return;
    }

    safety_ok = 1;


    /*
     * STEP 5:
     * Update final control state.
     */

    publish_result(&sensor_reply,
                   sensor_ok,
                   safety_ok,
                   safety_state,
                   0);
}


/* =====================================================
   THREAD 1: PERIODIC CONTROL THREAD
   ===================================================== */

static void *control_thread(void *arg)
{
    struct timespec next_release;

    struct timespec now;

    int rc;

    (void)arg;

    printf("[CONTROL] Periodic Control Thread started\n");

    /*
     * Establish first absolute release time.
     */

    clock_gettime(CLOCK_MONOTONIC, &next_release);

    add_ms(&next_release, CONTROL_PERIOD_MS);


    while (1)
    {
        /*
         * Wait until the next absolute release time.
         * Do not add the period again before sleeping.
         */

        do
        {
            rc = clock_nanosleep(CLOCK_MONOTONIC,
                                 TIMER_ABSTIME,
                                 &next_release,
                                 NULL);
        }
        while (rc == EINTR);

        if (rc != 0)
        {
            fprintf(stderr,
                    "[CONTROL] Periodic sleep failed: %s\n",
                    strerror(rc));

            clock_gettime(CLOCK_MONOTONIC, &next_release);

            add_ms(&next_release, CONTROL_PERIOD_MS);

            continue;
        }


        /*
         * Update heartbeat at the beginning
         * of this control cycle.
         */

        pthread_mutex_lock(&state_mutex);

        control_state.heartbeat_ms = monotonic_ms();

        pthread_cond_broadcast(&state_changed);

        pthread_mutex_unlock(&state_mutex);


        /*
         * Execute one control cycle.
         */

        perform_control_cycle();


        /*
         * Advance to the next release point.
         */

        clock_gettime(CLOCK_MONOTONIC, &now);

        add_ms(&next_release, CONTROL_PERIOD_MS);


        /*
         * If the current cycle missed a release,
         * skip missed periods rather than executing
         * multiple catch-up cycles.
         */

        while (timespec_reached(&now, &next_release))
        {
            add_ms(&next_release, CONTROL_PERIOD_MS);
        }
    }

    return NULL;
}


/* =====================================================
   DIAGNOSTIC DISPLAY UTILITIES
   ===================================================== */

static const char *safety_name(int state)
{
    switch (state)
    {
        case SAFE:
            return "SAFE";

        case CAUTION:
            return "CAUTION";

        case EMERGENCY_STOP:
            return "EMERGENCY_STOP";

        default:
            return "UNKNOWN";
    }
}


static const char *command_name(int command)
{
    switch (command)
    {
        case CMD_ENABLE:
            return "ENABLE";

        case CMD_LIMIT_SPEED:
            return "LIMIT_SPEED";

        case CMD_STOP:
            return "STOP";

        case CMD_INHIBIT:
            return "INHIBIT";

        default:
            return "UNKNOWN";
    }
}


/* =====================================================
   THREAD 2: DIAGNOSTIC THREAD
   ===================================================== */

static void *diagnostic_thread(void *arg)
{
    LogEvent event;

    unsigned long dropped;

    (void)arg;

    printf("[DIAGNOSTIC] Logging Thread started\n");

    while (1)
    {
        dequeue_log(&event, &dropped);

        printf("\n========== CONTROL EVENT ==========\n");

        printf("Cycle: %lu\n", event.sequence);

        printf("Distance: %d cm\n", event.distance);

        printf("Temperature: %d C\n", event.temperature);

        printf("Speed: %d km/h\n", event.speed);

        printf("Safety decision: %s\n",
               safety_name(event.safety_state));

        printf("Control command: %s\n",
               command_name(event.command));

        printf("Sensor healthy: %s\n",
               event.sensor_ok ? "YES" : "NO");

        printf("Safety service healthy: %s\n",
               event.safety_ok ? "YES" : "NO");

        if (event.error_code != 0)
        {
            printf("Error: %s\n",
                   strerror(event.error_code));
        }

        if (dropped > 0)
        {
            printf("Dropped diagnostic events: %lu\n",
                   dropped);
        }

        printf("===================================\n");
    }

    return NULL;
}


/* =====================================================
   THREAD 3: HEALTH MONITOR THREAD
   ===================================================== */

static void *health_thread(void *arg)
{
    struct timespec deadline;

    unsigned long heartbeat;

    unsigned long now;

    int timeout_detected;

    LogEvent event;

    (void)arg;

    printf("[HEALTH] Health Monitor Thread started\n");

    while (1)
    {
        /*
         * The condition variable uses its default
         * CLOCK_REALTIME clock for timed waits.
         */

        clock_gettime(CLOCK_REALTIME, &deadline);

        add_ms(&deadline, HEALTH_CHECK_MS);

        pthread_mutex_lock(&state_mutex);

        pthread_cond_timedwait(&state_changed,
                               &state_mutex,
                               &deadline);

        heartbeat = control_state.heartbeat_ms;

        now = monotonic_ms();

        timeout_detected =
            (heartbeat == 0 ||
             now - heartbeat > HEARTBEAT_LIMIT_MS);


        if (timeout_detected)
        {
            /*
             * Record a fault only when the command
             * has not already been inhibited.
             */

            if (control_state.command != CMD_INHIBIT)
            {
                printf("[HEALTH] Control heartbeat timeout!\n");

                memset(&event, 0, sizeof(event));

                event.sequence = control_state.cycle_count;

                event.distance = control_state.distance;

                event.temperature = control_state.temperature;

                event.speed = control_state.speed;

                event.safety_state = SAFETY_UNKNOWN;

                event.command = CMD_INHIBIT;

                event.sensor_ok = control_state.sensor_healthy;

                event.safety_ok = control_state.safety_healthy;

                event.error_code = ETIMEDOUT;
            }

            control_state.fault_latched = 1;

            control_state.command = CMD_INHIBIT;
        }
        else
        {
            memset(&event, 0, sizeof(event));
        }

        pthread_mutex_unlock(&state_mutex);


        /*
         * Send health fault to diagnostic queue
         * outside the state mutex.
         */

        if (timeout_detected &&
            event.error_code == ETIMEDOUT)
        {
            enqueue_log(&event);
        }
    }

    return NULL;
}


/* =====================================================
   MAIN FUNCTION
   ===================================================== */

int main(void)
{
    pthread_t control_tid;

    pthread_t diagnostic_tid;

    pthread_t health_tid;

    int rc;

    printf("\n");

    printf("========================================\n");

    printf(" QNX AutoSafe - ControlManager\n");

    printf("========================================\n");


    /*
     * STEP 1: Connect to SensorService.
     */

    sensor_coid = connect_service("SensorService");

    if (sensor_coid == -1)
    {
        return EXIT_FAILURE;
    }


    /*
     * STEP 2: Connect to SafetySupervisor.
     */

    safety_coid = connect_service("SafetySupervisor");

    if (safety_coid == -1)
    {
        name_close(sensor_coid);

        return EXIT_FAILURE;
    }


    /*
     * STEP 3: Initialize heartbeat.
     */

    pthread_mutex_lock(&state_mutex);

    control_state.heartbeat_ms = monotonic_ms();

    pthread_mutex_unlock(&state_mutex);


    /*
     * STEP 4: Create Diagnostic Thread.
     */

    rc = pthread_create(&diagnostic_tid,
                        NULL,
                        diagnostic_thread,
                        NULL);

    if (rc != 0)
    {
        fprintf(stderr,
                "[MAIN] Diagnostic thread creation failed: %s\n",
                strerror(rc));

        name_close(sensor_coid);

        name_close(safety_coid);

        return EXIT_FAILURE;
    }


    /*
     * STEP 5: Create Health Monitor Thread.
     */

    rc = pthread_create(&health_tid,
                        NULL,
                        health_thread,
                        NULL);

    if (rc != 0)
    {
        fprintf(stderr,
                "[MAIN] Health thread creation failed: %s\n",
                strerror(rc));

        name_close(sensor_coid);

        name_close(safety_coid);

        return EXIT_FAILURE;
    }


    /*
     * STEP 6: Create Periodic Control Thread.
     */

    rc = pthread_create(&control_tid,
                        NULL,
                        control_thread,
                        NULL);

    if (rc != 0)
    {
        fprintf(stderr,
                "[MAIN] Control thread creation failed: %s\n",
                strerror(rc));

        name_close(sensor_coid);

        name_close(safety_coid);

        return EXIT_FAILURE;
    }


    printf("[MAIN] All three threads created successfully\n");


    /*
     * STEP 7: Wait for thread termination.
     * The current implementation runs continuously.
     */

    pthread_join(control_tid, NULL);

    pthread_join(diagnostic_tid, NULL);

    pthread_join(health_tid, NULL);


    name_close(sensor_coid);

    name_close(safety_coid);

    return EXIT_SUCCESS;
}
