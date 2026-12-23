
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include <errno.h>

#include <sys/dispatch.h>
#include <sys/neutrino.h>

#include "autosafe.h"

/* Queue configuration */
#define QUEUE_SIZE 8

/* Illustrative input validation limits */
#define MIN_DISTANCE_CM  0
#define MAX_DISTANCE_CM  500

#define MIN_TEMPERATURE  (-40)
#define MAX_TEMPERATURE  150

#define MIN_SPEED_KPH    0
#define MAX_SPEED_KPH    300

/* =====================================================
   REQUEST QUEUE
   ===================================================== */

/*
 * Each queue entry stores:
 * 1. The sensor evaluation request.
 * 2. The rcvid needed to reply to the original client.
 */

typedef struct
{
    AppMessage request;
    int rcvid;

} SafetyRequest;

/* Shared circular queue */

static SafetyRequest request_queue[QUEUE_SIZE];

static int read_index = 0;
static int write_index = 0;
static int queue_count = 0;

/* Synchronization objects */

static pthread_mutex_t queue_mutex =
    PTHREAD_MUTEX_INITIALIZER;

static pthread_cond_t queue_not_empty =
    PTHREAD_COND_INITIALIZER;


/* Thread declarations */

void *ipc_server_thread(void *arg);
void *safety_evaluation_thread(void *arg);


/* =====================================================
   QUEUE OPERATIONS
   ===================================================== */

/*
 * Insert a request into the queue.
 *
 * Returns:
 * 0        - request inserted successfully
 * EAGAIN   - queue is full
 */

static int enqueue_request(
    AppMessage request,
    int rcvid)
{
    int result = 0;

    pthread_mutex_lock(&queue_mutex);

    if (queue_count == QUEUE_SIZE)
    {
        result = EAGAIN;
    }
    else
    {
        request_queue[write_index].request = request;

        request_queue[write_index].rcvid = rcvid;

        write_index = (write_index + 1) % QUEUE_SIZE;

        queue_count++;

        /*
         * Notify the Evaluation Thread that
         * a request is available.
         */

        pthread_cond_signal(&queue_not_empty);
    }

    pthread_mutex_unlock(&queue_mutex);

    return result;
}


/*
 * Remove one request from the queue.
 *
 * The function waits when the queue is empty.
 */

static SafetyRequest dequeue_request(void)
{
    SafetyRequest item;

    pthread_mutex_lock(&queue_mutex);

    /*
     * Wait until a request becomes available.
     */

    while (queue_count == 0)
    {
        pthread_cond_wait(
            &queue_not_empty,
            &queue_mutex
        );
    }

    /*
     * Remove the oldest request.
     */

    item = request_queue[read_index];

    read_index = (read_index + 1) % QUEUE_SIZE;

    queue_count--;

    pthread_mutex_unlock(&queue_mutex);

    return item;
}


/* =====================================================
   SAFETY EVALUATION
   ===================================================== */

/*
 * Validate incoming sensor values and calculate
 * the safety state.
 *
 * Invalid data is treated as EMERGENCY_STOP
 * to preserve the existing project protocol.
 */

static int evaluate_safety(AppMessage request)
{
    int distance;
    int temperature;
    int speed;

    distance = request.distance_cm;
    temperature = request.temperature_c;
    speed = request.speed_kph;

    /*
     * STEP 1: Validate sensor values.
     */

    if (distance < MIN_DISTANCE_CM ||
        distance > MAX_DISTANCE_CM ||
        temperature < MIN_TEMPERATURE ||
        temperature > MAX_TEMPERATURE ||
        speed < MIN_SPEED_KPH ||
        speed > MAX_SPEED_KPH)
    {
        printf(
            "[EVALUATION] INVALID SENSOR DATA. "
            "Returning EMERGENCY_STOP.\n"
        );

        return EMERGENCY_STOP;
    }

    /*
     * STEP 2: Check emergency conditions first.
     */

    if (distance <= 30 || temperature >= 70)
    {
        return EMERGENCY_STOP;
    }

    /*
     * STEP 3: Check caution conditions.
     */

    if (distance <= 80 || temperature >= 55)
    {
        return CAUTION;
    }

    /*
     * STEP 4: All conditions are safe.
     */

    return SAFE;
}


/* =====================================================
   THREAD 1: IPC SERVER
   ===================================================== */

void *ipc_server_thread(void *arg)
{
    name_attach_t *attach;

    AppMessage msg;

    int rcvid;
    int result;

    attach = (name_attach_t *)arg;

    printf("[IPC] SafetySupervisor IPC thread started.\n");

    while (1)
    {
        /*
         * Receive a request from ControlManager.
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

        /*
         * Check request type.
         */

        if (msg.type != MSG_EVALUATE)
        {
            printf("[IPC] Unsupported message type.\n");

            MsgReply(rcvid, EINVAL, NULL, 0);

            continue;
        }

        printf("[IPC] Safety request received.\n");

        /*
         * Insert request and its rcvid into queue.
         */

        result = enqueue_request(msg, rcvid);

        /*
         * If queue is full, reject the request.
         */

        if (result == EAGAIN)
        {
            printf(
                "[IPC] Request queue FULL. "
                "Rejecting request.\n"
            );

            MsgReply(rcvid, EAGAIN, NULL, 0);
        }
        else
        {
            printf(
                "[IPC] Request inserted into queue.\n"
            );
        }
    }

    return NULL;
}


/* =====================================================
   THREAD 2: SAFETY EVALUATION
   ===================================================== */

void *safety_evaluation_thread(void *arg)
{
    (void)arg;

    printf(
        "[EVALUATION] Safety Evaluation thread started.\n"
    );

    while (1)
    {
        SafetyRequest item;

        SafetyReply reply;

        /*
         * Get the next request.
         *
         * If queue is empty, this function blocks
         * until IPC Server inserts a request.
         */

        item = dequeue_request();

        printf(
            "[EVALUATION] Processing request.\n"
        );

        /*
         * Perform safety evaluation outside
         * the queue critical section.
         */

        reply.state = evaluate_safety(item.request);

        /*
         * Send response to the original client.
         *
         * The Evaluation Thread uses the rcvid
         * received and stored by the IPC Server.
         */

        if (MsgReply(
                item.rcvid,
                0,
                &reply,
                sizeof(reply)) == -1)
        {
            perror(
                "[EVALUATION] MsgReply failed"
            );
        }
        else
        {
            switch (reply.state)
            {
                case SAFE:
                    printf(
                        "[EVALUATION] Decision: SAFE\n"
                    );
                    break;

                case CAUTION:
                    printf(
                        "[EVALUATION] Decision: CAUTION\n"
                    );
                    break;

                case EMERGENCY_STOP:
                    printf(
                        "[EVALUATION] Decision: "
                        "EMERGENCY_STOP\n"
                    );
                    break;
            }
        }
    }

    return NULL;
}


/* =====================================================
   MAIN PROCESS
   ===================================================== */

int main(void)
{
    pthread_t ipc_tid;
    pthread_t evaluation_tid;

    name_attach_t *attach;

    int rc;

    printf(
        "\n====================================\n"
        " QNX AutoSafe - SafetySupervisor\n"
        " Phase 4: Multithreaded Implementation\n"
        "====================================\n"
    );

    /*
     * Register the service.
     *
     * The returned channel is used by the IPC
     * Server Thread.
     */

    attach = name_attach(
        NULL,
        "SafetySupervisor",
        0
    );

    if (attach == NULL)
    {
        perror("[MAIN] name_attach failed");
        return EXIT_FAILURE;
    }

    printf(
        "[MAIN] SafetySupervisor service registered.\n"
    );

    /*
     * Create Safety Evaluation Thread first.
     */

    rc = pthread_create(
        &evaluation_tid,
        NULL,
        safety_evaluation_thread,
        NULL
    );

    if (rc != 0)
    {
        fprintf(
            stderr,
            "[MAIN] Evaluation thread creation failed: %s\n",
            strerror(rc)
        );

        name_detach(attach, 0);

        return EXIT_FAILURE;
    }

    /*
     * Create IPC Server Thread.
     */

    rc = pthread_create(
        &ipc_tid,
        NULL,
        ipc_server_thread,
        attach
    );

    if (rc != 0)
    {
        fprintf(
            stderr,
            "[MAIN] IPC thread creation failed: %s\n",
            strerror(rc)
        );

        /*
         * Terminate the process rather than leaving
         * a partially functioning safety service.
         */

        exit(EXIT_FAILURE);
    }

    printf(
        "[MAIN] Both SafetySupervisor threads started.\n"
    );

    /*
     * Wait for both threads.
     *
     * They run continuously in this phase.
     */

    pthread_join(ipc_tid, NULL);

    pthread_join(evaluation_tid, NULL);

    name_detach(attach, 0);

    return EXIT_SUCCESS;
}
