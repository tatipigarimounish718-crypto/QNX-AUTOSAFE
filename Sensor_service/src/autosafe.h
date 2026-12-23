
#ifndef AUTOSAFE_H
#define AUTOSAFE_H

#include <time.h>

/* Message types */
#define MSG_GET_SENSOR  1
#define MSG_EVALUATE    2

/* Safety states */
#define SAFE            0
#define CAUTION         1
#define EMERGENCY_STOP  2

/* Message sent between processes */
typedef struct
{
    int type;
    int distance_cm;
    int temperature_c;
    int speed_kph;

} AppMessage;

/* Sensor data returned by SensorService */
typedef struct
{
    int distance_cm;
    int temperature_c;
    int speed_kph;

} SensorData;

/* Safety decision returned by SafetySupervisor */
typedef struct
{
    int state;

} SafetyReply;

/* Shared data used by SensorService threads */
typedef struct
{
    int distance_cm;
    int temperature_c;
    int speed_kph;

    unsigned int sequence_number;

    int valid;

    struct timespec last_update;

} SharedSensorData;

#endif
