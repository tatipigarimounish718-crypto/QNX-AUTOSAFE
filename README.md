# QNX AutoSafe – Real-Time Safety & Control Platform

A multi-process, multithreaded safety and control simulation developed using **C and QNX Neutrino RTOS**. The project demonstrates real-time application architecture, inter-process communication, POSIX thread synchronization, periodic execution, and fail-safe control behaviour.

## 1. Project Overview

QNX AutoSafe is a software-based safety and control simulation designed to demonstrate how independent processes coordinate in a real-time operating system.

The application consists of three independent processes:

- **Sensor Service** – Acquires and provides simulated sensor measurements.
- **Safety Supervisor** – Evaluates sensor information and determines the system safety state.
- **Control Manager** – Requests sensor data and safety decisions, executes periodic control logic, and selects the appropriate control action.

The Control Manager communicates independently with both Sensor Service and Safety Supervisor using QNX native message passing.

The system is designed to adopt restrictive control behaviour when sensor information is invalid, a required service becomes unavailable, or a safety decision cannot be obtained.

## 2. System Architecture

```text
       +----------------------+
       |    Sensor Service    |
       |----------------------|
       | Simulated Acquisition|
       | IPC Server           |
       | Health Monitor       |
       +----------+-----------+
                  |
                  | QNX Message Passing
                  | Request / Reply
                  |
                  v
       +----------------------+
       |    Control Manager  |
       |----------------------|
       | Periodic Control     |
       | Diagnostics / Logging|
       | Health Monitor       |
       +----------+-----------+
                  ^
                  |
                  | QNX Message Passing
                  | Request / Reply
                  |
       +----------+-----------+
       |  Safety Supervisor   |
       |----------------------|
       | IPC Server           |
       | Safety Evaluation    |
       +----------------------+
```

**Communication model:** Control Manager maintains separate request/reply interactions with Sensor Service and Safety Supervisor. The services are not connected as a serial processing chain.

## 3. Process and Thread Architecture

The application contains three processes and eight threads.

| Process | Thread | Responsibility |
|---|---|---|
| Sensor Service | Acquisition | Updates simulated sensor values |
| Sensor Service | IPC Server | Handles sensor-data requests |
| Sensor Service | Health Monitor | Monitors service/acquisition health |
| Safety Supervisor | IPC Server | Handles safety-evaluation requests |
| Safety Supervisor | Safety Evaluation | Evaluates sensor conditions |
| Control Manager | Periodic Control | Executes periodic control operations |
| Control Manager | Diagnostic/Logging | Handles diagnostic and logging activity |
| Control Manager | Health Monitor | Monitors required service health |

## 4. Technical Concepts Implemented

### QNX Inter-Process Communication

The project uses QNX native synchronous message passing:

- `name_attach()` – Registers a named server endpoint.
- `name_open()` – Opens a connection to a named service.
- `MsgSend()` – Sends a request and waits for a reply.
- `MsgReceive()` – Receives client requests.
- `MsgReply()` – Sends a response to the client.

### Multithreading and Synchronization

POSIX threads are used to separate concurrent application responsibilities.

Synchronization mechanisms implemented include:

- Mutexes
- Condition variables
- Semaphores
- Bounded queues

These mechanisms coordinate concurrent activities and shared data within individual processes.

### Periodic Real-Time Execution

The Control Manager uses a periodic control thread configured with a **500 ms cycle**.

The implementation uses:

- `clock_nanosleep()`
- `CLOCK_MONOTONIC`
- `TIMER_ABSTIME`

An absolute-time scheduling approach is used to reduce cumulative timing drift.

### Fail-Safe Control Behaviour

The application evaluates sensor information and service availability before selecting a control action.

**Safety states**

| State | Meaning |
|---|---|
| SAFE | Operating conditions satisfy configured simulation limits |
| CAUTION | A monitored parameter requires restrictive control |
| EMERGENCY_STOP | An emergency condition has been detected |

**Control actions**

| Action | Purpose |
|---|---|
| ENABLE | Permits normal simulated operation |
| LIMIT_SPEED | Applies a simulated speed restriction |
| STOP | Represents an emergency stop |
| INHIBIT | Prevents normal operation when required information or services are unavailable |

The Control Manager does not authorize ENABLE when sensor information is invalid, the safety decision is unknown, or a required service is unavailable.

## 5. Simulated Sensor Inputs

The application uses three simulated inputs:

- Distance
- Temperature
- Speed

Illustrative safety thresholds:

| Parameter | Safe | Caution | Emergency |
|---|---|---|---|
| Distance | > 80 cm | > 30 cm and ≤ 80 cm | ≤ 30 cm |
| Temperature | < 55 °C | 55–<70 °C | ≥ 70 °C |

These thresholds are simulation parameters and are not validated automotive safety limits.

## 6. Fault Handling and Verification

The implementation was tested under normal operating conditions and selected fault scenarios.

| Test | Scenario | Observed Behaviour |
|---|---|---|
| Normal operation | All three processes running | Processes operated together successfully |
| Invalid sensor data | Negative distance value | EMERGENCY_STOP and STOP |
| Sensor Service failure | Sensor Service terminated | Sensor request failure detected; INHIBIT selected |
| Safety Supervisor failure | Safety Supervisor terminated | Safety decision treated as UNKNOWN; INHIBIT selected |

These tests demonstrate the application's implemented fault-response behaviour within the tested simulation scenarios.

## 7. Development Environment

| Component | Details |
|---|---

## 8.Technical Documentation

For the complete technical explanation of the architecture, process design, thread implementation, QNX IPC, synchronization, safety logic, and verification:

[QNX AutoSafe - Technical Project Documentation (PDF)](docs/QNX_AutoSafe_Technical_Project_Documentation.pdf)