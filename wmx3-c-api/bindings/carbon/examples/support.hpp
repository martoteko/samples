#pragma once
#include "wmx3c.h"

// Storage for a single run. Handle is only called after a successful open.
const char* Sdk();
wmx3c_device** Out();
wmx3c_device* Handle();
char* Message();
uint32_t* Ids();
wmx3c_axis_status* Axes();
bool Ready();
wmx3c_log_sample* Samples();
uint32_t* Count();
uint32_t* Overflow();
void StartClock();
bool AcceptBatch();
bool Empty();
int Report(int code);
void Sleep();
