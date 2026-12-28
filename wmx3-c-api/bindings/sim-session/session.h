#pragma once
// One dedicated Simulation per process. Serialize calls.
// Negative values are errors. poll returns 1 on timeout, drain returns rows read.
int sim_open(void);
int sim_prepare(void);
int sim_record(void);
int sim_relative(double distance);
int sim_poll(int ms);
int sim_drain(void);
int sim_stop_log(void);
int sim_return_home(void);
int sim_close(void);
