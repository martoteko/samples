#ifndef WMX3LV_H
#define WMX3LV_H
#ifdef __cplusplus
extern "C" {
#endif
/* C calling convention, signed 32-bit int, DBL. One session per process. */
int lv_connect(const char *sdk_dir, int *session);
int lv_servo(int session, int on);
int lv_home(int session);
int lv_move(int session, double distance, double speed);
int lv_stop(int session);
int lv_sample(int session, int *state, double *position, double *velocity);
int lv_close(int session);
#ifdef __cplusplus
}
#endif
#endif
