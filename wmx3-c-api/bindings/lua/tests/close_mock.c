// Linux test interposer. Never open the engine or pass this sentinel to WMX3.
#include "wmx3c.h"

static uint64_t sentinel;

int32_t wmx3c_open(const char *dir, uint32_t flags, uint32_t timeout, wmx3c_device **out)
{
    (void)dir;
    (void)flags;
    (void)timeout;
    *out = (wmx3c_device *)&sentinel;
    return WMX3C_OK;
}

int32_t wmx3c_close(wmx3c_device *device)
{
    (void)device;
    return WMX3C_ERR_STATE;
}

int32_t wmx3c_log_start(wmx3c_device *device, uint32_t channel, uint32_t axis)
{
    (void)device;
    (void)channel;
    (void)axis;
    return WMX3C_OK;
}

int32_t wmx3c_log_close(wmx3c_device *device)
{
    (void)device;
    return WMX3C_ERR_BUFFER;
}
