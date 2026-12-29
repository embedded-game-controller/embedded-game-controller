#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "bluetooth.h"
#include "driver_api.h"
#include "internals.h"
#include "platform.h"
#include "usb.h"
#include "usb_backend.h"
#include "utils.h"

static egc_device_driver_t *s_all_drivers[] = {
#ifdef WITH_DRIVER_GAMECUBE
    &egc_driver_gamecube,
#endif
#ifdef WITH_DRIVER_GENERIC
    &egc_driver_generic_usb,
#endif
#ifdef WITH_DRIVER_NINTENDO_SWITCH
    &egc_driver_nintendo_switch,
#endif
#ifdef WITH_DRIVER_DS3
    &egc_driver_sony_ds3,
#endif
#ifdef WITH_DRIVER_DS4
    &egc_driver_sony_ds4,
#endif
#ifdef WITH_DRIVER_WIIMOTE
    &egc_driver_wiimote,
#endif
};

typedef struct egc_input_cb_data_t {
    egc_input_device_t *device;
    const void *raw_report;
    u16 raw_report_size;
} egc_input_cb_data_t;

bool _egc_enable_accelerometer_default = true;
bool _egc_enable_gyroscope_default = true;
bool _egc_enable_touch_point_default = true;

static egc_input_device_cb s_device_added_cb = NULL;
static egc_input_device_cb s_device_removed_cb = NULL;
static egc_input_device_cb s_device_input_cb = NULL;

static egc_input_cb_data_t *s_input_cb_data = NULL;

static egc_device_driver_t *s_drivers = NULL;

void *_egc_callbacks_userdata = NULL;

static void read_interrupts(egc_input_device_t *device);

static inline const egc_device_driver_t *
get_usb_device_driver_for(const egc_device_description_t *desc)
{
    for (egc_device_driver_t *driver = s_drivers; driver != NULL; driver = driver->next) {
        if (driver->probe(desc))
            return driver;
    }

    return NULL;
}

static void interrupt_read_cb(egc_usb_transfer_t *transfer)
{
    egc_input_device_t *device = transfer->device;

    if (transfer->status == EGC_USB_TRANSFER_STATUS_COMPLETED) {
        _egc_input_device_intr_data_received(device, transfer->data, transfer->length);
    }

    read_interrupts(device);
}

static void read_interrupts(egc_input_device_t *device)
{
    egc_device_priv_t *priv = get_priv(device);

    if (device->suspended || !priv->intr_events_enabled ||
        device->connection != EGC_CONNECTION_USB || !(priv->endpoint_in & EGC_USB_ENDPOINT_IN))
        return;

    int rc = egc_device_driver_issue_intr_transfer_async(device, priv->endpoint_in, NULL,
                                                         priv->endpoint_in_size, interrupt_read_cb);
    if (rc < 0) {
        EGC_DEBUG("Could not get a in transfer (err %d)!", rc);
    }
}

static int set_suspended(egc_input_device_t *device, bool suspended)
{
    if (device->suspended == suspended)
        return 0;

    int rc = -1;
    if (device->connection == EGC_CONNECTION_USB) {
        rc = _egc_platform_backend.usb.set_suspended
                 ? _egc_platform_backend.usb.set_suspended(device, suspended)
                 : -1;
    } else if (device->connection == EGC_CONNECTION_BT) {
        if (suspended) {
            rc = _egc_bt_disconnect(device);
        }
    }
    if (rc == 0)
        device->suspended = suspended;
    return rc;
}

void egc_register_driver(egc_device_driver_t *driver)
{
    assert(driver != NULL);

    for (egc_device_driver_t *d = s_drivers; d != NULL; d = d->next) {
        if (d == driver) {
            /* This can happen if the client accidentally registers the same
             * driver twice */
            return;
        }
    }
    driver->next = s_drivers;
    s_drivers = driver;
}

void egc_register_all_drivers()
{
    for (int i = 0; i < ARRAY_SIZE(s_all_drivers); i++) {
        egc_register_driver(s_all_drivers[i]);
    }
}

/* API exposed to USB device drivers */
void egc_device_driver_set_endpoints(egc_input_device_t *device, u8 endpoint_in, u8 interval_in,
                                     u8 endpoint_out, u8 interval_out)
{
    egc_device_priv_t *priv = get_priv(device);
    priv->endpoint_in = endpoint_in;
    priv->endpoint_out = endpoint_out;
    priv->interval_in = interval_in;
    priv->interval_out = interval_out;
}

void egc_device_driver_set_read_size(egc_input_device_t *device, u8 size)
{
    egc_device_priv_t *priv = get_priv(device);
    priv->endpoint_in_size = size;
}

int egc_device_driver_send_output_report(egc_input_device_t *device, void *data, u16 length)
{
    egc_device_priv_t *priv = get_priv(device);

    int rc =
        egc_device_driver_issue_intr_transfer_async(device, priv->endpoint_out, data, length, NULL);
    if (device->connection != EGC_CONNECTION_BT && rc < 0) {
        EGC_DEBUG("Could not get a transfer for out %02x! (err %d)", ((u8 *)data)[0], rc);
    }
    return rc;
}

void _egc_input_device_intr_data_received(egc_input_device_t *device, const void *data, u16 length)
{
    egc_device_priv_t *priv = get_priv(device);
    if (priv->intr_events_enabled) {
        priv->driver->intr_event(device, data, length);
    }
}

bool _egc_can_submit_transfer(egc_usb_transfer_t *t)
{
    egc_input_device_t *device = t->device;
    egc_device_priv_t *priv = get_priv(device);

    /* We only throttle interrupt transfers */
    if (t->transfer_type != EGC_USB_TRANSFER_INTERRUPT)
        return true;

    bool can_submit = true;
    if (t->endpoint == priv->endpoint_in) {
        can_submit = priv->wait_time_in == 0;
        if (can_submit)
            priv->wait_time_in = priv->interval_in;
    } else if (t->endpoint == priv->endpoint_out) {
        can_submit = priv->wait_time_out == 0;
        if (can_submit)
            priv->wait_time_out = priv->interval_out;
    }

    return can_submit;
}

int egc_device_driver_issue_ctrl_transfer_async(egc_input_device_t *device, u8 requesttype,
                                                u8 request, u16 value, u16 index, void *data,
                                                u16 length, egc_transfer_cb callback)
{
    if (device->connection == EGC_CONNECTION_USB) {
        return _egc_platform_backend.usb.ctrl_transfer_async(device, requesttype, request, value,
                                                             index, data, length, callback);
    } else if (device->connection == EGC_CONNECTION_BT) {
        _egc_bt_ctrl_transfer(device, requesttype, request, value, index, data, length, callback);
    }
    return 0;
}

int egc_device_driver_issue_intr_transfer_async(egc_input_device_t *device, u8 endpoint, void *data,
                                                u16 length, egc_transfer_cb callback)
{
    if (device->connection == EGC_CONNECTION_USB) {
        return _egc_platform_backend.usb.intr_transfer_async(device, endpoint, data, length,
                                                             callback);
    } else if (device->connection == EGC_CONNECTION_BT) {
        /* Only perform the operation if this is an output transfer;
         * inputs are received over the HID interrupt L2CAP channel. */
        if (endpoint & EGC_USB_ENDPOINT_IN)
            return 0;
        return _egc_bt_intr_transfer(device, data, length);
    }
    return 0;
}

static bool timer_cb_wrapper(egc_input_device_t *device)
{
    egc_device_priv_t *priv = get_priv(device);
    bool keep = (device->connection != EGC_CONNECTION_DISCONNECTED && priv->driver->timer)
                    ? priv->driver->timer(device)
                    : false;
    return keep;
}

int egc_device_driver_set_timer(egc_input_device_t *device, int time_us, int repeat_time_us)
{
    return _egc_platform_backend.set_timer(device, time_us, repeat_time_us, timer_cb_wrapper);
}

int egc_device_driver_enable_intr_events(egc_input_device_t *device, bool enabled)
{
    egc_device_priv_t *priv = get_priv(device);
    if (enabled == priv->intr_events_enabled)
        return 0;

    EGC_DEBUG("enabled = %d", enabled);
    priv->intr_events_enabled = enabled;
    if (enabled) {
        read_interrupts(device);
    }
    return 0;
}

void egc_device_driver_report_input_full(egc_input_device_t *device, const egc_input_state_t *state,
                                         const void *raw_report, u16 raw_report_size)
{
    memcpy(&device->state, state, sizeof(device->state));
    if (s_device_input_cb) {
        /* Using a static variable here is fine, because EGC is meant to be
         * used from one thread only, and the raw report data is only valid
         * while the callback is called */
        egc_input_cb_data_t input_cb_data;
        input_cb_data.device = device;
        input_cb_data.raw_report = raw_report;
        input_cb_data.raw_report_size = raw_report_size;
        s_input_cb_data = &input_cb_data;
        s_device_input_cb(device, _egc_callbacks_userdata);
        s_input_cb_data = NULL;
    }
}

u32 egc_device_driver_map_buttons(u32 buttons, int count, const egc_gamepad_button_e *map)
{
    u32 ret = 0;
    for (int i = 0; i < count; i++) {
        egc_gamepad_button_e button_index = map[i];
        if (button_index < EGC_GAMEPAD_BUTTON_COUNT && buttons & (1 << i)) {
            ret |= 1 << button_index;
        }
    }
    return ret;
}

u32 egc_device_driver_extract_bits(const u8 *data, int offset, int n)
{
    int i = 0;
    int bit_nr = 0;
    int bit_shift = offset;
    int bits_to_copy = 8 - bit_shift;
    u32 value = 0;
    u32 mask = (1 << n) - 1;

    while (n > 0) {
        value |= ((u32)data[i] >> bit_shift) << bit_nr;
        n -= bits_to_copy;
        bit_nr += bits_to_copy;
        bits_to_copy = 8;
        bit_shift = 0;
        i++;
    }

    return value & mask;
}

static inline u32 parse_dpad(u8 dpad)
{
    switch (dpad) {
    case 0:
        return 1 << EGC_GAMEPAD_BUTTON_DPAD_UP;
    case 1:
        return (1 << EGC_GAMEPAD_BUTTON_DPAD_UP) | (1 << EGC_GAMEPAD_BUTTON_DPAD_RIGHT);
    case 2:
        return 1 << EGC_GAMEPAD_BUTTON_DPAD_RIGHT;
    case 3:
        return (1 << EGC_GAMEPAD_BUTTON_DPAD_RIGHT) | (1 << EGC_GAMEPAD_BUTTON_DPAD_DOWN);
    case 4:
        return 1 << EGC_GAMEPAD_BUTTON_DPAD_DOWN;
    case 5:
        return (1 << EGC_GAMEPAD_BUTTON_DPAD_DOWN) | (1 << EGC_GAMEPAD_BUTTON_DPAD_LEFT);
    case 6:
        return 1 << EGC_GAMEPAD_BUTTON_DPAD_LEFT;
    case 7:
        return (1 << EGC_GAMEPAD_BUTTON_DPAD_LEFT) | (1 << EGC_GAMEPAD_BUTTON_DPAD_UP);
    default:
        return 0;
    }
}

u16 egc_device_driver_parse_report(const void *raw_report, const u8 *elements,
                                   struct egc_input_state_t *state)
{
    const u8 *data = raw_report;
    int offset = 0;
    u8 type;
    do {
        type = *(elements++);
        if (type == EGC_INPUT_REPORT_TYPE_SKIP) {
            int skip_bits = *(elements++);
            offset += skip_bits;
        } else if (type == EGC_INPUT_REPORT_TYPE_BUTTON4 ||
                   type == EGC_INPUT_REPORT_TYPE_BUTTON4_INVERTED) {
            /* This type is always aligned to a nibble, so we never
             * increment the data pointer within this loop */
            for (int i = 0; i < 4; i++) {
                egc_gamepad_button_e code = *(elements++);
                if (code == EGC_GAMEPAD_BUTTON_INVALID)
                    continue;

                u8 b = data[offset / 8];
                if (type == EGC_INPUT_REPORT_TYPE_BUTTON4_INVERTED) {
                    b = ~b;
                }
                int bit_offset = offset % 8;
                bool down = (b & (1 << (7 - (bit_offset + i)))) != 0;
                if (code == EGC_GAMEPAD_BUTTON_LEFT_TRIGGER) {
                    egc_device_driver_set_axis(state, EGC_GAMEPAD_AXIS_LEFT_TRIGGER,
                                               down * INT16_MAX);
                } else if (code == EGC_GAMEPAD_BUTTON_RIGHT_TRIGGER) {
                    egc_device_driver_set_axis(state, EGC_GAMEPAD_AXIS_RIGHT_TRIGGER,
                                               down * INT16_MAX);
                } else if (down) {
                    egc_device_driver_set_button(state, code);
                }
            }
            offset += 4;
        } else if (type == EGC_INPUT_REPORT_TYPE_DPAD) {
            u8 b = data[offset / 8];
            if (offset % 8 == 0) {
                b >>= 4;
            } else {
                b &= 0xf;
            }
            egc_device_driver_set_buttons(state, parse_dpad(b));
            offset += 4;
        } else if (type >= EGC_INPUT_REPORT_TYPE_AXIS_FIRST &&
                   type <= EGC_INPUT_REPORT_TYPE_AXIS_LAST) {
#define EGC_TRIGGER_VALUE 2048
            s16 value = 0;
            EgcInputReportElementType axis_type = type & ~EGC_INPUT_REPORT_TYPE_AXIS_INVERTED;
            if (axis_type == EGC_INPUT_REPORT_TYPE_AXIS_S8) {
                u8 b = data[offset / 8];
                value = (b << 8) | (b << 1) | ((b >> 6) & 0x1);
                offset += 8;
            } else if (axis_type == EGC_INPUT_REPORT_TYPE_AXIS_U8) {
                value = egc_u8_to_s16(data[offset / 8]);
                offset += 8;
            } else if (axis_type == EGC_INPUT_REPORT_TYPE_AXIS_U8_MONO) {
                u8 b = data[offset / 8];
                value = (b << 7) | (b >> 1);
                offset += 8;
            } else if (axis_type == EGC_INPUT_REPORT_TYPE_AXIS_S16LE) {
                value = (s16)((data[offset / 8 + 1] << 8) | data[offset / 8]);
                offset += 16;
            } else {
                // TODO
            }
            egc_gamepad_axis_e axis = *(elements++);
            if (type & EGC_INPUT_REPORT_TYPE_AXIS_INVERTED) {
                value = -value - 1;
            }

            if (axis == EGC_GAMEPAD_AXIS_DPADX) {
                if (value < -EGC_TRIGGER_VALUE) {
                    egc_device_driver_set_button(state, EGC_GAMEPAD_BUTTON_DPAD_LEFT);
                } else if (value > EGC_TRIGGER_VALUE) {
                    egc_device_driver_set_button(state, EGC_GAMEPAD_BUTTON_DPAD_RIGHT);
                }
            } else if (axis == EGC_GAMEPAD_AXIS_DPADY) {
                if (value < -EGC_TRIGGER_VALUE) {
                    egc_device_driver_set_button(state, EGC_GAMEPAD_BUTTON_DPAD_UP);
                } else if (value > EGC_TRIGGER_VALUE) {
                    egc_device_driver_set_button(state, EGC_GAMEPAD_BUTTON_DPAD_DOWN);
                }
            } else {
                egc_device_driver_set_axis(state, axis, value);
            }
#undef EGC_TRIGGER_VALUE
        }
    } while (type != EGC_INPUT_REPORT_TYPE_END);
    return (offset + 7) / 8;
}

void egc_device_driver_fill_desc(egc_device_description_t *desc, const u8 *elements)
{
    u8 type;
    do {
        type = *(elements++);
        if (type == EGC_INPUT_REPORT_TYPE_SKIP) {
            elements++;
        } else if (type == EGC_INPUT_REPORT_TYPE_BUTTON4) {
            for (int i = 0; i < 4; i++) {
                egc_gamepad_button_e code = *(elements++);
                if (code == EGC_GAMEPAD_BUTTON_INVALID)
                    continue;

                if (code == EGC_GAMEPAD_BUTTON_LEFT_TRIGGER) {
                    desc->available_axes |= BIT(EGC_GAMEPAD_AXIS_LEFT_TRIGGER);
                } else if (code == EGC_GAMEPAD_BUTTON_RIGHT_TRIGGER) {
                    desc->available_axes |= BIT(EGC_GAMEPAD_AXIS_RIGHT_TRIGGER);
                } else {
                    desc->available_buttons |= BIT(code);
                }
            }
        } else if (type == EGC_INPUT_REPORT_TYPE_DPAD) {
            desc->available_buttons |=
                BIT(EGC_GAMEPAD_BUTTON_DPAD_UP) | BIT(EGC_GAMEPAD_BUTTON_DPAD_RIGHT) |
                BIT(EGC_GAMEPAD_BUTTON_DPAD_DOWN) | BIT(EGC_GAMEPAD_BUTTON_DPAD_LEFT);
        } else if (type >= EGC_INPUT_REPORT_TYPE_AXIS_FIRST &&
                   type <= EGC_INPUT_REPORT_TYPE_AXIS_LAST) {
            egc_gamepad_axis_e axis = *(elements++);
            if (axis == EGC_GAMEPAD_AXIS_DPADX) {
                desc->available_buttons |=
                    BIT(EGC_GAMEPAD_BUTTON_DPAD_RIGHT) | BIT(EGC_GAMEPAD_BUTTON_DPAD_LEFT);
            } else if (axis == EGC_GAMEPAD_AXIS_DPADY) {
                desc->available_buttons |=
                    BIT(EGC_GAMEPAD_BUTTON_DPAD_UP) | BIT(EGC_GAMEPAD_BUTTON_DPAD_DOWN);
            } else {
                desc->available_axes |= BIT(axis);
            }
        }
    } while (type != EGC_INPUT_REPORT_TYPE_END);
}

int egc_input_device_resume(egc_input_device_t *device)
{
    EGC_DEBUG("");
    return set_suspended(device, false);
}

int egc_input_device_suspend(egc_input_device_t *device)
{
    EGC_DEBUG("");
    return set_suspended(device, true);
}

int egc_input_device_set_leds(egc_input_device_t *device, u32 led_state)
{
    egc_device_priv_t *priv = get_priv(device);

    EGC_DEBUG("");

    if (priv->driver->set_leds)
        return priv->driver->set_leds(device, led_state);

    return 0;
}

int egc_input_device_set_rumble(egc_input_device_t *device, u16 low_frequency, u16 high_frequency)
{
    egc_device_priv_t *priv = get_priv(device);

    EGC_DEBUG("");

    if (priv->driver->set_rumble)
        return priv->driver->set_rumble(device, low_frequency, high_frequency);

    return 0;
}

static int on_device_added(egc_input_device_t *device)
{
    egc_device_priv_t *priv = get_priv(device);
    if (!priv->driver) {
        const egc_device_driver_t *driver;

        /* Find if we have a driver for that VID/PID */
        EGC_DEBUG("Name %s", device->desc->name);
        driver = get_usb_device_driver_for(device->desc);
        if (!driver)
            return -1;

        /* We have ownership, populate the device info */
        priv->driver = driver;
        priv->intr_events_enabled = true;
        if (driver->init) {
            int rc = driver->init(device);
            if (rc < 0)
                return rc;
        }

        read_interrupts(device);
    }

    /* Inform the client */
    if (s_device_added_cb)
        s_device_added_cb(device, _egc_callbacks_userdata);
    return 0;
}

static int on_device_removed(egc_input_device_t *device)
{
    egc_device_priv_t *priv = get_priv(device);
    int rc = 0;

    /* Inform the client */
    if (s_device_removed_cb)
        s_device_removed_cb(device, _egc_callbacks_userdata);

    if (priv->driver && priv->driver->disconnect)
        rc = priv->driver->disconnect(device);

    return rc;
}

static void on_device_input(egc_input_device_t *device, void *data, u16 length)
{
    egc_device_priv_t *priv = get_priv(device);
    if (priv->driver->intr_event) {
        priv->driver->intr_event(device, data, length);
    }
}

/* TODO: change the signature, not all events have a device as parameter */
static int event_handler(egc_input_device_t *device, egc_event_e event, ...)
{
    va_list args;
    va_start(args, event);
    int rc = -1;

    if (event == EGC_EVENT_DEVICE_INPUT) {
        void *buffer = va_arg(args, void *);
        u16 length = va_arg(args, int);
        on_device_input(device, buffer, length);
        rc = 0;
    } else if (event == EGC_EVENT_DEVICE_ADDED) {
        rc = on_device_added(device);
    } else if (event == EGC_EVENT_DEVICE_REMOVED) {
        rc = on_device_removed(device);
    } else if (event == EGC_EVENT_MESSAGE_RECEIVED) {
        egc_message_t message = va_arg(args, intptr_t);
        rc = _egc_message_deliver(message);
    }
    va_end(args);
    return rc;
}

int egc_initialize(egc_input_device_cb added_cb, egc_input_device_cb removed_cb, void *userdata)
{
    s_device_added_cb = added_cb;
    s_device_removed_cb = removed_cb;
    _egc_callbacks_userdata = userdata;
    int rc = _egc_platform_backend.init(event_handler);
    if (rc < 0)
        return rc;

#if WITH_BLUETOOTH
    rc = _egc_bt_initialize();
    if (rc < 0) {
        EGC_WARN("Bluetooth initialization failed (%d), continuing without BT support", rc);
        rc = 0;
    }
#endif

    return rc;
}

void egc_register_input_handler(egc_input_device_cb callback)
{
    s_device_input_cb = callback;
}

void egc_input_device_get_raw_report(egc_input_device_t *input_device, const void **report,
                                     u16 *size)
{
    if (!s_input_cb_data || s_input_cb_data->device != input_device) {
        *report = NULL;
        *size = 0;
    } else {
        *report = s_input_cb_data->raw_report;
        *size = s_input_cb_data->raw_report_size;
    }
}

int egc_input_device_enable_accelerometer(egc_input_device_t *device, int index, bool enabled)
{
    egc_device_priv_t *priv = get_priv(device);
    if (index >= device->desc->num_accelerometers) {
        return -EINVAL;
    }
    return priv->driver->enable_accelerometer
               ? priv->driver->enable_accelerometer(device, index, enabled)
               : -1;
}

int egc_input_device_enable_gyroscope(egc_input_device_t *device, int index, bool enabled)
{
    egc_device_priv_t *priv = get_priv(device);
    if (index >= device->desc->num_gyroscopes) {
        return -EINVAL;
    }
    return priv->driver->enable_gyroscope ? priv->driver->enable_gyroscope(device, index, enabled)
                                          : -1;
}

int egc_input_device_enable_touch_point(egc_input_device_t *device, int index, bool enabled)
{
    egc_device_priv_t *priv = get_priv(device);
    if (index >= device->desc->num_touch_points) {
        return -EINVAL;
    }
    return priv->driver->enable_touch_points
               ? priv->driver->enable_touch_points(device, index, enabled)
               : -1;
}

void egc_input_device_enable_accelerometer_default(bool enabled)
{
    _egc_enable_accelerometer_default = enabled;
}

void egc_input_device_enable_gyroscope_default(bool enabled)
{
    _egc_enable_gyroscope_default = enabled;
}

void egc_input_device_enable_touch_point_default(bool enabled)
{
    _egc_enable_touch_point_default = enabled;
}

int egc_handle_events()
{
    return _egc_platform_backend.wait_events(0);
}

int egc_wait_events(u32 timeout_us)
{
    return _egc_platform_backend.wait_events(timeout_us);
}
