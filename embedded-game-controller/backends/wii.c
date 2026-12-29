#include <assert.h>
#include <errno.h>
#include <ogc/machine/processor.h>
#include <ogc/system.h>
#include <ogc/usb.h>
#include <stdio.h>
#include <string.h>
#include <tuxedo/mailbox.h>
#include <tuxedo/ppc/clock.h>
#include <tuxedo/sync.h>
#include <tuxedo/tick.h>

#ifdef WITH_BLUETOOTH
#include <bt-embedded/backends/wii.h>
#include <bt-embedded/buffer.h>
#include <bt-embedded/hci.h>

#include "bluetooth.h"
#endif

#include "platform.h"
#include "utils.h"

#include "hid_drivers/gamecube.h"

#ifndef MAX_ACTIVE_DEVICES
/* Maximum number of connected controllers.
 * In a Wii, we can have up to 7 bluetooth controllers, 4 Gamecube controllers,
 * plus any controller connected to the USB port. We set 8 as a realistic limit
 * limit. Increase this if needed.
 */
#define MAX_ACTIVE_DEVICES 8
#endif /* MAX_ACTIVE_DEVICES */

/* Constants */
#define USB_MAX_DEVICES      32
#define MAX_ACTIVE_TRANSFERS (USB_MAX_DEVICES + 2)
#define MAX_MESSAGES         8

typedef struct {
    void *priv;
    /* VID and PID */
    usb_device_entry dev;
    s32 fd;
    union {
        /* This is essentially the same structure, but the libogc one has a
         * configuration pointer at the end. */
        egc_usb_devdesc_t desc;
        usb_devdesc ogcdesc;
    };
} egc_usb_device_t;

typedef struct {
    /* This must be the first member, since we use it for casting */
    egc_device_priv_t priv;
    egc_device_description_t desc;

    union {
        egc_usb_device_t usb;
        // TODO: add bluetooth data here
    };
    egc_input_state_t next_input;
    KTickTask timer_task;
    egc_device_timer_cb timer_callback;
} wii_device_t;

#define PUB(d) (&(d)->priv.pub)

typedef struct {
    u8 buffer[128] ATTRIBUTE_ALIGN(32);
    struct egc_usb_transfer_t t;
    egc_transfer_cb callback;
} wii_transfer_t;

/* Maximum number of events in the queue. If the handle_events() function is
 * not called often enough, the queue might fill and events will be lost. */
#define WII_MAX_EVENTS 32

typedef enum {
    WII_EVENT_DEVICE_ADDED,
    WII_EVENT_DEVICE_REMOVED,
} wii_event_e;

static wii_device_t s_devices[MAX_ACTIVE_DEVICES] ATTRIBUTE_ALIGN(32);
static wii_transfer_t s_transfers[MAX_ACTIVE_TRANSFERS] ATTRIBUTE_ALIGN(32);
static KMailbox s_worker_queue;
static uptr s_worker_queue_slots[10];
static KMutex s_messages_mutex;
static egc_message_t s_messages[MAX_MESSAGES];
static egc_event_cb s_event_handler;

static void wii_device_free(wii_device_t *device);
static int update_device_list(void);
#define MSG_UPDATE_DEVICES_LIST ((uptr)update_device_list)
#define MSG_FROM_TRANSFER(t)    ((uptr)t)

#ifdef WITH_DRIVER_GAMECUBE
/* Even if the GameCube driver is enabled in the build, we don't want to
 * process its events unless the client has explicitly requested the GameCube
 * PAD driver. So, create stub weak functions, to be used when the driver has
 * not been registered. */
__attribute__((weak)) int _egc_gc_init(egc_event_cb event_handler)
{
    return 0;
}

__attribute__((weak)) int _egc_gc_process_events(egc_event_cb event_handler)
{
    return 0;
}
#endif /* WITH_DRIVER_GAMECUBE */

static inline wii_device_t *wii_device_from_input_device(egc_input_device_t *input_device)
{
    return (wii_device_t *)input_device;
}

static inline wii_device_t *get_usb_device_for_dev_id(s32 dev_id)
{
    for (int i = 0; i < ARRAY_SIZE(s_devices); i++) {
        if (PUB(&s_devices[i])->connection == EGC_CONNECTION_USB &&
            s_devices[i].usb.dev.device_id == dev_id)
            return &s_devices[i];
    }

    return NULL;
}

static inline wii_device_t *get_free_device_slot(void)
{
    for (int i = 0; i < ARRAY_SIZE(s_devices); i++) {
        wii_device_t *device = &s_devices[i];
        if (PUB(device)->connection == EGC_CONNECTION_DISCONNECTED) {
            memset(device, 0, sizeof(*device));
            PUB(device)->desc = &device->desc;
            return device;
        }
    }

    return NULL;
}

static wii_transfer_t *get_free_transfer(void)
{
    for (int i = 0; i < ARRAY_SIZE(s_transfers); i++) {
        if (!s_transfers[i].t.device)
            return &s_transfers[i];
    }

    return NULL;
}

static inline bool is_usb_device_connected(s32 dev_id)
{
    return get_usb_device_for_dev_id(dev_id) != NULL;
}

/* This is called from an interrupt: do nothing in here, just send the event to
 * the worker thread */
static s32 wii_transfer_cb(s32 result, void *userdata)
{
    wii_transfer_t *transfer = userdata;
    if (result > 0) {
        transfer->t.status = EGC_USB_TRANSFER_STATUS_COMPLETED;
        /* TODO: verify whether this is correct, or figure out how to get the length */
        transfer->t.length = result;
    } else {
        transfer->t.status = EGC_USB_TRANSFER_STATUS_ERROR;
        transfer->t.length = 0;
    }
    KMailboxTrySend(&s_worker_queue, MSG_FROM_TRANSFER(transfer));
    return result;
}

static int wii_ctrl_transfer_async(egc_input_device_t *input_device, u8 requesttype, u8 request,
                                   u16 value, u16 index, void *data, u16 length,
                                   egc_transfer_cb callback)
{
    wii_device_t *device = (wii_device_t *)input_device;
    wii_transfer_t *t = get_free_transfer();
    if (!t)
        return -EAGAIN;

    assert(length <= sizeof(t->buffer));
    if (length > 0) {
        memcpy(t->buffer, data, length);
    } else if (requesttype & EGC_USB_ENDPOINT_IN) {
        length = sizeof(t->buffer);
    }
    t->t.device = input_device;
    t->t.transfer_type = EGC_USB_TRANSFER_CONTROL;
    t->t.endpoint = requesttype;
    t->t.length = length;
    t->t.data = t->buffer;
    t->callback = callback;
    int rc = USB_WriteCtrlMsgAsync(device->usb.fd, requesttype, request, value, index, length,
                                   t->buffer, wii_transfer_cb, t);
    if (rc < 0) {
        t->t.device = NULL; /* Mark as unused */
        t = NULL;
    }
    return rc;
}

static int wii_intr_transfer_async(egc_input_device_t *input_device, u8 endpoint, void *data,
                                   u16 length, egc_transfer_cb callback)
{
    wii_device_t *device = (wii_device_t *)input_device;
    wii_transfer_t *t = get_free_transfer();
    if (!t)
        return -EAGAIN;

    assert(length <= sizeof(t->buffer));
    if (data)
        memcpy(t->buffer, data, length);
    if (endpoint & EGC_USB_ENDPOINT_IN && length == 0) {
        length = sizeof(t->buffer);
    }
    t->t.device = input_device;
    t->t.transfer_type = EGC_USB_TRANSFER_INTERRUPT;
    t->t.endpoint = endpoint;
    t->t.length = length;
    t->t.data = t->buffer;
    t->callback = callback;
    int rc = USB_WriteIntrMsgAsync(device->usb.fd, endpoint, length, t->buffer, wii_transfer_cb, t);
    if (rc < 0) {
        t->t.device = NULL; /* Mark as unused */
        return -1;
    }
    return 0;
}

#if WITH_BLUETOOTH
static egc_input_device_t *wii_bt_device_alloc()
{
    wii_device_t *device = get_free_device_slot();
    return device ? PUB(device) : NULL;
}

static int wii_bt_device_add(egc_input_device_t *input_device)
{
    return s_event_handler(input_device, EGC_EVENT_DEVICE_ADDED);
}

static void wii_bt_device_free(egc_input_device_t *input_device)
{
    wii_device_t *device = wii_device_from_input_device(input_device);

    s_event_handler(PUB(device), EGC_EVENT_DEVICE_REMOVED);
    wii_device_free(device);
}

static bool wii_bt_vendor_event_cb(BteHci *hci, BteBuffer *event_data, void *)
{
    if (event_data->size < 3)
        return false;

    const uint8_t *data = event_data->data + 2;

    /* Known event codes:
     * - 0x08: Short press of the sync button
     * - 0x09: Long press of the sync button
     */
    if (data[0] == 0x08) {
        _egc_bt_run_inquiry();
        return true;
    }

    return false;
}

static void wii_install_vendor_event_handler(BteHci *hci)
{
    bte_hci_on_vendor_event(hci, wii_bt_vendor_event_cb);
}

static void wii_bt_init()
{
    _egc_bt_on_initialized(wii_install_vendor_event_handler);
}
#endif

/* This is called from an interrupt: do nothing in here, just send the event to
 * the worker thread */
static void timer_cb(KTickTask *timer)
{
    KMailboxTrySend(&s_worker_queue, (uptr)timer);
}

static int wii_set_timer(egc_input_device_t *input_device, int time_us, int repeat_time_us,
                         egc_device_timer_cb callback)
{
    wii_device_t *device = (wii_device_t *)input_device;

    if (device->timer_task.fn != NULL) {
        KTickTaskStop(&device->timer_task);
    }

    u64 timeout_ticks = PPCUsToTicks(time_us);
    u64 period_ticks = (repeat_time_us > 0) ? PPCUsToTicks(repeat_time_us) : 0;
    KTickTaskStart(&device->timer_task, timer_cb, timeout_ticks, period_ticks);
    device->timer_callback = callback;
    return 0;
}

static bool report_event(wii_event_e type, wii_device_t *device)
{
    if (type == WII_EVENT_DEVICE_ADDED) {
        int ret = s_event_handler(PUB(device), EGC_EVENT_DEVICE_ADDED);
        if (ret != 0) {
            wii_device_free(device);
        }
    } else if (type == WII_EVENT_DEVICE_REMOVED) {
        s_event_handler(PUB(device), EGC_EVENT_DEVICE_REMOVED);
        /* Mark this device as not valid */
        wii_device_free(device);
    }
    return true;
}

static void wii_device_free(wii_device_t *device)
{
    if (device->usb.fd >= 0) {
        USB_CloseDevice(&device->usb.fd);
    }

    PUB(device)->connection = EGC_CONNECTION_DISCONNECTED;
    memset(&device->desc, 0, sizeof(device->desc));
}

/* This is called from an interrupt: do nothing in here, just send the event to
 * the worker thread */
int change_notify_cb(int result, void *userdata)
{
    KMailboxTrySend(&s_worker_queue, MSG_UPDATE_DEVICES_LIST);
    return result;
}

/* This function is called once on initialization, then at every
 * USB_DeviceChangeNotifyAsync reply */
static int update_device_list(void)
{
    wii_device_t *device;
    int ret;

    usb_device_entry devlist[USB_MAX_DEVICES];
    u8 count = 0;
    USB_GetDeviceList(devlist, USB_MAX_DEVICES, USB_CLASS_HID, &count);
    EGC_DEBUG("Found %d USB device(s)", count);

    /* First look for disconnections */
    for (int i = 0; i < ARRAY_SIZE(s_devices); i++) {
        device = &s_devices[i];
        if (PUB(device)->connection == EGC_CONNECTION_DISCONNECTED)
            continue;

        bool found = false;
        for (int j = 0; j < count; j++) {
            if (PUB(device)->connection == EGC_CONNECTION_USB &&
                device->usb.dev.device_id == devlist[j].device_id) {
                found = true;
                break;
            }
        }

        /* Oops, it got disconnected */
        if (!found) {
            EGC_DEBUG("Device with VID: 0x%04" PRIx16 ", PID: 0x%04" PRIx16 ", dev_id: 0x%" PRIx32
                      " got disconnected",
                      device->usb.dev.vid, device->usb.dev.pid, device->usb.dev.device_id);

            if (!report_event(WII_EVENT_DEVICE_REMOVED, device)) {
                /* We normally mark the device as not valid only after the
                 * client has retrieved the event, but since we couldn't add
                 * the event into the queue, let's mark the device as available
                 * here. */
                wii_device_free(device);
            }
        }
    }

    /* Now look for new connections */
    for (int i = 0; i < count; i++) {
        u16 vid = devlist[i].vid;
        u16 pid = devlist[i].pid;
        s32 dev_id = devlist[i].device_id;
        EGC_DEBUG("[%d] VID: 0x%04" PRIx16 ", PID: 0x%04" PRIx16 ", dev_id: 0x%" PRIx32, i, vid,
                  pid, dev_id);

        /* Check if we already have that device (same dev_id) connected */
        if (is_usb_device_connected(dev_id))
            continue;

        /* Get an empty device slot */
        device = get_free_device_slot();
        if (!device)
            break;

        memcpy(&device->usb.dev, &devlist[i], sizeof(device->usb.dev));
        device->desc.vendor_id = vid;
        device->desc.product_id = pid;

        ret = USB_OpenDevice(dev_id, vid, pid, &device->usb.fd);
        if (ret != USB_OK) {
            continue;
        }

        /* We must read the USB device descriptor before interacting with the device */
        ret = USB_GetDeviceDescription(device->usb.fd, &device->usb.ogcdesc);
        if (ret < USB_OK) {
            USB_CloseDevice(&device->usb.fd);
            continue;
        }

        if (device->usb.ogcdesc.iProduct != 0) {
            char name[100];
            ret = USB_GetAsciiString(device->usb.fd, device->usb.ogcdesc.iProduct, 0x0409,
                                     sizeof(name), name);
            if (ret > 0) {
                strtcpy(device->desc.name, name, sizeof(device->desc.name));
            }
            EGC_DEBUG("USB name %s", name);
        }

        /* We have ownership, populate the device info */
        memset(&device->timer_task, 0, sizeof(device->timer_task));
        device->timer_callback = NULL;
        PUB(device)->connection = EGC_CONNECTION_USB;

        report_event(WII_EVENT_DEVICE_ADDED, device);
    }

    /* Continue watching for device changes */
    USB_DeviceChangeNotifyAsync(USB_CLASS_HID, change_notify_cb, NULL);

    return 0;
}

static void process_events_timeout(KTickTask *)
{
    KMailboxTrySend(&s_worker_queue, (uptr)process_events_timeout);
}

static int process_events(u32 timeout_us)
{
    bool done = false;
    int count = 0;

    KTickTask timer;
    if (timeout_us != 0) {
        u64 timeout_ticks = PPCUsToTicks(timeout_us);
        KTickTaskStart(&timer, process_events_timeout, timeout_ticks, 0);
    }

    while (!done) {
        uptr message;

        if (!KMailboxTryRecv(&s_worker_queue, &message)) {
            if (timeout_us != 0) {
                message = KMailboxRecv(&s_worker_queue);
                done = true;
            } else {
                break;
            }
        }

        if (message == MSG_UPDATE_DEVICES_LIST) {
            count++;
            update_device_list();
        } else if (message == (uptr)process_events_timeout) {
            done = true;
        } else if (message >= MSG_FROM_TRANSFER(&s_transfers[0]) &&
                   message <= MSG_FROM_TRANSFER(&s_transfers[ARRAY_SIZE(s_transfers) - 1])) {
            count++;
            /* It's a transfer reply */
            for (int i = 0; i < ARRAY_SIZE(s_transfers); i++) {
                wii_transfer_t *transfer = &s_transfers[i];
                if (message == MSG_FROM_TRANSFER(transfer)) {
                    wii_device_t *device = wii_device_from_input_device(transfer->t.device);
                    if (device->usb.dev.device_id != 0 && transfer->callback) {
                        transfer->callback(&transfer->t);
                    }
                    /* Mark the transfer as unused */
                    transfer->t.status = EGC_USB_TRANSFER_STATUS_UNSET;
                    transfer->t.device = NULL;
                    break;
                }
            }
        } else if (message >= (uptr)&s_messages[0] && message < (uptr)&s_messages[MAX_MESSAGES]) {
            egc_message_t *m = (egc_message_t *)message;
            egc_message_t client_message = *m;
            /* Free the slot before invoking the callback */
            *m = 0;
            s_event_handler(NULL, EGC_EVENT_MESSAGE_RECEIVED, client_message);
        } else {
            /* Find if this is a timer */
            bool found = false;
            for (int i = 0; i < ARRAY_SIZE(s_devices); i++) {
                wii_device_t *device = &s_devices[i];
                if (PUB(device)->connection == EGC_CONNECTION_DISCONNECTED)
                    continue;
                if (message == (uptr)&device->timer_task) {
                    count++;
                    EGC_DEBUG("timer on %p", device);
                    bool keep = device->timer_callback(PUB(device));
                    if (!keep) {
                        KTickTaskStop(&device->timer_task);
                    }
                    found = true;
                    break;
                }
            }
#if WITH_BLUETOOTH
            if (!found) {
                int rc = bte_backend_wii_process_events();
                if (rc > 0)
                    count += rc;
            }
#endif
        }
    }

    if (timeout_us != 0) {
        KTickTaskStop(&timer);
    }
    return count;
}

static int wii_init(egc_event_cb event_handler)
{
    int rc;

    s_event_handler = event_handler;

#ifdef WITH_DRIVER_GAMECUBE
    rc = _egc_gc_init(event_handler);
    if (rc < 0)
        return -1;
#endif

    rc = USB_Initialize();
    if (rc != USB_OK)
        return -1;

    KMailboxPrepare(&s_worker_queue, s_worker_queue_slots, ARRAY_SIZE(s_worker_queue_slots));

    for (int i = 0; i < ARRAY_SIZE(s_devices); i++)
        PUB(&s_devices[i])->connection = EGC_CONNECTION_DISCONNECTED;

#if WITH_BLUETOOTH
    bte_backend_wii_set_mailbox(&s_worker_queue);
    wii_bt_init();
#endif
    return update_device_list();
}

static const egc_usb_devdesc_t *wii_get_device_descriptor(egc_input_device_t *device)
{
    wii_device_t *dev = wii_device_from_input_device(device);
    return &dev->usb.desc;
}

static int wii_set_suspended(egc_input_device_t *input_device, bool suspended)
{
    wii_device_t *device = wii_device_from_input_device(input_device);
    int rc;
    if (suspended) {
        rc = USB_SuspendDevice(device->usb.fd);
    } else {
        rc = USB_ResumeDevice(device->usb.fd);
    }
    return rc == USB_OK ? 0 : -1;
}

static int wii_wait_events(u32 timeout_us)
{
    int events = 0;
    int rc;

#ifdef WITH_DRIVER_GAMECUBE
    rc = _egc_gc_process_events(s_event_handler);
    if (rc > 0) {
        /* No need to wait */
        timeout_us = 0;
        events += rc;
    }
#endif

    rc = process_events(timeout_us);
    if (rc > 0) {
        events += rc;
    }
    return rc >= 0 ? events : rc;
}

const egc_platform_backend_t _egc_platform_backend = {
    .usb = {
        .get_device_descriptor = wii_get_device_descriptor,
        .set_suspended = wii_set_suspended,
        .ctrl_transfer_async = wii_ctrl_transfer_async,
        .intr_transfer_async = wii_intr_transfer_async,
    },
#if WITH_BLUETOOTH
    .bt = {
        .device_alloc = wii_bt_device_alloc,
        .device_add = wii_bt_device_add,
        .device_free = wii_bt_device_free,
    },
#endif
    .init = wii_init,
    .set_timer = wii_set_timer,
    .wait_events = wii_wait_events,
};

u32 egc_get_clock_us()
{
    return (u32)PPCTicksToUs(PPCGetTickCount());
}

int egc_message_post(egc_message_t message)
{
    /* We cannot send the message as-is into our mailbox, because if it matches
     * one of our internal message, we would mishandle it.
     * So we wrap it into a pointer, whose location is known by the backend.
     */
    int rc = -EBUSY;
    KMutexLock(&s_messages_mutex);
    for (int i = 0; i < MAX_MESSAGES; i++) {
        egc_message_t *msg = &s_messages[i];
        if (*msg == 0) {
            /* The slot is empty, let's use it */
            *msg = message;
            if (KMailboxTrySend(&s_worker_queue, (uptr)msg)) {
                rc = 0;
            } else {
                *msg = 0;
                rc = -EBUSY;
            }
            break;
        }
    }
    KMutexUnlock(&s_messages_mutex);
    return rc;
}
