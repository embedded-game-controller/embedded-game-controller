#include <assert.h>
#include <errno.h>
#include <revolution/OS.h>
#include <revolution/USB.h>
#include <stdio.h>
#include <string.h>

#ifdef WITH_BLUETOOTH
#include <bt-embedded/backends/rvl_sdk.h>
#include <bt-embedded/buffer.h>
#include <bt-embedded/hci.h>

#include "bluetooth.h"
#endif

#include "platform.h"
#include "utils.h"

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

/* USBv5 USB_HID IOCTL commands */
#define USBV5_IOCTL_GETVERSION      0
#define USBV5_IOCTL_GETDEVICECHANGE 1
#define USBV5_IOCTL_SHUTDOWN        2
#define USBV5_IOCTL_GETDEVPARAMS    3
#define USBV5_IOCTL_ATTACH          4
#define USBV5_IOCTL_RELEASE         5
#define USBV5_IOCTL_ATTACHFINISH    6
#define USBV5_IOCTL_SETALTERNATE    7
#define USBV5_IOCTL_SUSPEND_RESUME  16
#define USBV5_IOCTL_CANCELENDPOINT  17
#define USBV5_IOCTL_CTRLMSG         18
#define USBV5_IOCTL_INTRMSG         19
#define USBV5_IOCTL_ISOMSG          20 /* Not available in USB_HID */
#define USBV5_IOCTL_BULKMSG         21 /* Not available in USB_HID */

/* USBv5 HID message structure */
struct usb_hid_v5_transfer {
    u32 dev_id;
    u32 zero;

    union {
        struct {
            u8 bmRequestType;
            u8 bmRequest;
            u16 wValue;
            u16 wIndex;
        } ctrl;

        struct {
            u32 out;
        } intr;

        u32 data[14];
    };
} ATTRIBUTE_PACKED;
static_assert(sizeof(struct usb_hid_v5_transfer) == 64);

typedef struct {
    u32 dev_id;
    u32 unknown[8];
    egc_usb_devdesc_t dev_desc ATTRIBUTE_ALIGN(4);
    egc_usb_confdesc_t conf_desc ATTRIBUTE_ALIGN(4);
    egc_usb_interfacedesc_t iface_desc ATTRIBUTE_ALIGN(4);
    egc_usb_endpointdesc_t endpoint_in ATTRIBUTE_ALIGN(4);
    egc_usb_endpointdesc_t endpoint_out ATTRIBUTE_ALIGN(4);
} usb_hid_v5_device_info;
static_assert(sizeof(usb_hid_v5_device_info) == 0x60);

typedef struct {
    s32 device_id;
    u16 vid;
    u16 pid;
    /* We don't need these other fields, but they are in the reply of the
     * GetDeviceChange ioctl: */
    u16 number;
    u8 interface_number;
    u8 num_altsettings;
} ATTRIBUTE_PACKED wii_usb_device_entry;
static_assert(sizeof(wii_usb_device_entry) == 12);

typedef struct {
    void *priv;
    /* VID and PID */
    wii_usb_device_entry dev;
    egc_usb_devdesc_t desc;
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
    OSAlarm timer_task;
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

static s32 s_host_fd;
static wii_device_t s_devices[MAX_ACTIVE_DEVICES] ATTRIBUTE_ALIGN(32);
/* This variable must be 0x180 bytes in size, IOS fails otherwise */
static wii_usb_device_entry s_device_entries[USB_MAX_DEVICES] ATTRIBUTE_ALIGN(32);
static_assert(sizeof(s_device_entries) == 0x180);
static wii_transfer_t s_transfers[MAX_ACTIVE_TRANSFERS] ATTRIBUTE_ALIGN(32);
static OSMessageQueue s_worker_queue;
static OSMessage s_worker_queue_slots[10];
static OSMutex s_messages_mutex;
static egc_message_t s_messages[MAX_MESSAGES];
static egc_event_cb s_event_handler;

static void wii_device_free(wii_device_t *device);
static int update_device_list(void);
#define MSG_UPDATE_DEVICES_LIST ((OSMessage)update_device_list)
#define MSG_FROM_TRANSFER(t)    ((OSMessage)t)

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
    OSSendMessage(&s_worker_queue, MSG_FROM_TRANSFER(transfer), OS_MESSAGE_NOBLOCK);
    return IPC_RESULT_OK;
}

static inline void build_ctrl_transfer(u32 dev_id, struct usb_hid_v5_transfer *transfer,
                                       wii_transfer_t *t)
{
    memset(transfer, 0, sizeof(*transfer));
    transfer->dev_id = dev_id;
    transfer->ctrl.bmRequestType = t->t.endpoint;
    transfer->ctrl.bmRequest = t->t.request;
    transfer->ctrl.wValue = t->t.value;
    transfer->ctrl.wIndex = t->t.index;
}

static int usb_hid_v5_ctrl_transfer_async(u32 dev_id, wii_transfer_t *t)
{
    struct usb_hid_v5_transfer transfer ATTRIBUTE_ALIGN(32);
    IPCIOVector vectors[2];
    int out = !(t->t.endpoint & EGC_USB_ENDPOINT_IN);

    build_ctrl_transfer(dev_id, &transfer, t);

    vectors[0].base = &transfer;
    vectors[0].length = sizeof(transfer);
    vectors[1].base = t->t.data;
    vectors[1].length = t->t.length;

    if (t->callback) {
        return IOS_IoctlvAsync(s_host_fd, USBV5_IOCTL_CTRLMSG, 1 + out, 1 - out, vectors,
                               wii_transfer_cb, t);
    } else {
        return IOS_Ioctlv(s_host_fd, USBV5_IOCTL_CTRLMSG, 1 + out, 1 - out, vectors);
    }
}

static inline int usb_hid_v5_intr_transfer_async(wii_transfer_t *t)
{
    struct usb_hid_v5_transfer transfer ATTRIBUTE_ALIGN(32);
    wii_device_t *device = wii_device_from_input_device(t->t.device);
    IPCIOVector vectors[2];

    int out = !(t->t.endpoint & EGC_USB_ENDPOINT_IN);
    memset(&transfer, 0, sizeof(transfer));
    transfer.dev_id = device->usb.dev.device_id;
    transfer.intr.out = out;

    vectors[0].base = &transfer;
    vectors[0].length = sizeof(transfer);
    vectors[1].base = t->t.data;
    vectors[1].length = t->t.length;

    return IOS_IoctlvAsync(s_host_fd, USBV5_IOCTL_INTRMSG, 1 + out, 1 - out, vectors,
                           wii_transfer_cb, t);
}

static int usb_hid_v5_attach(u32 dev_id)
{
    u32 buf[8] ATTRIBUTE_ALIGN(32);

    memset(buf, 0, sizeof(buf));
    buf[0] = dev_id;

    return IOS_Ioctl(s_host_fd, USBV5_IOCTL_ATTACH, buf, sizeof(buf), NULL, 0);
}

static int usb_hid_v5_release(u32 dev_id)
{
    u32 buf[8] ATTRIBUTE_ALIGN(32);

    memset(buf, 0, sizeof(buf));
    buf[0] = dev_id;

    return IOS_Ioctl(s_host_fd, USBV5_IOCTL_RELEASE, buf, sizeof(buf), NULL, 0);
}

static int usb_hid_v5_suspend_resume(int dev_id, int resumed)
{
    u32 buf[8] ATTRIBUTE_ALIGN(32);

    memset(buf, 0, sizeof(buf));
    buf[0] = dev_id;
    buf[2] = resumed;

    return IOS_Ioctl(s_host_fd, USBV5_IOCTL_SUSPEND_RESUME, buf, sizeof(buf), NULL, 0);
}

static int usb_hid_v5_get_descriptors(u32 dev_id, egc_usb_devdesc_t *udd)
{
    u32 inbuf[8] ATTRIBUTE_ALIGN(32);
    usb_hid_v5_device_info info ATTRIBUTE_ALIGN(32);

    /* Setup buffer */
    memset(inbuf, 0, sizeof(inbuf));
    inbuf[0] = dev_id;
    inbuf[2] = 0;

    /* Get device parameters */
    int rc =
        IOS_Ioctl(s_host_fd, USBV5_IOCTL_GETDEVPARAMS, inbuf, sizeof(inbuf), &info, sizeof(info));
    if (udd)
        *udd = info.dev_desc;
    return rc;
}

static int wii_ctrl_transfer(u32 dev_id, u8 requesttype, u8 request, u16 value, u16 index,
                             void *data, u16 length, egc_input_device_t *input_device,
                             egc_transfer_cb callback)
{
    wii_transfer_t *t = get_free_transfer();
    if (!t)
        return -EAGAIN;

    assert(length <= sizeof(t->buffer));
    if (length > 0) {
        memcpy(t->buffer, data, length);
        t->t.length = length;
    } else if (requesttype & EGC_USB_ENDPOINT_IN) {
        t->t.length = sizeof(t->buffer);
    }
    t->t.device = input_device;
    t->t.transfer_type = EGC_USB_TRANSFER_CONTROL;
    t->t.status = EGC_USB_TRANSFER_STATUS_WAITING;
    t->t.endpoint = requesttype;
    t->t.request = request;
    t->t.value = value;
    t->t.index = index;
    t->t.data = t->buffer;
    t->callback = callback;
    int rc = usb_hid_v5_ctrl_transfer_async(dev_id, t);
    if (rc < 0 || !callback) {
        if (rc > 0) {
            /* Synchronous call */
            size_t size = length < rc ? length : rc;
            memcpy(data, t->buffer, size);
        }
        t->t.device = NULL; /* Mark as unused */
        t = NULL;
    }
    return rc;
}

static int wii_ctrl_transfer_async(egc_input_device_t *input_device, u8 requesttype, u8 request,
                                   u16 value, u16 index, void *data, u16 length,
                                   egc_transfer_cb callback)
{
    wii_device_t *device = wii_device_from_input_device(input_device);

    return wii_ctrl_transfer(device->usb.dev.device_id, requesttype, request, value, index, data,
                             length, input_device, callback);
}

static inline int wii_ctrl_transfer_sync(u32 dev_id, u8 requesttype, u8 request, u16 value,
                                         u16 index, void *data, u16 length)
{
    return wii_ctrl_transfer(dev_id, requesttype, request, value, index, data, length, NULL, NULL);
}

static int wii_intr_transfer_async(egc_input_device_t *input_device, u8 endpoint, void *data,
                                   u16 length, egc_transfer_cb callback)
{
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
    t->t.status = EGC_USB_TRANSFER_STATUS_WAITING;
    t->t.endpoint = endpoint;
    t->t.length = length;
    t->t.data = t->buffer;
    t->callback = callback;
    int rc = usb_hid_v5_intr_transfer_async(t);
    if (rc < 0) {
        t->t.device = NULL; /* Mark as unused */
        return -1;
    }
    return 0;
}

static int usb_get_desc(u32 dev_id, u8 value_hi, u8 value_lo, u16 index, void *data, u16 length)
{
    u8 requestType = EGC_USB_CTRLTYPE_DIR_DEVICE2HOST;

    if (value_hi == EGC_USB_DT_HID || value_hi == EGC_USB_DT_REPORT) {
        requestType |= EGC_USB_CTRLTYPE_REC_INTERFACE;
    }

    return wii_ctrl_transfer_sync(dev_id, requestType, EGC_USB_REQ_GETDESCRIPTOR,
                                  (value_hi << 8) | value_lo, index, data, length);
}

static int usb_get_string(u32 dev_id, u8 index, u16 lang_id, void *data, u16 length)
{
    return usb_get_desc(dev_id, EGC_USB_DT_STRING, index, lang_id, data, length);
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
static void timer_cb(struct OSAlarm *timer, struct OSContext *ctx)
{
    OSSendMessage(&s_worker_queue, timer, OS_MESSAGE_NOBLOCK);
}

static int wii_set_timer(egc_input_device_t *input_device, int time_us, int repeat_time_us,
                         egc_device_timer_cb callback)
{
    wii_device_t *device = (wii_device_t *)input_device;

    if (device->timer_task.handler != NULL) {
        OSCancelAlarm(&device->timer_task);
    }

    u64 timeout_ticks = OSMicrosecondsToTicks(time_us);
    if (repeat_time_us > 0) {
        u64 period_ticks = OSMicrosecondsToTicks(repeat_time_us);
        OSSetPeriodicAlarm(&device->timer_task, timeout_ticks, period_ticks, timer_cb);
    } else {
        OSSetAlarm(&device->timer_task, timeout_ticks, timer_cb);
    }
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
    if (device->timer_task.handler != NULL) {
        OSCancelAlarm(&device->timer_task);
    }

    PUB(device)->connection = EGC_CONNECTION_DISCONNECTED;
    memset(&device->desc, 0, sizeof(device->desc));
}

/* This is called from an interrupt: do nothing in here, just send the event to
 * the worker thread */
static int attach_finished_cb(int result, void *userdata)
{
    OSSendMessage(&s_worker_queue, MSG_UPDATE_DEVICES_LIST, OS_MESSAGE_NOBLOCK);
    return IPC_RESULT_OK;
}

/* This is called from an interrupt */
static int change_notify_cb(int result, void *userdata)
{
    if (result < 0) {
        result = 0;
    }

    /* Clear unused entries */
    memset(s_device_entries + result, 0,
           sizeof(s_device_entries[0]) * (ARRAY_SIZE(s_device_entries) - result));
    IOS_IoctlAsync(s_host_fd, USBV5_IOCTL_ATTACHFINISH, NULL, 0, NULL, 0, attach_finished_cb, NULL);
    return IPC_RESULT_OK;
}

static void query_device_list(void)
{
    IOS_IoctlAsync(s_host_fd, USBV5_IOCTL_GETDEVICECHANGE, NULL, 0, s_device_entries,
                   sizeof(s_device_entries), change_notify_cb, NULL);
}

/* This function is called once on initialization, then at every
 * query_device_list reply */
static int update_device_list(void)
{
    wii_device_t *device;
    int ret;

    const wii_usb_device_entry *devlist = s_device_entries;
    int count;
    for (count = 0; count < USB_MAX_DEVICES; count++) {
        if (devlist[count].device_id == 0)
            break;
    }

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

        ret = usb_hid_v5_attach(dev_id);
        if (ret != IPC_RESULT_OK) {
            continue;
        }

        /* We must resume the USB device before interacting with it */
        ret = usb_hid_v5_suspend_resume(dev_id, 1);
        if (ret != IPC_RESULT_OK) {
            usb_hid_v5_release(dev_id);
            continue;
        }

        /* We must read the USB device descriptor before interacting with the device */
        ret = usb_hid_v5_get_descriptors(dev_id, &device->usb.desc);
        if (ret < IPC_RESULT_OK) {
            usb_hid_v5_release(dev_id);
            continue;
        }

        if (device->usb.desc.iProduct != 0) {
            char name[100];
            ret = usb_get_string(dev_id, device->usb.desc.iProduct, 0x0409, name, sizeof(name));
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
    query_device_list();

    return 0;
}

static void process_events_timeout(struct OSAlarm *timer, struct OSContext *ctx)
{
    OSSendMessage(&s_worker_queue, process_events_timeout, OS_MESSAGE_NOBLOCK);
}

static int process_events(u32 timeout_us)
{
    bool done = false;
    int count = 0;

    OSAlarm timer;
    if (timeout_us != 0) {
        u64 timeout_ticks = OSMicrosecondsToTicks(timeout_us);
        OSSetAlarm(&timer, timeout_ticks, process_events_timeout);
    }

    while (!done) {
        OSMessage message;

        if (!OSReceiveMessage(&s_worker_queue, &message, OS_MESSAGE_NOBLOCK)) {
            if (timeout_us != 0) {
                OSReceiveMessage(&s_worker_queue, &message, OS_MESSAGE_BLOCK);
                done = true;
            } else {
                break;
            }
        }

        if (message == MSG_UPDATE_DEVICES_LIST) {
            count++;
            update_device_list();
        } else if (message == process_events_timeout) {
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
        } else if (message >= (OSMessage)&s_messages[0] &&
                   message < (OSMessage)&s_messages[MAX_MESSAGES]) {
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
                if (message == &device->timer_task) {
                    count++;
                    EGC_DEBUG("timer on %p", device);
                    bool keep = device->timer_callback(PUB(device));
                    if (!keep) {
                        OSCancelAlarm(&device->timer_task);
                    }
                    found = true;
                    break;
                }
            }
#if WITH_BLUETOOTH
            if (!found) {
                int rc = bte_backend_rvl_sdk_process_events();
                if (rc > 0)
                    count += rc;
            }
#endif
        }
    }

    if (timeout_us != 0) {
        OSCancelAlarm(&timer);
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

    rc = IOS_Open("/dev/usb/hid", IPC_OPEN_NONE);
    if (rc < 0)
        return -1;

    s_host_fd = rc;

    OSInitMessageQueue(&s_worker_queue, s_worker_queue_slots, ARRAY_SIZE(s_worker_queue_slots));
    OSInitMutex(&s_messages_mutex);

    for (int i = 0; i < ARRAY_SIZE(s_devices); i++)
        PUB(&s_devices[i])->connection = EGC_CONNECTION_DISCONNECTED;

#if WITH_BLUETOOTH
    bte_backend_rvl_sdk_set_queue(&s_worker_queue);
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
        rc = usb_hid_v5_suspend_resume(device->usb.dev.device_id, 0);
    } else {
        rc = usb_hid_v5_suspend_resume(device->usb.dev.device_id, 1);
    }
    return rc == IPC_RESULT_OK ? 0 : -1;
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
    return (u32)OSTicksToMicroseconds(OSGetTime());
}

int egc_message_post(egc_message_t message)
{
    /* We cannot send the message as-is into our mailbox, because if it matches
     * one of our internal message, we would mishandle it.
     * So we wrap it into a pointer, whose location is known by the backend.
     */
    int rc = -EBUSY;
    OSLockMutex(&s_messages_mutex);
    for (int i = 0; i < MAX_MESSAGES; i++) {
        egc_message_t *msg = &s_messages[i];
        if (*msg == 0) {
            /* The slot is empty, let's use it */
            *msg = message;
            if (OSSendMessage(&s_worker_queue, msg, OS_MESSAGE_NOBLOCK)) {
                rc = 0;
            } else {
                *msg = 0;
                rc = -EBUSY;
            }
            break;
        }
    }
    OSUnlockMutex(&s_messages_mutex);
    return rc;
}
