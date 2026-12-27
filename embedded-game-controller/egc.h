#ifndef EGC_H
#define EGC_H

#ifdef __cplusplus
extern "C" {
#endif

#include <assert.h>
#include <stdarg.h>
#include <string.h>

#include "egc_types.h"

/* Deprecated constants: the number of accelerometer, touch points, etc. is now
 * determined by the available place in the egc_input_state_t structure. */
#define EGC_MAX_ACCELEROMETERS 2
#define EGC_MAX_TOUCH_POINTS   2

typedef struct egc_input_device_t egc_input_device_t;
typedef struct egc_device_driver_t egc_device_driver_t;

/* Let's reserve the higher values for special functions */
#define EGC_RUMBLE_MAX 0x7fffffff
#define EGC_RUMBLE_OFF 0

typedef enum ATTRIBUTE_PACKED {
    EGC_DEVICE_TYPE_GAMEPAD,
    EGC_DEVICE_TYPE_GUITAR,
    EGC_DEVICE_TYPE_DRUMS,
    EGC_DEVICE_TYPE_BALANCE_BOARD,
} egc_device_type_e;
static_assert(sizeof(egc_device_type_e) == 1);

/* Any similarity with SDL3's SDL_GamepadButton is completely *not* accidental. */
typedef enum ATTRIBUTE_PACKED {
    EGC_GAMEPAD_BUTTON_SOUTH, /**< Bottom face button (e.g. Xbox A button) */
    EGC_GAMEPAD_BUTTON_EAST,  /**< Right face button (e.g. Xbox B button) */
    EGC_GAMEPAD_BUTTON_WEST,  /**< Left face button (e.g. Xbox X button) */
    EGC_GAMEPAD_BUTTON_NORTH, /**< Top face button (e.g. Xbox Y button) */
    EGC_GAMEPAD_BUTTON_BACK,
    EGC_GAMEPAD_BUTTON_GUIDE,
    EGC_GAMEPAD_BUTTON_START,
    EGC_GAMEPAD_BUTTON_LEFT_STICK,
    EGC_GAMEPAD_BUTTON_RIGHT_STICK,
    EGC_GAMEPAD_BUTTON_LEFT_SHOULDER,
    EGC_GAMEPAD_BUTTON_RIGHT_SHOULDER,
    EGC_GAMEPAD_BUTTON_DPAD_UP,
    EGC_GAMEPAD_BUTTON_DPAD_DOWN,
    EGC_GAMEPAD_BUTTON_DPAD_LEFT,
    EGC_GAMEPAD_BUTTON_DPAD_RIGHT,
    EGC_GAMEPAD_BUTTON_MISC1,         /**< Additional button (e.g. Xbox Series X share button, PS5
                                         microphone button, Nintendo Switch Pro capture button, Amazon Luna
                                         microphone button, Google Stadia capture button) */
    EGC_GAMEPAD_BUTTON_RIGHT_PADDLE1, /**< Upper or primary paddle, under your right hand (e.g. Xbox
                                         Elite paddle P1) */
    EGC_GAMEPAD_BUTTON_LEFT_PADDLE1,  /**< Upper or primary paddle, under your left hand (e.g. Xbox
                                         Elite paddle P3) */
    EGC_GAMEPAD_BUTTON_RIGHT_PADDLE2, /**< Lower or secondary paddle, under your right hand (e.g.
                                         Xbox Elite paddle P2) */
    EGC_GAMEPAD_BUTTON_LEFT_PADDLE2, /**< Lower or secondary paddle, under your left hand (e.g. Xbox
                                        Elite paddle P4) */
    EGC_GAMEPAD_BUTTON_TOUCHPAD,     /**< PS4/PS5 touchpad button */
    EGC_GAMEPAD_BUTTON_MISC2,        /**< Additional button */
    EGC_GAMEPAD_BUTTON_MISC3,        /**< Additional button */
    EGC_GAMEPAD_BUTTON_MISC4,        /**< Additional button */
    EGC_GAMEPAD_BUTTON_MISC5,        /**< Additional button */
    EGC_GAMEPAD_BUTTON_MISC6,        /**< Additional button */
    EGC_GAMEPAD_BUTTON_COUNT,
    EGC_GAMEPAD_BUTTON_INVALID = 0xff
} egc_gamepad_button_e;
/* Each enum value corresponds to a bit in a 32 bit-wide field */
static_assert(EGC_GAMEPAD_BUTTON_COUNT <= 32);
static_assert(sizeof(egc_gamepad_button_e) == 1);

typedef enum ATTRIBUTE_PACKED {
    EGC_GAMEPAD_AXIS_LEFTX,
    EGC_GAMEPAD_AXIS_LEFTY, /* Y down is positive */
    EGC_GAMEPAD_AXIS_RIGHTX,
    EGC_GAMEPAD_AXIS_RIGHTY,       /* Y down is positive */
    EGC_GAMEPAD_AXIS_LEFT_TRIGGER, /* 0 (not pressed) - INT_MAX */
    EGC_GAMEPAD_AXIS_RIGHT_TRIGGER,
    EGC_GAMEPAD_AXIS_COUNT
} egc_gamepad_axis_e;
static_assert(sizeof(egc_gamepad_axis_e) == 1);

/* Axis names for balance board */
typedef enum ATTRIBUTE_PACKED {
    EGC_BOARD_AXIS_TOP_LEFT,
    EGC_BOARD_AXIS_TOP_RIGHT,
    EGC_BOARD_AXIS_BOTTOM_RIGHT,
    EGC_BOARD_AXIS_BOTTOM_LEFT,
    EGC_BOARD_AXIS_COUNT
} egc_board_axis_e;
static_assert(sizeof(egc_board_axis_e) == 1);

typedef enum ATTRIBUTE_PACKED {
    EGC_GUITAR_BUTTON_FRET0,
    EGC_GUITAR_BUTTON_FRET1,
    EGC_GUITAR_BUTTON_FRET2,
    EGC_GUITAR_BUTTON_FRET3,
    EGC_GUITAR_BUTTON_FRET4,
    EGC_GUITAR_BUTTON_FRET5,
    EGC_GUITAR_BUTTON_FRET6,
    EGC_GUITAR_BUTTON_FRET7,
    EGC_GUITAR_BUTTON_FRET8,
    EGC_GUITAR_BUTTON_FRET9,
    EGC_GUITAR_BUTTON_FRET10,
    EGC_GUITAR_BUTTON_FRET11,
    EGC_GUITAR_BUTTON_STRUM_UP,
    EGC_GUITAR_BUTTON_STRUM_DOWN,
    EGC_GUITAR_BUTTON_START,
    EGC_GUITAR_BUTTON_BACK,
    EGC_GUITAR_BUTTON_GUIDE,
    EGC_GUITAR_BUTTON_DPAD_UP,
    EGC_GUITAR_BUTTON_DPAD_DOWN,
    EGC_GUITAR_BUTTON_DPAD_LEFT,
    EGC_GUITAR_BUTTON_DPAD_RIGHT,
    EGC_GUITAR_BUTTON_COUNT,
    EGC_GUITAR_BUTTON_INVALID = 0xff
} egc_guitar_button_e;
/* Each enum value corresponds to a bit in a 32 bit-wide field */
static_assert(EGC_GUITAR_BUTTON_COUNT <= 32);
static_assert(sizeof(egc_guitar_button_e) == 1);

/* Axis names for guitars */
typedef enum ATTRIBUTE_PACKED {
    EGC_GUITAR_AXIS_WHAMMY_BAR,
    EGC_GUITAR_AXIS_EFFECT,
    EGC_GUITAR_AXIS_STICKX,
    EGC_GUITAR_AXIS_STICKY,
    EGC_GUITAR_AXIS_COUNT
} egc_guitar_axis_e;
static_assert(sizeof(egc_guitar_axis_e) == 1);

/* We assign the value of INT16_MAX to a weight of 100 kg (so the theoretical
 * maximum is UINT16_MAX, 200KG) */
#define EGC_BOARD_RES_PER_100KG INT16_MAX

/* Resolution is 4096, therefore the range is +/- 8g */
#define EGC_ACCELEROMETER_RES_PER_G 4096

/*
 * Axes are defined like in SDL (https://wiki.libsdl.org/SDL3/SDL_SensorType):
 * - x: measures left (-) / right (+)
 * - y: gravity: when y is EGC_ACCELEROMETER_RES_PER_G, it means that the
 *   device is at rest
 * - z: measures farther (-) / closer (+)
 */
typedef struct {
    s16 x;
    s16 y;
    s16 z;
} ATTRIBUTE_PACKED egc_accelerometer_t;
static_assert(sizeof(egc_accelerometer_t) == 6);

/* For the gyroscope we reuse the same structure as the accelerometer, and the
 * meaning of the x, y, z members is the angular speed around the omonymous
 * axis, expressed in 1 / EGC_GYROSCOPE_RES of radians per second. That is, a
 * the value of EGC_GYROSCOPE_RES means a rotation of 1 radian per second.
 *
 * The orientation is the same defined in libSDL: the rotation is positive when
 * the device is rotating counter-clockwise from the poing of view of an
 * observer staying on a point on the positive direction of the axis. That is
 * from the point of view of user holding the controller:
 * - x: observer placed on the right of the device
 * - y: observer placed above the device
 * - z: observer is the user
 */
#define EGC_GYROSCOPE_RES 0x100
typedef egc_accelerometer_t egc_gyroscope_t;

/* Range is 0-32767. A negative x means that there is no touch */
#define EGC_GAMEPAD_TOUCH_RES 0x7fff

typedef struct {
    s16 x;
    s16 y;
} ATTRIBUTE_PACKED egc_point_t;
static_assert(sizeof(egc_point_t) == 4);

typedef struct egc_input_state_t {
    /* TODO: maybe add a timestamp or a counter, to let the client know if the
     * data was updated? */
    union {
        u8 bytes[sizeof(u32) /* buttons */
                 + sizeof(s16) * EGC_GAMEPAD_AXIS_COUNT
                 /* This composition is just an example to give an idea of what data
                  * can fit; the actual composition is given by the `num_*` members
                  * of the egc_device_description_t structure */
                 + sizeof(egc_accelerometer_t) * 2 + sizeof(egc_gyroscope_t) +
                 sizeof(egc_point_t) * 2];

        struct {
            u32 buttons;
            s16 axes[EGC_GAMEPAD_AXIS_COUNT] ATTRIBUTE_ALIGN(2);
            egc_accelerometer_t accelerometer[EGC_MAX_ACCELEROMETERS];
            egc_point_t touch_points[EGC_MAX_TOUCH_POINTS];
        } ATTRIBUTE_PACKED gamepad ATTRIBUTE_DEPRECATED;
        /* TODO: add struct for guitar and drums */
    };
} egc_input_state_t;

typedef enum ATTRIBUTE_PACKED {
    EGC_CONNECTION_DISCONNECTED,
    EGC_CONNECTION_USB,
    EGC_CONNECTION_BT,
    EGC_CONNECTION_SERIAL,
} egc_connection_e;
static_assert(sizeof(egc_connection_e) == 1);

typedef struct egc_device_description_t {
    char name[24];
    u16 vendor_id;
    u16 product_id;
    u32 available_buttons; /* bitmask indexed by egc_gamepad_button_e */
    u32 available_axes;    /* bitmask indexed by egc_gamepad_axis_e */
    egc_device_type_e type;
    u8 num_touch_points;
    u8 num_accelerometers;
    u8 num_gyroscopes;
    u8 num_leds;
    bool has_rumble;
} ATTRIBUTE_PACKED egc_device_description_t;

struct egc_input_device_t {
    const egc_device_description_t *desc;
    egc_input_state_t state ATTRIBUTE_ALIGN(4);
    egc_connection_e connection : 4;
    bool suspended : 1;
    bool battery_critical : 1;
    u8 unused : 2;

    u8 battery_level; /* 255 = full */
} ATTRIBUTE_PACKED ATTRIBUTE_ALIGN(8);
static_assert(sizeof(void *) != 4 || sizeof(struct egc_input_device_t) == 48);

/* Note: the BD_ADDR bytes are stored in reversed order inside this structure.
 * Use the EGC_BT_ADDRESS_DATA macro to get the individual bytes in the
 * human-expected order. */
typedef struct egc_bt_address_t {
    u8 bytes[6];
} egc_bt_address_t;
#define EGC_BT_ADDRESS_FMT "%02x:%02x:%02x:%02x:%02x:%02x"
#define EGC_BT_ADDRESS_DATA(b)                                                                     \
    (b)->bytes[5], (b)->bytes[4], (b)->bytes[3], (b)->bytes[2], (b)->bytes[1], (b)->bytes[0]
#define EGC_BT_ADDRESS_DATA_REVERSED(b)                                                            \
    (b)->bytes[0], (b)->bytes[1], (b)->bytes[2], (b)->bytes[3], (b)->bytes[4], (b)->bytes[5]

typedef struct egc_bt_link_key_t {
    u8 bytes[16];
} egc_bt_link_key_t;

typedef struct egc_bt_stored_link_key_t {
    egc_bt_address_t address;
    egc_bt_link_key_t key;
} ATTRIBUTE_PACKED egc_bt_stored_link_key_t;
static_assert(sizeof(egc_bt_stored_link_key_t) == 6 + 16);

static inline int egc_bt_address_cmp(const egc_bt_address_t *a, const egc_bt_address_t *b)
{
    return memcmp(a, b, sizeof(*a));
}

typedef void (*egc_input_device_cb)(egc_input_device_t *device, void *userdata);

int egc_initialize(egc_input_device_cb added_cb, egc_input_device_cb removed_cb, void *userdata);
/**
 * Register a callback to be invoked whener new input is available on a device.
 *
 * It's not necessary to register a callback, since data can be directly read
 * from the egc_input_device_t structure.
 */
void egc_register_input_handler(egc_input_device_cb callback);
int egc_input_device_suspend(egc_input_device_t *device);
int egc_input_device_resume(egc_input_device_t *device);
/* led_state is a bit mask of the active leds */
int egc_input_device_set_leds(egc_input_device_t *device, u32 led_state);
int egc_input_device_set_rumble(egc_input_device_t *device, u16 low_frequency, u16 high_frequency);

typedef enum {
    EGC_READ_BUTTONS = 1 << 0,
    EGC_READ_AXES = 1 << 1,
    EGC_READ_ACCELEROMETERS = 1 << 2,
    EGC_READ_GYROSCOPE = 1 << 3,
    EGC_READ_TOUCH_POINTS = 1 << 4,
} egc_read_data_e;

static inline void egc_input_device_read_data(egc_input_device_t *device, egc_read_data_e mask, ...)
{
    va_list args;
    va_start(args, mask);
    int offset = 0;

    if (mask & EGC_READ_BUTTONS) {
        u32 *dest = va_arg(args, void *);
        *dest = *(u32 *)(device->state.bytes + offset);
    }
    offset += sizeof(u32);

    if (mask & EGC_READ_AXES) {
        void **dest = va_arg(args, void *);
        *dest = device->state.bytes + offset;
    }
    offset += sizeof(s16) * EGC_GAMEPAD_AXIS_COUNT;

    if (mask & EGC_READ_ACCELEROMETERS) {
        void **dest = va_arg(args, void *);
        *dest = device->state.bytes + offset;
    }
    offset += sizeof(egc_accelerometer_t) * device->desc->num_accelerometers;

    if (mask & EGC_READ_GYROSCOPE) {
        void **dest = va_arg(args, void *);
        *dest = device->state.bytes + offset;
    }
    offset += sizeof(egc_gyroscope_t) * device->desc->num_gyroscopes;

    if (mask & EGC_READ_TOUCH_POINTS) {
        void **dest = va_arg(args, void *);
        *dest = device->state.bytes + offset;
    }
    offset += sizeof(egc_point_t) * device->desc->num_touch_points;
}

static inline u32 egc_input_device_read_buttons(egc_input_device_t *device)
{
    u32 buttons;
    egc_input_device_read_data(device, EGC_READ_BUTTONS, &buttons);
    return buttons;
}

static inline s16 egc_input_device_read_axis(egc_input_device_t *device, egc_gamepad_axis_e axis)
{
    s16 *axes;
    egc_input_device_read_data(device, EGC_READ_AXES, &axes);
    return axes[axis];
}

static inline const egc_accelerometer_t *
egc_input_device_read_accelerometer(egc_input_device_t *device, int index)
{
    egc_accelerometer_t *accel;
    egc_input_device_read_data(device, EGC_READ_ACCELEROMETERS, &accel);
    return &accel[index];
}

static inline const egc_gyroscope_t *egc_input_device_read_gyroscope(egc_input_device_t *device,
                                                                     int index)
{
    egc_gyroscope_t *gyro;
    egc_input_device_read_data(device, EGC_READ_GYROSCOPE, &gyro);
    return &gyro[index];
}

static inline egc_point_t egc_input_device_read_touch_point(egc_input_device_t *device, int index)
{
    if (device->desc->num_touch_points == 0) {
        return (egc_point_t){ -1, -1 };
    }

    egc_point_t *points;
    egc_input_device_read_data(device, EGC_READ_TOUCH_POINTS, &points);
    return points[index];
}

static inline bool egc_input_device_is_battery_critical(egc_input_device_t *device)
{
    return device->battery_critical;
}

static inline u8 egc_input_device_get_battery_level(egc_input_device_t *device)
{
    return device->battery_level;
}

/**
 * Get the raw report that was sent to the device driver.
 *
 * This can only be called from within the input handler registered with
 * egc_register_input_handler(). Drivers are not required to provide this
 * information, so the client must be ready to handle the case when the
 * received report is NULL.
 */
void egc_input_device_get_raw_report(egc_input_device_t *input_device, const void **report,
                                     u16 *size);

/* Functions to enable/disable sensor features. The initial status of these
 * features is enabled; use the
 *
 *   egc_input_device_enable_<feature>_default()
 *
 * functions to change the default behaviour.
 */
int egc_input_device_enable_accelerometer(egc_input_device_t *device, int index, bool enabled);
int egc_input_device_enable_gyroscope(egc_input_device_t *device, int index, bool enabled);
int egc_input_device_enable_touch_point(egc_input_device_t *device, int index, bool enabled);

void egc_input_device_enable_accelerometer_default(bool enabled);
void egc_input_device_enable_gyroscope_default(bool enabled);
void egc_input_device_enable_touch_point_default(bool enabled);

/* Fetch events and invoke callbacks. */
int egc_handle_events(void);
/* Fetch events and invoke callbacks. Wait up to \a timeout_us microseconds for new events. */
int egc_wait_events(u32 timeout_us);

/* API for selecting supported drivers; by default, no drivers are enabled! */

extern egc_device_driver_t egc_driver_gamecube;
extern egc_device_driver_t egc_driver_generic_usb;
extern egc_device_driver_t egc_driver_nintendo_switch;
extern egc_device_driver_t egc_driver_sony_ds3;
extern egc_device_driver_t egc_driver_sony_ds4;
extern egc_device_driver_t egc_driver_wiimote;

void egc_register_driver(egc_device_driver_t *driver);
void egc_register_all_drivers(void);

/* Bluetooth API */

int egc_bt_start_scan();
int egc_bt_stop_scan();

int egc_bt_enter_page_mode();
int egc_bt_leave_page_mode();

int egc_bt_device_get_address(egc_input_device_t *device, egc_bt_address_t *address);
/* Bluetooth disconnection reason */
int egc_bt_device_get_disconnection_reason(egc_input_device_t *device);

int egc_bt_get_local_address(egc_bt_address_t *address);

typedef enum {
    EGC_BT_CONNECTION_REPLY_REFUSE = 0,
    EGC_BT_CONNECTION_REPLY_ACCEPT,
    EGC_BT_CONNECTION_REPLY_REQ_AUTH,
} egc_bt_connection_reply_e;

typedef struct {
    /* Note: not all fields might be set */
    u16 service_class;
    u8 device_class_major;
    u8 device_class_minor;
    u16 vendor_id;
    u16 product_id;
} egc_bt_device_info_t;

/**
 * Called when a connection is about to be established.
 */
typedef egc_bt_connection_reply_e (*EgcBtConnectionCb)(const egc_bt_address_t *address,
                                                       const egc_bt_device_info_t *info,
                                                       bool is_incoming, void *userdata);

void egc_bt_set_connection_filter(EgcBtConnectionCb callback);

typedef void (*EgcBtAuthDataRequestedCb)(const egc_bt_address_t *address, void *userdata);
void egc_bt_on_link_key_requested(EgcBtAuthDataRequestedCb callback);
/* NULL for no link key available */
void egc_bt_send_link_key(const egc_bt_address_t *address, const u8 *link_key);

typedef void (*EgcBtLinkKeyReceivedCb)(const egc_bt_address_t *address,
                                       const egc_bt_link_key_t *key, void *userdata);
void egc_bt_on_link_key_received(EgcBtLinkKeyReceivedCb callback);
int egc_bt_store_link_key(const egc_bt_address_t *address, const egc_bt_link_key_t *key);
int egc_bt_delete_link_key(const egc_bt_address_t *address);

void egc_bt_on_pin_requested(EgcBtAuthDataRequestedCb callback);
/* NULL for no PIN code available */
void egc_bt_send_pin(const egc_bt_address_t *address, const u8 *pin, u8 length);

/* This must have at least as many slots as the HCI controller's internal
 * storage, or we risk deleting more stored keys than needed */
void egc_bt_enable_link_keys_storage(egc_bt_stored_link_key_t *storage, u8 max_keys);

#ifdef __cplusplus
}
#endif

#endif
