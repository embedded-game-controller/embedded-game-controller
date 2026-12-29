#include "egc.h"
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

void egc_register_all_drivers()
{
    for (int i = 0; i < ARRAY_SIZE(s_all_drivers); i++) {
        egc_register_driver(s_all_drivers[i]);
    }
}
