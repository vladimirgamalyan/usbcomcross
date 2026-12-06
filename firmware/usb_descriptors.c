// Descriptors: a composite device of three CDC interfaces.
//
// Windows binds its stock usbser.sys to each interface of such a device, no
// drivers need to be installed - this is handled by the IAD (Interface Association
// Descriptor), which TUD_CDC_DESCRIPTOR adds by itself, and the device class
// Miscellaneous/Common/IAD in the device descriptor.
//
// The serial number comes from the flash unique ID: without it Windows would
// assign new COM numbers on every USB socket, and the ports would "move"
// when the board is replugged.

#include "pico/unique_id.h"
#include "tusb.h"

//--------------------------------------------------------------------
// Device
//--------------------------------------------------------------------

// VID 0x1209 is the pid.codes VID for open-source projects. PID 0xC0C5 is not
// yet allocated by pid.codes (registration pending). Derived hardware should
// request its own PID from pid.codes.
#define USB_VID     0x1209
#define USB_PID     0xC0C5

static tusb_desc_device_t const desc_device = {
    .bLength            = sizeof(tusb_desc_device_t),
    .bDescriptorType    = TUSB_DESC_DEVICE,
    .bcdUSB             = 0x0200,

    .bDeviceClass       = TUSB_CLASS_MISC,
    .bDeviceSubClass    = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol    = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,

    .idVendor           = USB_VID,
    .idProduct          = USB_PID,
    .bcdDevice          = 0x0100,

    .iManufacturer      = 0x01,
    .iProduct           = 0x02,
    .iSerialNumber      = 0x03,

    .bNumConfigurations = 0x01,
};

uint8_t const *tud_descriptor_device_cb(void)
{
    return (uint8_t const *)&desc_device;
}

//--------------------------------------------------------------------
// Configuration
//--------------------------------------------------------------------

enum {
    ITF_NUM_CDC_A = 0,      // bridge to UART0 - port A
    ITF_NUM_CDC_A_DATA,
    ITF_NUM_CDC_B,          // bridge to UART1 - port B
    ITF_NUM_CDC_B_DATA,
    ITF_NUM_CDC_CTL,        // control and statistics
    ITF_NUM_CDC_CTL_DATA,
    ITF_NUM_TOTAL,
};

#define CONFIG_TOTAL_LEN    (TUD_CONFIG_DESC_LEN + 3 * TUD_CDC_DESC_LEN)

// Notification endpoints are odd IN ones, data is an OUT/IN pair with the same number.
#define EP_CDC_A_NOTIF      0x81
#define EP_CDC_A_OUT        0x02
#define EP_CDC_A_IN         0x82
#define EP_CDC_B_NOTIF      0x83
#define EP_CDC_B_OUT        0x04
#define EP_CDC_B_IN         0x84
#define EP_CDC_CTL_NOTIF    0x85
#define EP_CDC_CTL_OUT      0x06
#define EP_CDC_CTL_IN       0x86

static uint8_t const desc_configuration[] = {
    // Bus powered, 100 mA: the board carries only the RP2040 and one LED.
    TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, CONFIG_TOTAL_LEN,
                          TUSB_DESC_CONFIG_ATT_REMOTE_WAKEUP, 100),

    TUD_CDC_DESCRIPTOR(ITF_NUM_CDC_A,   4, EP_CDC_A_NOTIF,   8, EP_CDC_A_OUT,   EP_CDC_A_IN,   64),
    TUD_CDC_DESCRIPTOR(ITF_NUM_CDC_B,   5, EP_CDC_B_NOTIF,   8, EP_CDC_B_OUT,   EP_CDC_B_IN,   64),
    TUD_CDC_DESCRIPTOR(ITF_NUM_CDC_CTL, 6, EP_CDC_CTL_NOTIF, 8, EP_CDC_CTL_OUT, EP_CDC_CTL_IN, 64),
};

uint8_t const *tud_descriptor_configuration_cb(uint8_t index)
{
    (void)index;
    return desc_configuration;
}

//--------------------------------------------------------------------
// Strings
//--------------------------------------------------------------------

// Interface names are shown in Device Manager next to the COM number -
// otherwise three identical "USB Serial Device" entries cannot be told apart.
static char const *const string_desc_arr[] = {
    [1] = "usbcomcross",
    [2] = "USB COM cross",
    [3] = NULL,                     // the serial number is built on the fly
    [4] = "COM cross port A",
    [5] = "COM cross port B",
    [6] = "COM cross control",
};

static uint16_t _desc_str[32];

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
    (void)langid;

    size_t chr_count = 0;

    if (index == 0) {
        _desc_str[1] = 0x0409;      // English (United States)
        chr_count = 1;
    } else if (index == 3) {
        char id[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];
        pico_get_unique_board_id_string(id, sizeof(id));

        chr_count = strlen(id);
        for (size_t i = 0; i < chr_count; i++) _desc_str[1 + i] = (uint16_t)id[i];
    } else {
        if (index >= TU_ARRAY_SIZE(string_desc_arr)) return NULL;
        if (string_desc_arr[index] == NULL) return NULL;

        char const *str = string_desc_arr[index];

        chr_count = strlen(str);
        if (chr_count > TU_ARRAY_SIZE(_desc_str) - 1) chr_count = TU_ARRAY_SIZE(_desc_str) - 1;

        for (size_t i = 0; i < chr_count; i++) _desc_str[1 + i] = (uint16_t)str[i];
    }

    _desc_str[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2 * chr_count + 2));
    return _desc_str;
}
