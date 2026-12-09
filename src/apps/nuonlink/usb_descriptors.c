// usb_descriptors.c - USB descriptors for the Nuon Link Adapter: three CDC ports

#include "tusb.h"
#include "pico/unique_id.h"
#include <string.h>
#include <stdio.h>

static const tusb_desc_device_t desc_device = {
    .bLength            = sizeof(tusb_desc_device_t),
    .bDescriptorType    = TUSB_DESC_DEVICE,
    .bcdUSB             = 0x0200,
    .bDeviceClass       = TUSB_CLASS_MISC,
    .bDeviceSubClass    = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol    = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor           = 0x2E8A,   // Raspberry Pi
    .idProduct          = 0x10C9,   // Nuon Link Adapter
    .bcdDevice          = 0x0100,
    .iManufacturer      = 1,
    .iProduct           = 2,
    .iSerialNumber      = 3,
    .bNumConfigurations = 1,
};

const uint8_t* tud_descriptor_device_cb(void)
{
    return (const uint8_t*)&desc_device;
}

#define CONFIG_TOTAL_LEN  (TUD_CONFIG_DESC_LEN + 3 * TUD_CDC_DESC_LEN)

static const uint8_t desc_configuration[] = {
    TUD_CONFIG_DESCRIPTOR(1, 6, 0, CONFIG_TOTAL_LEN, 0, 100),
    TUD_CDC_DESCRIPTOR(0, 4, 0x81, 8, 0x02, 0x82, 64),
    TUD_CDC_DESCRIPTOR(2, 5, 0x83, 8, 0x04, 0x84, 64),
    TUD_CDC_DESCRIPTOR(4, 6, 0x85, 8, 0x06, 0x86, 64),
};

const uint8_t* tud_descriptor_configuration_cb(uint8_t index)
{
    (void)index;
    return desc_configuration;
}

static char serial_str[17];

static const char* string_desc[] = {
    [0] = "\x09\x04",
    [1] = "Joypad",
    [2] = "Nuon Link Adapter",
    [3] = serial_str,
    [4] = "Nuon tty0",
    [5] = "Nuon bus log",
    [6] = "Nuon debug link",
};

static uint16_t _desc_str[32 + 1];

const uint16_t* tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
    (void)langid;
    uint8_t chr_count;

    if (index == 0) {
        memcpy(&_desc_str[1], string_desc[0], 2);
        chr_count = 1;
    } else {
        if (index == 3 && serial_str[0] == 0) {
            pico_unique_board_id_t board_id;
            pico_get_unique_board_id(&board_id);
            for (int i = 0; i < 8; i++)
                sprintf(&serial_str[i * 2], "%02X", board_id.id[i]);
        }
        if (index >= sizeof(string_desc) / sizeof(string_desc[0])) return NULL;
        const char* str = string_desc[index];
        if (!str) return NULL;
        chr_count = (uint8_t)strlen(str);
        if (chr_count > 31) chr_count = 31;
        for (uint8_t i = 0; i < chr_count; i++)
            _desc_str[1 + i] = str[i];
    }

    _desc_str[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2 * chr_count + 2));
    return _desc_str;
}
