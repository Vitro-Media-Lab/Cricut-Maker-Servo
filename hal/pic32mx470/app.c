/*
 * USB CDC to the core, on Harmony 3's device stack as CutcutGo configured it
 * (VID 0x04D8, PID 0x000A, one CDC function, 64-byte bulk endpoints).
 *
 * Ported from CutcutGo's src/app.c (MIT licence, Copyright (c) Damien
 * Cauquil; itself based on Microchip's CDC example). What changed:
 *   - a read is always scheduled again as soon as the last one has been
 *     handed to the core, whatever the core is doing, so the host's writes
 *     never stall (CutcutGo stopped reading while GRBL blocked);
 *   - the main loop never waits: APP_Tasks returns at once, every pass;
 *   - when the host opens the port (DTR rises) the core greets it.
 *
 * UNTESTED on hardware.
 */
#include <string.h>
#include "app.h"
#include "hal_pic32.h"
#include "../../core/vc.h"

#define USB_CHUNK 64

static uint8_t CACHE_ALIGN s_rd[USB_CHUNK];
static uint8_t CACHE_ALIGN s_wr[USB_CHUNK];

static USB_DEVICE_HANDLE s_dev = USB_DEVICE_HANDLE_INVALID;
static USB_DEVICE_CDC_TRANSFER_HANDLE s_rh, s_wh;
static USB_CDC_LINE_CODING s_coding = { 115200, 0, 0, 8 };
static USB_CDC_LINE_CODING s_coding_set;

/* set from the USB interrupt (event handlers), read by the main loop */
static volatile bool s_configured;
static volatile bool s_read_busy, s_read_done;
static volatile uint32_t s_read_len;
static volatile bool s_write_busy;
static volatile bool s_dtr, s_dtr_rose;

static USB_DEVICE_CDC_EVENT_RESPONSE cdc_event(USB_DEVICE_CDC_INDEX index, USB_DEVICE_CDC_EVENT event,
                                               void *data, uintptr_t ctx)
{
    (void)index;
    (void)ctx;
    switch (event) {
    case USB_DEVICE_CDC_EVENT_GET_LINE_CODING:
        USB_DEVICE_ControlSend(s_dev, &s_coding, sizeof(USB_CDC_LINE_CODING));
        break;
    case USB_DEVICE_CDC_EVENT_SET_LINE_CODING:
        USB_DEVICE_ControlReceive(s_dev, &s_coding_set, sizeof(USB_CDC_LINE_CODING));
        break;
    case USB_DEVICE_CDC_EVENT_SET_CONTROL_LINE_STATE: {
        USB_CDC_CONTROL_LINE_STATE *st = (USB_CDC_CONTROL_LINE_STATE *)data;
        bool dtr = st->dtr != 0;
        if (dtr && !s_dtr) s_dtr_rose = true;
        s_dtr = dtr;
        USB_DEVICE_ControlStatus(s_dev, USB_DEVICE_CONTROL_STATUS_OK);
        break;
    }
    case USB_DEVICE_CDC_EVENT_SEND_BREAK:
        USB_DEVICE_ControlStatus(s_dev, USB_DEVICE_CONTROL_STATUS_OK);
        break;
    case USB_DEVICE_CDC_EVENT_READ_COMPLETE: {
        USB_DEVICE_CDC_EVENT_DATA_READ_COMPLETE *r = (USB_DEVICE_CDC_EVENT_DATA_READ_COMPLETE *)data;
        s_read_len = (r->status == USB_DEVICE_CDC_RESULT_ERROR) ? 0 : r->length;
        s_read_done = true;
        s_read_busy = false;
        break;
    }
    case USB_DEVICE_CDC_EVENT_CONTROL_TRANSFER_DATA_RECEIVED:
        s_coding = s_coding_set;
        USB_DEVICE_ControlStatus(s_dev, USB_DEVICE_CONTROL_STATUS_OK);
        break;
    case USB_DEVICE_CDC_EVENT_WRITE_COMPLETE:
        s_write_busy = false;
        break;
    default:
        break;
    }
    return USB_DEVICE_CDC_EVENT_RESPONSE_NONE;
}

static void device_event(USB_DEVICE_EVENT event, void *data, uintptr_t ctx)
{
    (void)ctx;
    switch (event) {
    case USB_DEVICE_EVENT_RESET:
    case USB_DEVICE_EVENT_DECONFIGURED:
        s_configured = false;
        break;
    case USB_DEVICE_EVENT_CONFIGURED:
        if (((USB_DEVICE_EVENT_DATA_CONFIGURED *)data)->configurationValue == 1) {
            USB_DEVICE_CDC_EventHandlerSet(USB_DEVICE_CDC_INDEX_0, cdc_event, 0);
            s_configured = true;
        }
        break;
    case USB_DEVICE_EVENT_POWER_DETECTED:
        USB_DEVICE_Attach(s_dev);
        break;
    case USB_DEVICE_EVENT_POWER_REMOVED:
        USB_DEVICE_Detach(s_dev);
        s_configured = false;
        break;
    default:
        break;
    }
}

void APP_Initialize(void)
{
    hal_init();
}

void APP_Tasks(void)
{
    if (s_dev == USB_DEVICE_HANDLE_INVALID) {
        s_dev = USB_DEVICE_Open(USB_DEVICE_INDEX_0, DRV_IO_INTENT_READWRITE);
        if (s_dev != USB_DEVICE_HANDLE_INVALID) USB_DEVICE_EventHandlerSet(s_dev, device_event, 0);
    }

    if (s_configured) {
        /* bytes in: to the core, then read again at once */
        if (s_read_done) {
            uint32_t n = s_read_len;
            s_read_done = false;
            if (n) vc_rx(s_rd, n);
        }
        if (!s_read_busy && !s_read_done) {
            s_read_busy = true;
            s_rh = USB_DEVICE_CDC_TRANSFER_HANDLE_INVALID;
            if (USB_DEVICE_CDC_Read(USB_DEVICE_CDC_INDEX_0, &s_rh, s_rd, USB_CHUNK) != USB_DEVICE_CDC_RESULT_OK)
                s_read_busy = false;
        }
        if (s_dtr_rose) {
            s_dtr_rose = false;
            vc_host_open();
        }
        /* bytes out: up to a packet at a time */
        if (!s_write_busy) {
            /* Taken from the output only once the stack has accepted it: refused, it stays and
               goes on the next pass (taken first, a refusal lost 64 bytes mid-line). */
            size_t n = vc_tx_peek(s_wr, USB_CHUNK);
            if (n) {
                s_write_busy = true;
                s_wh = USB_DEVICE_CDC_TRANSFER_HANDLE_INVALID;
                if (USB_DEVICE_CDC_Write(USB_DEVICE_CDC_INDEX_0, &s_wh, s_wr, n,
                                         USB_DEVICE_CDC_TRANSFER_FLAGS_DATA_COMPLETE) == USB_DEVICE_CDC_RESULT_OK)
                    vc_tx_drop(n);
                else
                    s_write_busy = false;
            }
        }
    } else {
        /* Not connected: transfers were cancelled by the stack; output has nowhere to go. */
        uint8_t sink[USB_CHUNK];
        while (vc_tx_take(sink, sizeof sink)) {}
        s_read_busy = s_read_done = false;
        s_write_busy = false;
        s_dtr = false;
    }

    vc_poll();
}
