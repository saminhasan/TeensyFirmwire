/* USB EHCI Host for Teensy 3.6
 * Copyright 2017 Paul Stoffregen (paul@pjrc.com)
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the
 * "Software"), to deal in the Software without restriction, including
 * without limitation the rights to use, copy, modify, merge, publish,
 * distribute, sublicense, and/or sell copies of the Software, and to
 * permit persons to whom the Software is furnished to do so, subject to
 * the following conditions:
 *
 * The above copyright notice and this permission notice shall be included
 * in all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS
 * OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.
 * IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY
 * CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,
 * TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE
 * SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 */

#ifndef USB_HOST_TEENSY36_
#define USB_HOST_TEENSY36_

#include <stdint.h>
#include <FS.h>

#if !defined(__MK66FX1M0__) && !defined(__IMXRT1052__) && !defined(__IMXRT1062__)
#error "USBHost_t36 only works with Teensy 3.6 or Teensy 4.x.  Please select it in Tools > Boards"
#endif
#include "utility/imxrt_usbhs.h"
#include "utility/msc.h"

// Dear inquisitive reader, USB is a complex protocol defined with
// very specific terminology.  To have any chance of understand this
// source code, you absolutely must have solid knowledge of specific
// USB terms such as host, device, endpoint, pipe, enumeration....
// You really must also have at least a basic knowledge of the
// different USB transfers: control, bulk, interrupt, isochronous.
//
// The USB 2.0 specification explains these in chapter 4 (pages 15
// to 24), and provides more detail in the first part of chapter 5
// (pages 25 to 55).  The USB spec is published for free at
// www.usb.org.  Here is a convenient link to just the main PDF:
//
// https://www.pjrc.com/teensy/beta/usb20.pdf
//
// This is a huge file, but chapter 4 is short and easy to read.
// If you're not familiar with the USB lingo, please do yourself
// a favor by reading at least chapter 4 to get up to speed on the
// meaning of these important USB concepts and terminology.
//
// If you wish to ask questions (which belong on the forum, not
// github issues) or discuss development of this library, you
// ABSOLUTELY MUST know the basic USB terminology from chapter 4.
// Please repect other people's valuable time & effort by making
// your best effort to read chapter 4 before asking USB questions!


// Uncomment this line to see lots of debugging info!
//#define USBHOST_PRINT_DEBUG


// This can let you control where to send the debugging messages
//#define USBHDBGSerial Serial1
#ifndef USBHDBGSerial
#define USBHDBGSerial   Serial
#endif


/************************************************/
/*  Data Types                                  */
/************************************************/

// These 6 types are the key to understanding how this USB Host
// library really works.

// USBHost is a static class controlling the hardware.
// All common USB functionality is implemented here.
class USBHost;

// These 3 structures represent the actual USB entities
// USBHost manipulates.  One Device_t is created for
// each active USB device.  One Pipe_t is create for
// each endpoint.  Transfer_t structures are created
// when any data transfer is added to the EHCI work
// queues, and then returned to the free pool after the
// data transfer completes and the driver has processed
// the results.
typedef struct Device_struct       Device_t;
typedef struct Pipe_struct         Pipe_t;
typedef struct Transfer_struct     Transfer_t;
typedef enum { CLAIM_NO = 0, CLAIM_REPORT, CLAIM_INTERFACE} hidclaim_t;

// All USB device drivers inherit use these classes.
// Drivers build user-visible functionality on top
// of these classes, which receive USB events from
// USBHost.
class USBDriver;
class USBDriverTimer;
class USBHIDInput;




// USBSerial formats - Lets encode format into bits
// Bits: 0-4 - Number of data bits
// Bits: 5-7 - Parity (0=none, 1=odd, 2 = even)
// bits: 8-9 - Stop bits. 0=1, 1=2


#define USBHOST_SERIAL_7E1 0x047
#define USBHOST_SERIAL_7O1 0x027
#define USBHOST_SERIAL_8N1 0x08
#define USBHOST_SERIAL_8N2 0x108
#define USBHOST_SERIAL_8E1 0x048
#define USBHOST_SERIAL_8O1 0x028



/************************************************/
/*  Data Structure Definitions                  */
/************************************************/

// setup_t holds the 8 byte USB SETUP packet data.
// These unions & structs allow convenient access to
// the setup fields.
typedef union {
    struct {
        union {
            struct {
                uint8_t bmRequestType;
                uint8_t bRequest;
            };
            uint16_t wRequestAndType;
        };
        uint16_t wValue;
        uint16_t wIndex;
        uint16_t wLength;
    };
    struct {
        uint32_t word1;
        uint32_t word2;
    };
} setup_t;

typedef struct {
    enum {STRING_BUF_SIZE = 50};
    enum {STR_ID_MAN = 0, STR_ID_PROD, STR_ID_SERIAL, STR_ID_CNT};
    uint8_t iStrings[STR_ID_CNT];   // Index into array for the three indexes
    uint8_t buffer[STRING_BUF_SIZE];
} strbuf_t;

#define DEVICE_STRUCT_STRING_BUF_SIZE 50

// Device_t holds all the information about a USB device
struct Device_struct {
    Pipe_t   *control_pipe;
    Pipe_t   *data_pipes;
    Device_t *next;
    USBDriver *drivers;
    strbuf_t *strbuf;
    uint8_t  speed; // 0=12, 1=1.5, 2=480 Mbit/sec
    uint8_t  address;
    uint8_t  hub_address;
    uint8_t  hub_port;
    uint8_t  enum_state;
    uint8_t  bDeviceClass;
    uint8_t  bDeviceSubClass;
    uint8_t  bDeviceProtocol;
    uint8_t  bmAttributes;
    uint8_t  bMaxPower;
    uint16_t idVendor;
    uint16_t idProduct;
    uint16_t LanguageID;
};

// Pipe_t holes all information about each USB endpoint/pipe
// The first half is an EHCI QH structure for the pipe.
struct Pipe_struct {
    // Queue Head (QH), EHCI page 46-50
    struct {  // must be aligned to 32 byte boundary
        volatile uint32_t horizontal_link;
        volatile uint32_t capabilities[2];
        volatile uint32_t current;
        volatile uint32_t next;
        volatile uint32_t alt_next;
        volatile uint32_t token;
        volatile uint32_t buffer[5];
    } qh;
    Device_t *device;
    uint8_t  type; // 0=control, 1=isochronous, 2=bulk, 3=interrupt
    uint8_t  direction; // 0=out, 1=in (changes for control, others fixed)
    uint8_t  start_mask;
    uint8_t  complete_mask;
    Pipe_t   *next;
    void     (*callback_function)(const Transfer_t *);
    uint16_t periodic_interval;
    uint16_t periodic_offset;
    uint16_t bandwidth_interval;
    uint16_t bandwidth_offset;
    uint16_t bandwidth_shift;
    uint8_t  bandwidth_stime;
    uint8_t  bandwidth_ctime;
    uint32_t unused1;
    uint32_t unused2;
    uint32_t unused3;
    uint32_t unused4;
    uint32_t unused5;
};

// Transfer_t represents a single transaction on the USB bus.
// The first portion is an EHCI qTD structure.  Transfer_t are
// allocated as-needed from a memory pool, loaded with pointers
// to the actual data buffers, linked into a followup list,
// and placed on ECHI Queue Heads.  When the ECHI interrupt
// occurs, the followup lists are used to find the Transfer_t
// in memory.  Callbacks are made, and then the Transfer_t are
// returned to the memory pool.
struct Transfer_struct {
    // Queue Element Transfer Descriptor (qTD), EHCI pg 40-45
    struct {  // must be aligned to 32 byte boundary
        volatile uint32_t next;
        volatile uint32_t alt_next;
        volatile uint32_t token;
        volatile uint32_t buffer[5];
    } qtd;
    // Linked list of queued, not-yet-completed transfers
    Transfer_t *next_followup;
    Transfer_t *prev_followup;
    Pipe_t     *pipe;
    // Data to be used by callback function.  When a group
    // of Transfer_t are created, these fields and the
    // interrupt-on-complete bit in the qTD token are only
    // set in the last Transfer_t of the list.
    void       *buffer;
    uint32_t   length;
    setup_t    setup;
    USBDriver  *driver;
};


/************************************************/
/*  Main USB EHCI Controller                    */
/************************************************/

class USBHost {
public:
    static void begin();
    static void Task();
    static void countFree(uint32_t &devices, uint32_t &pipes, uint32_t &trans, uint32_t &strs);
protected:
    static Pipe_t * new_Pipe(Device_t *dev, uint32_t type, uint32_t endpoint,
                             uint32_t direction, uint32_t maxlen, uint32_t interval = 0);
    static bool queue_Control_Transfer(Device_t *dev, setup_t *setup,
                                       void *buf, USBDriver *driver);
    static bool queue_Data_Transfer(Pipe_t *pipe, void *buffer,
                                    uint32_t len, USBDriver *driver);
    static Device_t * new_Device(uint32_t speed, uint32_t hub_addr, uint32_t hub_port);
    static void disconnect_Device(Device_t *dev);
    static void enumeration(const Transfer_t *transfer);
    static void driver_ready_for_device(USBDriver *driver);
    static volatile bool enumeration_busy;
public: // Maybe others may want/need to contribute memory example HID devices may want to add transfers.
    static void contribute_Devices(Device_t *devices, uint32_t num);
    static void contribute_Pipes(Pipe_t *pipes, uint32_t num);
    static void contribute_Transfers(Transfer_t *transfers, uint32_t num);
    static void contribute_String_Buffers(strbuf_t *strbuf, uint32_t num);
private:
    static void isr();
    static void convertStringDescriptorToASCIIString(uint8_t string_index, Device_t *dev, const Transfer_t *transfer);
    static void claim_drivers(Device_t *dev);
    static uint32_t assign_address(void);
    static bool queue_Transfer(Pipe_t *pipe, Transfer_t *transfer);
    static void init_Device_Pipe_Transfer_memory(void);
    static Device_t * allocate_Device(void);
    static void delete_Pipe(Pipe_t *pipe);
    static void free_Device(Device_t *q);
    static Pipe_t * allocate_Pipe(void);
    static void free_Pipe(Pipe_t *q);
    static Transfer_t * allocate_Transfer(void);
    static void free_Transfer(Transfer_t *q);
    static strbuf_t * allocate_string_buffer(void);
    static void free_string_buffer(strbuf_t *strbuf);
    static bool allocate_interrupt_pipe_bandwidth(Pipe_t *pipe,
            uint32_t maxlen, uint32_t interval);
    static void add_qh_to_periodic_schedule(Pipe_t *pipe);
    static bool followup_Transfer(Transfer_t *transfer);
    static void followup_Error(void);
public: // Maybe others may want/need to contribute memory example HID devices may want to add transfers.
#ifdef USBHOST_PRINT_DEBUG
    static void print_(const Transfer_t *transfer);
    static void print_(const Transfer_t *first, const Transfer_t *last);
    static void print_token(uint32_t token);
    static void print_(const Pipe_t *pipe);
    static void print_driverlist(const char *name, const USBDriver *driver);
    static void print_qh_list(const Pipe_t *list);
    static void print_device_descriptor(const uint8_t *p);
    static void print_config_descriptor(const uint8_t *p, uint32_t maxlen);
    static void print_string_descriptor(const char *name, const uint8_t *p);
    static void print_hexbytes(const void *ptr, uint32_t len);
    static void print_(const char *s)   { USBHDBGSerial.print(s); }
    static void print_(int n)       { USBHDBGSerial.print(n); }
    static void print_(unsigned int n)  { USBHDBGSerial.print(n); }
    static void print_(long n)      { USBHDBGSerial.print(n); }
    static void print_(unsigned long n) { USBHDBGSerial.print(n); }
    static void println_(const char *s) { USBHDBGSerial.println(s); }
    static void println_(int n)     { USBHDBGSerial.println(n); }
    static void println_(unsigned int n)    { USBHDBGSerial.println(n); }
    static void println_(long n)        { USBHDBGSerial.println(n); }
    static void println_(unsigned long n)   { USBHDBGSerial.println(n); }
    static void println_()          { USBHDBGSerial.println(); }
    static void print_(uint32_t n, uint8_t b) { USBHDBGSerial.print(n, b); }
    static void println_(uint32_t n, uint8_t b) { USBHDBGSerial.println(n, b); }
    static void print_(const char *s, int n, uint8_t b = DEC) {
        USBHDBGSerial.print(s); USBHDBGSerial.print(n, b);
    }
    static void print_(const char *s, unsigned int n, uint8_t b = DEC) {
        USBHDBGSerial.print(s); USBHDBGSerial.print(n, b);
    }
    static void print_(const char *s, long n, uint8_t b = DEC) {
        USBHDBGSerial.print(s); USBHDBGSerial.print(n, b);
    }
    static void print_(const char *s, unsigned long n, uint8_t b = DEC) {
        USBHDBGSerial.print(s); USBHDBGSerial.print(n, b);
    }
    static void println_(const char *s, int n, uint8_t b = DEC) {
        USBHDBGSerial.print(s); USBHDBGSerial.println(n, b);
    }
    static void println_(const char *s, unsigned int n, uint8_t b = DEC) {
        USBHDBGSerial.print(s); USBHDBGSerial.println(n, b);
    }
    static void println_(const char *s, long n, uint8_t b = DEC) {
        USBHDBGSerial.print(s); USBHDBGSerial.println(n, b);
    }
    static void println_(const char *s, unsigned long n, uint8_t b = DEC) {
        USBHDBGSerial.print(s); USBHDBGSerial.println(n, b);
    }
    friend class USBDriverTimer; // for access to print & println
#else
    static void print_(const Transfer_t *transfer) {}
    static void print_(const Transfer_t *first, const Transfer_t *last) {}
    static void print_token(uint32_t token) {}
    static void print_(const Pipe_t *pipe) {}
    static void print_driverlist(const char *name, const USBDriver *driver) {}
    static void print_qh_list(const Pipe_t *list) {}
    static void print_device_descriptor(const uint8_t *p) {}
    static void print_config_descriptor(const uint8_t *p, uint32_t maxlen) {}
    static void print_string_descriptor(const char *name, const uint8_t *p) {}
    static void print_hexbytes(const void *ptr, uint32_t len) {}
    static void print_(const char *s) {}
    static void print_(int n) {}
    static void print_(unsigned int n) {}
    static void print_(long n) {}
    static void print_(unsigned long n) {}
    static void println_(const char *s) {}
    static void println_(int n) {}
    static void println_(unsigned int n) {}
    static void println_(long n) {}
    static void println_(unsigned long n) {}
    static void println_() {}
    static void print_(uint32_t n, uint8_t b) {}
    static void println_(uint32_t n, uint8_t b) {}
    static void print_(const char *s, int n, uint8_t b = DEC) {}
    static void print_(const char *s, unsigned int n, uint8_t b = DEC) {}
    static void print_(const char *s, long n, uint8_t b = DEC) {}
    static void print_(const char *s, unsigned long n, uint8_t b = DEC) {}
    static void println_(const char *s, int n, uint8_t b = DEC) {}
    static void println_(const char *s, unsigned int n, uint8_t b = DEC) {}
    static void println_(const char *s, long n, uint8_t b = DEC) {}
    static void println_(const char *s, unsigned long n, uint8_t b = DEC) {}
#endif
protected:
    static void mk_setup(setup_t &s, uint32_t bmRequestType, uint32_t bRequest,
                         uint32_t wValue, uint32_t wIndex, uint32_t wLength) {
        s.word1 = bmRequestType | (bRequest << 8) | (wValue << 16);
        s.word2 = wIndex | (wLength << 16);
    }
};


/************************************************/
/*  USB Device Driver Common Base Class         */
/************************************************/

// All USB device drivers inherit from this base class.
class USBDriver : public USBHost {
public:
    operator bool() {
        Device_t *dev = *(Device_t * volatile *)&device;
        return dev != nullptr;
    }
    uint16_t idVendor() {
        Device_t *dev = *(Device_t * volatile *)&device;
        return (dev != nullptr) ? dev->idVendor : 0;
    }
    uint16_t idProduct() {
        Device_t *dev = *(Device_t * volatile *)&device;
        return (dev != nullptr) ? dev->idProduct : 0;
    }
    const uint8_t *manufacturer() {
        Device_t *dev = *(Device_t * volatile *)&device;
        if (dev == nullptr || dev->strbuf == nullptr) return nullptr;
        return &dev->strbuf->buffer[dev->strbuf->iStrings[strbuf_t::STR_ID_MAN]];
    }
    const uint8_t *product() {
        Device_t *dev = *(Device_t * volatile *)&device;
        if (dev == nullptr || dev->strbuf == nullptr) return nullptr;
        return &dev->strbuf->buffer[dev->strbuf->iStrings[strbuf_t::STR_ID_PROD]];
    }
    const uint8_t *serialNumber() {
        Device_t *dev = *(Device_t * volatile *)&device;
        if (dev == nullptr || dev->strbuf == nullptr) return nullptr;
        return &dev->strbuf->buffer[dev->strbuf->iStrings[strbuf_t::STR_ID_SERIAL]];
    }
protected:
    USBDriver() : next(NULL), device(NULL) {}
    // Check if a driver wishes to claim a device or interface or group
    // of interfaces within a device.  When this function returns true,
    // the driver is considered bound or loaded for that device.  When
    // new devices are detected, enumeration.cpp calls this function on
    // all unbound driver objects, to give them an opportunity to bind
    // to the new device.
    //   device has its vid&pid, class/subclass fields initialized
    //   type is 0 for device level, 1 for interface level, 2 for IAD
    //   descriptors points to the specific descriptor data
    virtual bool claim(Device_t *device, int type, const uint8_t *descriptors, uint32_t len) = 0;

    // When an unknown (not chapter 9) control transfer completes, this
    // function is called for all drivers bound to the device.  Return
    // true means this driver originated this control transfer, so no
    // more drivers need to be offered an opportunity to process it.
    // This function is optional, only needed if the driver uses control
    // transfers and wishes to be notified when they complete.
    virtual void control(const Transfer_t *transfer) { }

    // When any of the USBDriverTimer objects a driver creates generates
    // a timer event, this function is called.
    virtual void timer_event(USBDriverTimer *whichTimer) { }

    // When the user calls USBHost::Task, this Task function for all
    // active drivers is called, so they may update state and/or call
    // any attached user callback functions.
    virtual void Task() { }

    // When a device disconnects from the USB, this function is called.
    // The driver must free all resources it allocated and update any
    // internal state necessary to deal with the possibility of user
    // code continuing to call its API.  However, pipes and transfers
    // are the handled by lower layers, so device drivers do not free
    // pipes they created or cancel transfers they had in progress.
    virtual void disconnect() = 0;

    // Drivers are managed by this single-linked list.  All inactive
    // (not bound to any device) drivers are linked from
    // available_drivers in enumeration.cpp.  When bound to a device,
    // drivers are linked from that Device_t drivers list.
    USBDriver *next;

    // The device this object instance is bound to.  In words, this
    // is the specific device this driver is using.  When not bound
    // to any device, this must be NULL.  Drivers may set this to
    // any non-NULL value if they are in a state where they do not
    // wish to claim any device or interface (eg, if getting data
    // from the HID parser).
    Device_t *device;
    friend class USBHost;
};

// Device drivers may create these timer objects to schedule a timer call
class USBDriverTimer {
public:
    USBDriverTimer() { }
    USBDriverTimer(USBDriver *d) : driver(d) { }

    void init(USBDriver *d) { driver = d; };
    void start(uint32_t microseconds);
    void stop();
    void *pointer;
    uint32_t integer;
    uint32_t started_micros; // testing only
private:
    USBDriver      *driver;
    uint32_t       usec;
    USBDriverTimer *next;
    USBDriverTimer *prev;
    friend class USBHost;
};

// Device drivers may inherit from this base class, if they wish to receive
// HID input data fully decoded by the USBHIDParser driver
class USBHIDParser;

class USBHIDInput {
public:
    operator bool() { return (mydevice != nullptr); }
    uint16_t idVendor() { return (mydevice != nullptr) ? mydevice->idVendor : 0; }
    uint16_t idProduct() { return (mydevice != nullptr) ? mydevice->idProduct : 0; }
    const uint8_t *manufacturer()
    {  return  ((mydevice == nullptr) || (mydevice->strbuf == nullptr)) ? nullptr : &mydevice->strbuf->buffer[mydevice->strbuf->iStrings[strbuf_t::STR_ID_MAN]]; }
    const uint8_t *product()
    {  return  ((mydevice == nullptr) || (mydevice->strbuf == nullptr)) ? nullptr : &mydevice->strbuf->buffer[mydevice->strbuf->iStrings[strbuf_t::STR_ID_PROD]]; }
    const uint8_t *serialNumber()
    {  return  ((mydevice == nullptr) || (mydevice->strbuf == nullptr)) ? nullptr : &mydevice->strbuf->buffer[mydevice->strbuf->iStrings[strbuf_t::STR_ID_SERIAL]]; }


private:
    virtual hidclaim_t claim_collection(USBHIDParser *driver, Device_t *dev, uint32_t topusage);
    virtual bool hid_process_in_data(const Transfer_t *transfer) {return false;}
    virtual bool hid_process_out_data(const Transfer_t *transfer) {return false;}
    virtual bool hid_process_control(const Transfer_t *transfer) {return false;}
    virtual void hid_input_begin(uint32_t topusage, uint32_t type, int lgmin, int lgmax);
    virtual void hid_input_data(uint32_t usage, int32_t value);
    virtual void hid_input_end();
    virtual void disconnect_collection(Device_t *dev);
    virtual void hid_timer_event(USBDriverTimer *whichTimer) { }
    USBHIDInput *next = NULL;
    friend class USBHIDParser;
    friend class BTHIDSupport;
protected:
    Device_t *mydevice = NULL;
};


/************************************************/
/*  USB Device Drivers                          */
/************************************************/

class USBHub : public USBDriver {
public:
    USBHub(USBHost &host) : debouncetimer(this), resettimer(this) { init(); }
    USBHub(USBHost *host) : debouncetimer(this), resettimer(this) { init(); }
    // Hubs with more more than 7 ports are built from two tiers of hubs
    // using 4 or 7 port hub chips.  While the USB spec seems to allow
    // hubs to have up to 255 ports, in practice all hub chips on the
    // market are only 2, 3, 4 or 7 ports.
    enum { MAXPORTS = 7 };
    typedef uint8_t portbitmask_t;
    enum {
        PORT_OFF =        0,
        PORT_DISCONNECT = 1,
        PORT_DEBOUNCE1 =  2,
        PORT_DEBOUNCE2 =  3,
        PORT_DEBOUNCE3 =  4,
        PORT_DEBOUNCE4 =  5,
        PORT_DEBOUNCE5 =  6,
        PORT_RESET =      7,
        PORT_RECOVERY =   8,
        PORT_ACTIVE =     9
    };
protected:
    virtual bool claim(Device_t *dev, int type, const uint8_t *descriptors, uint32_t len);
    virtual void control(const Transfer_t *transfer);
    virtual void timer_event(USBDriverTimer *whichTimer);
    virtual void disconnect();
    void init();
    bool can_send_control_now();
    void send_poweron(uint32_t port);
    void send_getstatus(uint32_t port);
    void send_clearstatus_connect(uint32_t port);
    void send_clearstatus_enable(uint32_t port);
    void send_clearstatus_suspend(uint32_t port);
    void send_clearstatus_overcurrent(uint32_t port);
    void send_clearstatus_reset(uint32_t port);
    void send_setreset(uint32_t port);
    void send_setinterface();
    static void callback(const Transfer_t *transfer);
    void status_change(const Transfer_t *transfer);
    void new_port_status(uint32_t port, uint32_t status);
    void start_debounce_timer(uint32_t port);
    void stop_debounce_timer(uint32_t port);
private:
    Device_t mydevices[MAXPORTS];
    Pipe_t mypipes[2] __attribute__ ((aligned(32)));
    Transfer_t mytransfers[4] __attribute__ ((aligned(32)));
    strbuf_t mystring_bufs[1];
    USBDriverTimer debouncetimer;
    USBDriverTimer resettimer;
    setup_t setup;
    Pipe_t *changepipe;
    Device_t *devicelist[MAXPORTS];
    uint32_t changebits;
    uint32_t statusbits;
    uint8_t  hub_desc[16];
    uint8_t  interface_count;
    uint8_t  interface_number;
    uint8_t  altsetting;
    uint8_t  protocol;
    uint8_t  endpoint;
    uint8_t  interval;
    uint8_t  numports;
    uint8_t  characteristics;
    uint8_t  powertime;
    uint8_t  sending_control_transfer;
    uint8_t  port_doing_reset;
    uint8_t  port_doing_reset_speed;
    uint8_t  portstate[MAXPORTS];
    portbitmask_t send_pending_poweron;
    portbitmask_t send_pending_getstatus;
    portbitmask_t send_pending_clearstatus_connect;
    portbitmask_t send_pending_clearstatus_enable;
    portbitmask_t send_pending_clearstatus_suspend;
    portbitmask_t send_pending_clearstatus_overcurrent;
    portbitmask_t send_pending_clearstatus_reset;
    portbitmask_t send_pending_setreset;
    portbitmask_t debounce_in_use;
    static volatile bool reset_busy;
};

//--------------------------------------------------------------------------


class USBHIDParser : public USBDriver {
public:
    USBHIDParser(USBHost &host) : hidTimer(this) { init(); }
    static void driver_ready_for_hid_collection(USBHIDInput *driver);
	bool sendPacket(const uint8_t *buffer, int cb=-1);
	void setTXBuffers(uint8_t *buffer1, uint8_t *buffer2, uint8_t cb, 
		// extended to optionaly allow more buffers. 
		uint8_t *buffer3=nullptr, uint8_t* buffer4=nullptr);
	void setRXBuffers(uint8_t *buffer1, uint8_t *buffer2, uint8_t cb,
		// extended to optionaly allow more buffers. 
		uint8_t *buffer3=nullptr, uint8_t* buffer4=nullptr);

    bool sendControlPacket(uint32_t bmRequestType, uint32_t bRequest,
                           uint32_t wValue, uint32_t wIndex, uint32_t wLength, void *buf);

    // Atempt for RAWhid and SEREMU to take over processing of data
    //
    uint16_t inSize(void) {return in_size;}
    uint16_t outSize(void) {return out_size;}
    uint8_t interfaceSubClass(void) { return bInterfaceSubClass; }
    uint8_t interfaceProtocol(void) { return bInterfaceProtocol; }
    void startTimer(uint32_t microseconds) {hidTimer.start(microseconds);}
    void stopTimer() {hidTimer.stop();}
    uint8_t interfaceNumber() { return bInterfaceNumber;}
    const uint8_t * getHIDReportDescriptor() {return _bigBuffer;}
    uint16_t getHIDReportDescriptorSize() { return descsize;}
protected:
    enum { TOPUSAGE_LIST_LEN = 6 };
    enum { USAGE_LIST_LEN = 24 };
    virtual bool claim(Device_t *device, int type, const uint8_t *descriptors, uint32_t len);
    virtual void control(const Transfer_t *transfer);
    virtual void disconnect();
    static void in_callback(const Transfer_t *transfer);
    static void out_callback(const Transfer_t *transfer);
    virtual void timer_event(USBDriverTimer *whichTimer);
    void in_data(const Transfer_t *transfer);
    void out_data(const Transfer_t *transfer);
    bool check_if_using_report_id();
    void parse();
    USBHIDInput * find_driver(uint32_t topusage);
    void parse(uint16_t type_and_report_id, const uint8_t *data, uint32_t len);
    void init();


	uint8_t activeSendMask(void) {return _tx_state;} 

private:
    Pipe_t *in_pipe;
    Pipe_t *out_pipe;
    static USBHIDInput *available_hid_drivers_list;
    //uint32_t topusage_list[TOPUSAGE_LIST_LEN];
    USBHIDInput *topusage_drivers[TOPUSAGE_LIST_LEN];
    uint16_t in_size;
    uint16_t out_size;
    uint8_t bInterfaceSubClass;
    uint8_t bInterfaceProtocol;
    setup_t setup;
    uint8_t report[64];
    uint8_t report2[64];
    uint16_t descsize;
    bool use_report_id;
    Pipe_t mypipes[3] __attribute__ ((aligned(32)));
    Transfer_t mytransfers[5] __attribute__ ((aligned(32)));
    strbuf_t mystring_bufs[1];
	uint8_t *_rx1 = nullptr;
	uint8_t *_rx2 = nullptr;
	uint8_t *_rx3 = nullptr;
	uint8_t *_rx4 = nullptr;
	uint8_t *_tx[4] = {nullptr, nullptr, nullptr, nullptr};
	uint8_t _tx_state = 0;
	uint8_t _tx_mask = 3;
    bool hid_driver_claimed_control_ = false;
    USBDriverTimer hidTimer;
	uint8_t _bigBuffer[800 + 64+64];
	uint8_t *_bigBufferEnd = _bigBuffer + sizeof(_bigBuffer);
	uint16_t _big_buffer_size = sizeof(_bigBuffer);
    uint8_t bInterfaceNumber = 0;
};


class USBSerialBase: public USBDriver, public Stream {
public:

    // FIXME: need different USBSerial, with bigger buffers for 480 Mbit & faster speed
    enum { BUFFER_SIZE = 648 }; // must hold at least 6 max size packets, plus 2 extra bytes
    enum { DEFAULT_WRITE_TIMEOUT = 3500};
    // The current know serial device types
    typedef enum { UNKNOWN = 0, CDCACM, FTDI, PL2303, CH341, CP210X } sertype_t;

    USBSerialBase(USBHost &host, uint32_t *big_buffer, uint16_t buffer_size,
                  uint16_t min_pipe_rxtx, uint16_t max_pipe_rxtx,
                  uint16_t vid_to_claim, uint16_t pid_to_claim, 
                  sertype_t vid_pid_sertype, int vid_pid_claim_at_type
                ) :
        txtimer(this),
        _bigBuffer(big_buffer),
        _big_buffer_size(buffer_size),
        _min_rxtx(min_pipe_rxtx),
        _max_rxtx(max_pipe_rxtx),
        _vid_to_claim(vid_to_claim), 
        _pid_to_claim(pid_to_claim), 
        _vid_pid_sertype(vid_pid_sertype), 
        _vid_pid_claim_at_type(vid_pid_claim_at_type)

    {

        init();
    }

    void begin(uint32_t baud, uint32_t format = USBHOST_SERIAL_8N1);
    void end(void);
    uint32_t writeTimeout() {return write_timeout_;}
    void writeTimeOut(uint32_t write_timeout) {write_timeout_ = write_timeout;} // Will not impact current ones.
    virtual int available(void);
    virtual int peek(void);
    virtual int read(void);
    virtual int availableForWrite();
    virtual size_t write(uint8_t c);
    virtual void flush(void);

    bool setDTR(bool fSet);
    bool setRTS(bool fSet);
    using Print::write;

protected:
    virtual bool claim(Device_t *device, int type, const uint8_t *descriptors, uint32_t len);
    virtual void control(const Transfer_t *transfer);
    virtual void disconnect();
    virtual void timer_event(USBDriverTimer *whichTimer);



private:
    static void rx_callback(const Transfer_t *transfer);
    static void tx_callback(const Transfer_t *transfer);
    void rx_data(const Transfer_t *transfer);
    void tx_data(const Transfer_t *transfer);
    void rx_queue_packets(uint32_t head, uint32_t tail);
    void init();
    static bool check_rxtx_ep(uint32_t &rxep, uint32_t &txep);
    bool init_buffers(uint32_t rsize, uint32_t tsize);
    void ch341_setBaud(uint8_t byte_index);
private:
    Pipe_t mypipes[3] __attribute__ ((aligned(32)));
    Transfer_t mytransfers[7] __attribute__ ((aligned(32)));
    strbuf_t mystring_bufs[1];
    USBDriverTimer txtimer;
    uint32_t *_bigBuffer;
    uint16_t _big_buffer_size;
    uint16_t  _min_rxtx;
    uint16_t _max_rxtx;

    // allow sketch to specify a VID/PID/Type setting that this instance can use
    // good for new or oddball devices
    uint16_t _vid_to_claim;
    uint16_t _pid_to_claim;
    sertype_t _vid_pid_sertype;  // what it should map to.
    int _vid_pid_claim_at_type;  // how we should claim it 0 - interface 1 - whole device


    setup_t setup;
    uint8_t setupdata[16]; //
    uint32_t baudrate = 115200;  // lets give it a default in case begin is not called
    uint32_t format_  = USBHOST_SERIAL_8N1; 
    uint32_t write_timeout_ = DEFAULT_WRITE_TIMEOUT;
    Pipe_t *rxpipe;
    Pipe_t *txpipe;
    uint8_t *rx1;   // location for first incoming packet
    uint8_t *rx2;   // location for second incoming packet
    uint8_t *rxbuf; // receive circular buffer
    uint8_t *tx1;   // location for first outgoing packet
    uint8_t *tx2;   // location for second outgoing packet
    uint8_t *txbuf;
    volatile uint16_t rxhead;// receive head
    volatile uint16_t rxtail;// receive tail
    volatile uint16_t txhead;
    volatile uint16_t txtail;
    uint16_t rxsize;// size of receive circular buffer
    uint16_t txsize;// size of transmit circular buffer
    volatile uint8_t  rxstate;// bitmask: which receive packets are queued
    volatile uint8_t  txstate;
    uint8_t pending_control;
    uint8_t setup_state;    // PL2303 - has several steps... Could use pending control?
    uint8_t pl2303_v1;      // Which version do we have
    uint8_t pl2303_v2;
    uint8_t interface;
    uint8_t dtr_rts_;       // save logical state for the two of them.
    volatile bool   control_queued; // Is there already a queued control messaged

    sertype_t sertype;

    typedef struct {
        uint16_t    idVendor;
        uint16_t    idProduct;
        sertype_t   sertype;
        int         claim_at_type;
    } product_vendor_mapping_t;
    static product_vendor_mapping_t pid_vid_mapping[];

};

// USBSerial class - is setup to handle most USB to serial devices that work at USB Full speed with max of 64 byte packets
class USBSerial : public USBSerialBase {
public:
    // Constructor
    // typically you just need to pass in the reference to the host object,
    // However optionally you can also pass in a Vendor ID, Product ID, Type, and claim at interface or object level
    // This hopefully allows you to easily try out some vendor specific devices that underlying it uses one of our known
    // usb interface chips
    USBSerial(USBHost &host,
              uint16_t vid_to_claim = 0, uint16_t pid_to_claim = 0, 
              sertype_t vid_pid_sertype = USBSerial::UNKNOWN, int vid_pid_claim_at_type = 0) :
        // hard code the normal one to 1 and 64 bytes for most likely most are 64
        USBSerialBase(host, bigbuffer, sizeof(bigbuffer), 1, 64, vid_to_claim, pid_to_claim, vid_pid_sertype, vid_pid_claim_at_type) {};
private:
    enum { BUFFER_SIZE = 648 }; // must hold at least 6 max size packets, plus 2 extra bytes
    uint32_t bigbuffer[(BUFFER_SIZE + 3) / 4];
};

class USBSerial_BigBuffer: public USBSerialBase {
public:
    // USBSerial_BigBuffer: handles devices that run at USB highspeed and can read and/or write up to 512 bytes per packet,
    // Parameters:
    //  host - reference to the main USB object
    //  min_rxtx - defaults to 65, set to 1 if you wish for it to also handle all USB to Serial objects
    //  vid_to_claim - Vendor ID Normally 0, but if you have device that is not supported you might specify it here.
    //  pid_to_claim - Product ID - only used with VID above
    //  vid_pid_sertype - Again not normally used unless pid, vid - then one of the following FTDI, PL2303, CH341, CP210X
    // void_pid_claim_at_type = like above but 0 if claim at interface (default)  or 1 claim whole device
    USBSerial_BigBuffer(USBHost &host, uint16_t min_rxtx = 65,
              uint16_t vid_to_claim = 0, uint16_t pid_to_claim = 0, 
              sertype_t vid_pid_sertype = USBSerial::UNKNOWN, int vid_pid_claim_at_type = 0) :
        USBSerialBase(host, bigbuffer, sizeof(bigbuffer), min_rxtx, 512, vid_to_claim, pid_to_claim, vid_pid_sertype, vid_pid_claim_at_type) {};
private:
    enum { BUFFER_SIZE = 4096 }; // must hold at least 6 max size packets, plus 2 extra bytes
    uint32_t bigbuffer[(BUFFER_SIZE + 3) / 4];
};


class RawHIDController : public USBHIDInput {
public:
	RawHIDController(USBHost &host, uint32_t usage = 0, uint8_t *rx_tx_buffers=nullptr, uint16_t rx_tx_buffer_size = 0) : 
			fixed_usage_(usage), rx_tx_buffers_(rx_tx_buffers), rx_tx_buffer_size_(rx_tx_buffer_size) { init(); }
    uint32_t usage(void) {return usage_;}
    void attachReceive(bool (*f)(uint32_t usage, const uint8_t *data, uint32_t len)) {receiveCB = f;}
	bool sendPacket(const uint8_t *buffer, int cb = -1);
	uint16_t rxSize() { return rx_pipe_size_;}
	uint16_t txSize() { return tx_pipe_size_;}// size of transmit circular buffer
protected:
    virtual hidclaim_t claim_collection(USBHIDParser *driver, Device_t *dev, uint32_t topusage);
    virtual bool hid_process_in_data(const Transfer_t *transfer);
    virtual bool hid_process_out_data(const Transfer_t *transfer);
    virtual void hid_input_begin(uint32_t topusage, uint32_t type, int lgmin, int lgmax);
    virtual void hid_input_data(uint32_t usage, int32_t value);
    virtual void hid_input_end();
    virtual void disconnect_collection(Device_t *dev);
private:
    void init();
    USBHIDParser *driver_;
    enum { MAX_PACKET_SIZE = 64 };
    bool (*receiveCB)(uint32_t usage, const uint8_t *data, uint32_t len) = nullptr;
    uint8_t collections_claimed = 0;
    //volatile bool hid_input_begin_ = false;
    uint32_t fixed_usage_;
    uint32_t usage_ = 0;
	uint16_t rx_pipe_size_;// size of receive circular buffer
	uint16_t tx_pipe_size_;// size of transmit circular buffer
	uint8_t  *rx_tx_buffers_;
	uint16_t rx_tx_buffer_size_; 

    // See if we can contribute transfers
	Transfer_t mytransfers[4] __attribute__ ((aligned(32)));

};

//--------------------------------------------------------------------------

class USBSerialEmu : public USBHIDInput, public Stream {
public:
    USBSerialEmu(USBHost &host) { init(); }
    uint32_t usage(void) {return usage_;}

    // begin method added to make sketch code easier to swap with real searila objects
    void begin(uint32_t baud, uint32_t format = USBHOST_SERIAL_8N1) {}
    void end(void) {};


    // Stream stuff.
    uint32_t writeTimeout() {return write_timeout_;}
    void writeTimeOut(uint32_t write_timeout) {write_timeout_ = write_timeout;} // Will not impact current ones.
    virtual int available(void);
    virtual int peek(void);
    virtual int read(void);
    virtual int availableForWrite();
    virtual size_t write(uint8_t c);
    virtual void flush(void);

    using Print::write;


protected:
    virtual hidclaim_t claim_collection(USBHIDParser *driver, Device_t *dev, uint32_t topusage);
    virtual bool hid_process_in_data(const Transfer_t *transfer);
    virtual bool hid_process_out_data(const Transfer_t *transfer);
    virtual void hid_input_begin(uint32_t topusage, uint32_t type, int lgmin, int lgmax);
    virtual void hid_input_data(uint32_t usage, int32_t value);
    virtual void hid_input_end();
    virtual void disconnect_collection(Device_t *dev);
    virtual void hid_timer_event(USBDriverTimer *whichTimer);

    bool sendPacket();

private:
    void init();
    USBHIDParser *driver_;
    enum { MAX_PACKET_SIZE = 64 };
    bool (*receiveCB)(uint32_t usage, const uint8_t *data, uint32_t len) = nullptr;
    uint8_t collections_claimed = 0;
    uint32_t usage_ = 0;

    // We have max of 512 byte packets coming in.  How about enough room for 3+3
    enum { RX_BUFFER_SIZE = 1024, TX_BUFFER_SIZE = 512 };
    enum { DEFAULT_WRITE_TIMEOUT = 3500};

    uint8_t rx_buffer_[RX_BUFFER_SIZE];
    uint8_t tx_buffer_[TX_BUFFER_SIZE];

    volatile uint8_t tx_out_data_pending_ = 0;

    volatile uint16_t rx_head_;// receive head
    volatile uint16_t rx_tail_;// receive tail
    volatile uint16_t tx_head_;
    uint16_t rx_pipe_size_;// size of receive circular buffer
    uint16_t tx_pipe_size_;// size of transmit circular buffer
    uint32_t write_timeout_ = DEFAULT_WRITE_TIMEOUT;


    // See if we can contribute transfers
    Transfer_t mytransfers[2] __attribute__ ((aligned(32)));

};


//--------------------------------------------------------------------------

#include <SdFat.h>
// Use FILE_READ & FILE_WRITE as defined by FS.h
#if defined(FILE_READ) && !defined(FS_H)
#undef FILE_READ
#endif
#if defined(FILE_WRITE) && !defined(FS_H)
#undef FILE_WRITE
#endif
#include <FS.h>


class USBDrive;

// Simple File System base class that maintains list and defines methods for the Drive object
// to call to each of the file system objects such that they can decide if they will claim a partition
class USBFSBase : public FS {
public:
    USBFSBase();
    operator bool() { return (mydevice != nullptr); }
    enum {USBFS_STATE_CHANGE_CONNECTION = 0x01u, USBFS_STATE_CHANGE_FORMAT = 0x02};
    inline uint8_t stateChanged() { return _state_changed; }
    inline void stateChanged(uint8_t state) { _state_changed = state; }
    uint16_t idVendor() { return (mydevice != nullptr) ? mydevice->idVendor : 0; }
    uint16_t idProduct() { return (mydevice != nullptr) ? mydevice->idProduct : 0; }
    const uint8_t *manufacturer()
    {  return  ((mydevice == nullptr) || (mydevice->strbuf == nullptr)) ? nullptr : &mydevice->strbuf->buffer[mydevice->strbuf->iStrings[strbuf_t::STR_ID_MAN]]; }
    const uint8_t *product()
    {  return  ((mydevice == nullptr) || (mydevice->strbuf == nullptr)) ? nullptr : &mydevice->strbuf->buffer[mydevice->strbuf->iStrings[strbuf_t::STR_ID_PROD]]; }
    const uint8_t *serialNumber()
    {  return  ((mydevice == nullptr) || (mydevice->strbuf == nullptr)) ? nullptr : &mydevice->strbuf->buffer[mydevice->strbuf->iStrings[strbuf_t::STR_ID_SERIAL]]; }


    virtual bool getVolumeLabel(char *volume_label, size_t cb) { return false; }

    // Class level static methods.
    // code that can walk the list
    static USBFSBase *nextFS(USBFSBase *pfs);

    static inline bool anyFSChangedState() {return s_any_fs_changed_state;}
    static inline void anyFSChangedState(bool state) {s_any_fs_changed_state = state;}
private:
    // need to define claim functions
    virtual bool claimPartition(USBDrive *device, int partition, int voltype, int type, uint32_t firstSector, uint32_t numSectors, uint8_t *guid) = 0;
    virtual void releasePartition() = 0;

//  virtual hidclaim_t claim_collection(USBHIDParser *driver, Device_t *dev, uint32_t topusage);
    friend class USBDrive;
protected:
    static USBFSBase *s_first_fs;
    USBFSBase *_next = NULL;
    Device_t *mydevice = NULL;
    uint8_t _state_changed = 0;
    static bool s_any_fs_changed_state;
};



class USBDrive : public USBDriver, public FsBlockDeviceInterface {
public:
    USBDrive(USBHost &host) { init(); }
    USBDrive(USBHost *host) { init(); }


    msSCSICapacity_t msCapacity;
    msInquiryResponse_t msInquiry;
    msRequestSenseResponse_t msSense;
    msDriveInfo_t msDriveInfo;

    bool mscTransferComplete = false;
    uint8_t mscInit(void);
    void msReset(void);
    uint8_t msGetMaxLun(void);
    void msCurrentLun(uint8_t lun) {currentLUN = lun;}
    uint8_t msCurrentLun() {return currentLUN;}
    bool available() { delay(0); return deviceAvailable; }
    uint8_t checkConnectedInitialized(void);
    uint16_t getIDVendor() {return idVendor; }
    uint16_t getIDProduct() {return idProduct; }
    uint8_t getHubNumber() { return hubNumber; }
    uint8_t getHubPort() { return hubPort; }
    uint8_t getDeviceAddress() { return deviceAddress; }
    uint8_t WaitMediaReady();
    uint8_t msTestReady();
    uint8_t msReportLUNs(uint8_t *Buffer);
    uint8_t msStartStopUnit(uint8_t mode);
    uint8_t msReadDeviceCapacity(msSCSICapacity_t * const Capacity);
    uint8_t msDeviceInquiry(msInquiryResponse_t * const Inquiry);
    uint8_t msProcessError(uint8_t msStatus);
    uint8_t msRequestSense(msRequestSenseResponse_t * const Sense);
    uint8_t msRequestSense(void *Sense);

    uint8_t msReadBlocks(const uint32_t BlockAddress, const uint16_t Blocks,
                         const uint16_t BlockSize, void * sectorBuffer);
    uint8_t msReadSectorsWithCB(const uint32_t BlockAddress, const uint16_t Blocks, void (*callback)(uint32_t token, uint8_t* data), uint32_t token);
    uint8_t msWriteBlocks(const uint32_t BlockAddress, const uint16_t Blocks,
                          const uint16_t BlockSize,   const void * sectorBuffer);

    bool begin();
    // Not sure of good name here.
    // maybe startFilesystems(), enumFileSystems()...
    bool startFilesystems();
    bool filesystemsStarted() {return _drive_connect_fs_status == USBDRIVE_FS_STARTED;}

    bool updateConnectedFilesystems();

    // Schedule when the updatedConnectedFilesystems should be called
    // when = 0(manual), 1(MTP::loop)
    enum {UPDATE_MANUAL = 0, UPDATE_TASK = 1};
    void whenToUpdateConnectedFilesystems(int when) {s_when_to_update = when; }
    int whenToUpdateConnectedFilesystems() {return s_when_to_update;}

    static bool connectedFilesystemsChanged() {return s_connected_filesystems_changed;}
    static void connectedFilesystemsChanged(bool changed) {s_connected_filesystems_changed = changed;}

    void printPartionTable(Print &Serialx);
    void printExtendedPartition(MbrSector_t *mbr, uint8_t ipExt, Print &Serialx);
    uint32_t printGUIDPartitionTable(Print &Serialx);

    enum {INVALID_VOL = 0, MBR_VOL, EXT_VOL, GPT_VOL}; // what type of volume did the mapping return
    int findPartition(int partition, int &type, uint32_t &firstSector, uint32_t &numSectors,
                      uint32_t &mbrLBA, uint8_t &mbrPart, uint8_t *guid = nullptr);


public:
    // Functions for SdFat FsBlockDeviceInterface
    // return the number of 512 byte sectors for the whole drive
    uint32_t sectorCount() { return msDriveInfo.capacity.Blocks; }
    // return code for the last error.  (where is list of errors?)
    uint8_t errorCode() const { return m_errorCode; }
    // return error data for last error.
    uint32_t errorData() const { return 0; }
    // return error line for last error. Tmp function for debug.
    uint32_t errorLine() const { return m_errorLine; }
    // Check for busy
    bool isBusy() { return !m_initDone && !mscTransferComplete; }
    // Check for busy with MSC read operation
    bool isBusyRead() { return mscTransferComplete; }
    // Check for busy with MSC read operation
    bool isBusyWrite() { return mscTransferComplete; }
    // Read a USB drive's information. This contains the drive's identification
    // information such as Manufacturer ID, Product name, Product serial
    // number and Manufacturing date pluse more.
    bool readUSBDriveInfo(msDriveInfo_t * driveInfo) {
        memcpy(driveInfo, &msDriveInfo, sizeof(msDriveInfo_t));
        return true;
    }
    // Read a 512 byte sector from an USB MSC drive.
    bool readSector(uint32_t sector, uint8_t* dst);
    // Read multiple 512 byte sectors from an USB MSC drive.
    bool readSectors(uint32_t sector, uint8_t* dst, size_t numsectors);
    // return USB MSC drive status.
    uint32_t status() { return m_errorCode; }
    // return success if sync successful. Not for user apps.
    bool syncDevice() { return true; }
    // Writes a 512 byte sector to an USB MSC drive.
    bool writeSector(uint32_t sector, const uint8_t* src);
    // Write multiple 512 byte sectors to an USB MSC drive.
    bool writeSectors(uint32_t sector, const uint8_t* src, size_t ns);
    // Read multiple 512 byte sectors from an USB MSC drive, using
    // a callback per sector
    bool readSectorsWithCB(uint32_t sector, size_t ns,
                           void (*callback)(uint32_t, uint8_t *), uint32_t token);
    bool readSectorsCallback(uint32_t sector, uint8_t* dst, size_t numSectors,
                             void (*callback)(uint32_t sector, uint8_t *buf, void *context), void *context);
    //bool writeSectorsCallback(uint32_t sector, size_t numSectors,
    //  const uint8_t * (*callback)(uint32_t sector, void *context), void *context);

protected:
    virtual bool claim(Device_t *device, int type, const uint8_t *descriptors, uint32_t len);
    virtual void control(const Transfer_t *transfer);
    virtual void disconnect();
    virtual void Task();
    static void callbackIn(const Transfer_t *transfer);
    static void callbackOut(const Transfer_t *transfer);
    void new_dataIn(const Transfer_t *transfer);
    void new_dataOut(const Transfer_t *transfer);
    void init();
    uint8_t msDoCommand(msCommandBlockWrapper_t *CBW, void *buffer);
    uint8_t msGetCSW(void);
private:
    Pipe_t mypipes[3] __attribute__ ((aligned(32)));
    Transfer_t mytransfers[7] __attribute__ ((aligned(32)));
    strbuf_t mystring_bufs[1];
    uint32_t packetSizeIn;
    uint32_t packetSizeOut;
    Pipe_t *datapipeIn;
    Pipe_t *datapipeOut;
    uint8_t bInterfaceNumber;
    uint32_t endpointIn = 0;
    uint32_t endpointOut = 0;
    setup_t setup;
    uint8_t report[8];
    uint8_t maxLUN = 0;
    uint8_t currentLUN = 0;
//  msSCSICapacity_t msCapacity;
//  msInquiryResponse_t msInquiry;
//  msRequestSenseResponse_t msSense;
    uint16_t idVendor = 0;
    uint16_t idProduct = 0;
    uint8_t hubNumber = 0;
    uint8_t hubPort = 0;
    uint8_t deviceAddress = 0;
    volatile bool msOutCompleted = false;
    volatile bool msInCompleted = false;
    volatile bool msControlCompleted = false;
    uint32_t CBWTag = 0;
    bool deviceAvailable = false;
    // experiment with transfers with callbacks.
    void (*_read_sectors_callback)(uint32_t token, uint8_t* data) = nullptr;
    uint32_t _read_sectors_token = 0;
    uint16_t _read_sectors_remaining = 0;
    enum {READ_CALLBACK_TIMEOUT_MS = 250};
    elapsedMillis _emlastRead;
    uint8_t _read_sector_buffer1[512];
    uint8_t _read_sector_buffer2[512];
    bool m_initDone = false;
    uint8_t m_errorCode = MS_NO_MEDIA_ERR;
    uint32_t m_errorLine = 0;
    USBFSBase *claimed_filesystem_list = nullptr;
    enum {USBDRIVE_NOT_CONNECTED = 0, USBDRIVE_CONNECTED = 1, USBDRIVE_FS_STARTED = 2};
    int _drive_connect_fs_status = USBDRIVE_NOT_CONNECTED;
    int _cGPTParts = 0;  // if GPT cache of parts.

    static USBDrive *s_first_drive;
    static bool s_connected_filesystems_changed;
    static int s_when_to_update; // default to Task()
    USBDrive *_next_drive = nullptr;

};

#define MSC_MAX_FILENAME_LEN 256

class MSCFile : public FileImpl
{
private:
    // Classes derived from File are never meant to be constructed
    // anywhere other than open() in the parent FS class and
    // openNextFile() while traversing a directory.
    // Only the abstract File class which references these derived
    // classes is meant to have a public constructor!
    MSCFile(const FsFile &file) : mscfatfile(file), filename(nullptr) { }
    friend class USBFilesystem;
public:
    virtual ~MSCFile(void) {
        if (mscfatfile) mscfatfile.close();
        if (filename) free(filename);
    }
#ifdef FILE_WHOAMI
    virtual void whoami() {
        Serial.printf("   MSCFile this=%x, refcount=%u\n",
                      (int)this, getRefcount());
    }
#endif
    virtual size_t write(const void *buf, size_t size) {
        return mscfatfile.write(buf, size);
    }
    virtual int peek() {
        return mscfatfile.peek();
    }
    virtual int available() {
        return mscfatfile.available();
    }
    virtual void flush() {
        mscfatfile.flush();
    }
    virtual size_t read(void *buf, size_t nbyte) {
        return mscfatfile.read(buf, nbyte);
    }
    virtual bool truncate(uint64_t size = 0) {
        return mscfatfile.truncate(size);
    }
    virtual bool seek(uint64_t pos, int mode = SeekSet) {
        if (mode == SeekSet) return mscfatfile.seekSet(pos);
        if (mode == SeekCur) return mscfatfile.seekCur(pos);
        if (mode == SeekEnd) return mscfatfile.seekEnd(pos);
        return false;
    }
    virtual uint64_t position() {
        return mscfatfile.curPosition();
    }
    virtual uint64_t size() {
        return mscfatfile.size();
    }
    virtual void close() {
        if (filename) {
            free(filename);
            filename = nullptr;
        }
        mscfatfile.close();
    }
    virtual bool isOpen() {
        return mscfatfile.isOpen();
    }
    virtual const char * name() {
        if (!filename) {
            filename = (char *)malloc(MSC_MAX_FILENAME_LEN);
            if (filename) {
                mscfatfile.getName(filename, MSC_MAX_FILENAME_LEN);
            } else {
                static char zeroterm = 0;
                filename = &zeroterm;
            }
        }
        return filename;
    }
    virtual boolean isDirectory(void) {
        return mscfatfile.isDirectory();
    }
    virtual File openNextFile(uint8_t mode = 0) {
        FsFile file = mscfatfile.openNextFile();
        if (file) return File(new MSCFile(file));
        return File();
    }
    virtual void rewindDirectory(void) {
        mscfatfile.rewindDirectory();
    }
    virtual bool getCreateTime(DateTimeFields &tm) {
        uint16_t fat_date, fat_time;
        if (!mscfatfile.getCreateDateTime(&fat_date, &fat_time)) return false;
        if ((fat_date == 0) && (fat_time == 0)) return false;
        tm.sec = FS_SECOND(fat_time);
        tm.min = FS_MINUTE(fat_time);
        tm.hour = FS_HOUR(fat_time);
        tm.mday = FS_DAY(fat_date);
        tm.mon = FS_MONTH(fat_date) - 1;
        tm.year = FS_YEAR(fat_date) - 1900;
        return true;
    }
    virtual bool getModifyTime(DateTimeFields &tm) {
        uint16_t fat_date, fat_time;
        if (!mscfatfile.getModifyDateTime(&fat_date, &fat_time)) return false;
        if ((fat_date == 0) && (fat_time == 0)) return false;
        tm.sec = FS_SECOND(fat_time);
        tm.min = FS_MINUTE(fat_time);
        tm.hour = FS_HOUR(fat_time);
        tm.mday = FS_DAY(fat_date);
        tm.mon = FS_MONTH(fat_date) - 1;
        tm.year = FS_YEAR(fat_date) - 1900;
        return true;
    }
    virtual bool setCreateTime(const DateTimeFields &tm) {
        if (tm.year < 80 || tm.year > 207) return false;
        return mscfatfile.timestamp(T_CREATE, tm.year + 1900, tm.mon + 1,
                                    tm.mday, tm.hour, tm.min, tm.sec);
    }
    virtual bool setModifyTime(const DateTimeFields &tm) {
        if (tm.year < 80 || tm.year > 207) return false;
        return mscfatfile.timestamp(T_WRITE, tm.year + 1900, tm.mon + 1,
                                    tm.mday, tm.hour, tm.min, tm.sec);
    }

private:
    FsFile mscfatfile;
    char *filename;
};

class USBFilesystem : public USBFSBase
{
public:
    USBFilesystem(USBHost &host) : USBFSBase() { init(); }
    USBFilesystem(USBHost *host) : USBFSBase() { init(); }

	void end();
	void init();
	
    virtual bool getVolumeLabel(char *volume_label, size_t cb) { return mscfs.getVolumeLabel(volume_label, cb); }

    operator bool() {
        // use of volatile prevents compiler from optimizing away
        // re-reading the pointer if program repeated checks bool()
        USBDrive *dev = *(USBDrive * volatile *)&device;
        return dev != nullptr;
    }

    // will remove soon, older versions to detect formatted.
    inline bool changed() {return _state_changed == USBFS_STATE_CHANGE_FORMAT;;}
    inline void changed(bool fChanged) {
        if (fChanged) _state_changed = USBFS_STATE_CHANGE_FORMAT;
        else _state_changed &= ~USBFS_STATE_CHANGE_FORMAT;
    }

    File open(const char *filepath, uint8_t mode = FILE_READ) {
        oflag_t flags = O_READ;
        if (mode == FILE_WRITE) { flags = O_RDWR | O_CREAT | O_AT_END; }
        else if (mode == FILE_WRITE_BEGIN) { flags = O_RDWR | O_CREAT; }
        FsFile file = mscfs.open(filepath, flags);
        if (file) return File(new MSCFile(file));
        return File();
    }
    bool exists(const char *filepath) {
        return mscfs.exists(filepath);
    }
    bool mkdir(const char *filepath) {
        return mscfs.mkdir(filepath);
    }
    bool rename(const char *oldfilepath, const char *newfilepath) {
        return mscfs.rename(oldfilepath, newfilepath);
    }
    bool remove(const char *filepath) {
        return mscfs.remove(filepath);
    }
    bool rmdir(const char *filepath) {
        return mscfs.rmdir(filepath);
    }
    uint64_t usedSize() {
        return  (uint64_t)(mscfs.clusterCount() - mscfs.freeClusterCount())
                * (uint64_t)mscfs.bytesPerCluster();
    }
    uint64_t totalSize() {
        return (uint64_t)mscfs.clusterCount() * (uint64_t)mscfs.bytesPerCluster();
    }

    bool format(int type = 0, char progressChar = 0, Print& pr = Serial);

    void printError(Print &p = Serial);
protected:
    virtual bool claimPartition(USBDrive *device, int partition, int voltype, int type, uint32_t firstSector, uint32_t numSectors, uint8_t *guid = nullptr);
    virtual void releasePartition();
    bool check_voltype_guid(int voltype, uint8_t *guid);
    bool changed_ = false;

public:
    FsVolume mscfs;      // SdFat API
    USBDrive *device;
    int partition;
    int partitionType;



};


// do not expose these defines in Arduino sketches or other libraries
#undef MSC_MAX_FILENAME_LEN



#endif
