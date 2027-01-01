//              ---- internal.h ----
// this source code (making up part of the library for USB controllers' drivers)
// is copyright 2027 Scott Parlane
// SPDX-License-Identifier: LGPL-3.0-only

#ifndef usbhost_internal_h
#define usbhost_internal_h

#include "stdio.h"
#include "sys/os.h"
#include "usb/host.h"

#define MAX_CONTROLLERS 8
#define MAX_PORTS 31 // (on the controller. See DEVICE_ID)
#define MAX_DEPTH 5 // how many hubs there can be between a device and the controller
#define MAX_HUB_PORTS 15
#define TRIES 3 // how often to reset something that doesn't answer
#define SETTLE_TIME 100 // ms, from when something's plugged in until it's really there

extern const usbhost_driver *driver;
extern usbhost_controller *controllers;
extern devmgr_bus_ids bus;

// A message that starts with the driver's name
#define SAY(format, ...) printf("%s: " format, driver->name, ##__VA_ARGS__)

// Everything here is for whoever has the controller's lock, but for controller_start and refuse

// ---- main.c ----
void bus_answer(const devmgr_bus_get_info *info);

// ---- controller.c ----
bool controller_start(usbhost_controller *c); // (base, size and irq are set)
void wake(usbhost_controller *c);
// Let go of the lock until something's happened, or this much time has gone
void wait_for(usbhost_controller *c, u32 ms);

// ---- transfer.c ----
bool endpoint_open(usbhost_device *d, usbhost_endpoint *e); // (its address, type, packet and max are set)
void endpoint_close(usbhost_device *d, usbhost_endpoint *e);
// Start one. If it's not usb_ok, there won't be an answer. from is 0 for one of ours
usb_status transfer_start(usbhost_device *d, usbhost_endpoint *e, cap_id from, const usb_transfer *t, const void *data);
// It's finished, however that went: tell whoever asked
void transfer_over(usbhost_endpoint *e, usb_status status);
void transfer_refuse(cap_id from, u32 tag, usb_status status); // (when it hasn't been started)
void transfer_drop(usbhost_endpoint *e); // nobody wants what this endpoint's doing. (The worker stops it)
bool transfers_finished(usbhost_controller *c); // tell whoever's waiting about those that have. Were there any ?
// For the worker: make one that stopped work again, or stop it. Those that have taken too long are found first
void transfers_look_after(usbhost_device *d);
bool transfers_need_looks(const usbhost_controller *c); // is there data on the way, and no interrupt to say when ?
// How soon the worker should look again, in ms
u32 transfers_next_look(const usbhost_controller *c);
// Do one on endpoint 0, and wait. (Only for the worker)
usb_status control(usbhost_device *d, u8 request_type, u8 request, u16 value, u16 index, void *data, u32 *length);

// ---- device.c ----
// Something's been plugged in here, and it's been reset. false: it didn't work, so that could be tried again
bool device_add(usbhost_controller *c, usbhost_device *parent, u32 port, u32 speed);
// It's been unplugged, and so has whatever it's a hub for
void device_remove(usbhost_device *d);
usbhost_device *device_at(const usbhost_controller *c, const usbhost_device *parent, u32 port);
void interfaces_look_after(usbhost_device *d); // (those whose driver has ended)

// ---- hub.c ----
bool hub_start(usbhost_device *d);
void hub_look(usbhost_device *d);
void root_look(usbhost_controller *c);

#endif
