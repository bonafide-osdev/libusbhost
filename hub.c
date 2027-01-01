//              ---- hub.c ----
// this source code (making up part of the library for USB controllers' drivers)
// is copyright 2026-2027 Scott Parlane
// SPDX-License-Identifier: LGPL-3.0-only

// Ports: the controller's own, and those of hubs. Has something been plugged in, or unplugged ?

#include "stdlib.h"

#include "internal.h"

#define RESET_TIME 800

// ---- Hubs ----
#define HUB_DESCRIPTOR 0x29
#define PORT_STATUS_CONNECTED 0x1
#define PORT_STATUS_ENABLED 0x2
#define PORT_STATUS_LOW 0x200
#define PORT_STATUS_HIGH 0x400
#define FEATURE_RESET 4
#define FEATURE_POWER 8
// What's changed (in the top half of the status), and the features that clear each
#define CHANGED_CONNECTION 0x1
#define CHANGED_RESET 0x10
static const u8 clear_features[] = { 16, 17, 18, 19, 20 };

#define FROM_PORT (USB_IN | USB_CLASS | USB_TO_OTHER)
#define TO_PORT (USB_CLASS | USB_TO_OTHER)
#define FROM_HUB (USB_IN | USB_CLASS | USB_TO_DEVICE)

static usbhost_endpoint *changes_endpoint(usbhost_device *d){
	const usb_about *about = &d->interfaces[0].about;
	return (about->endpoints > 0) ? &d->endpoints[usbhost_number(about->endpoint[0].address)] : NULL;
}

// It says when something changes
static void listen(usbhost_device *d){
	usbhost_endpoint *e = changes_endpoint(d);
	const usb_transfer t = { .endpoint = e->address, .length = d->hub->ports / 8 + 1 };
	d->hub->failed = (transfer_start(d, e, (cap_id){ 0 }, &t, NULL) != usb_ok);
}

bool hub_start(usbhost_device *d){
	u8 about[16];
	u32 length = sizeof(about);
	if(changes_endpoint(d) == NULL
			|| control(d, FROM_HUB, USB_GET_DESCRIPTOR, HUB_DESCRIPTOR << 8, 0, about, &length) != usb_ok
			|| length < 7 || (d->hub = calloc(1, sizeof(usbhost_hub))) == NULL){
		return false;
	}
	d->hub->ports = (about[2] < MAX_HUB_PORTS) ? about[2] : MAX_HUB_PORTS;
	for(u32 port = 1; port <= d->hub->ports; port++){
		control(d, TO_PORT, USB_SET_FEATURE, FEATURE_POWER, port, NULL, NULL);
	}
	SAY("it's a hub, with %u ports\n", (unsigned)d->hub->ports);
	usbhost_wait(d->controller, about[5] * 2 + SETTLE_TIME); // (until they have power)
	d->hub->changed = (2u << d->hub->ports) - 2; // (so they're all looked at)
	listen(d);
	wake(d->controller);
	return true;
}

static bool port_status(usbhost_device *d, u32 port, u32 *status){
	u8 data[4];
	u32 length = sizeof(data);
	if(control(d, FROM_PORT, USB_GET_STATUS, 0, port, data, &length) != usb_ok || length != sizeof(data)){
		return false;
	}
	*status = data[0] | data[1] << 8 | data[2] << 16 | (u32)data[3] << 24;
	return true;
}

static void clear_changes(usbhost_device *d, u32 port, u32 changed){
	for(u32 i = 0; i < sizeof(clear_features); i++){
		if(changed & (1u << i)){
			control(d, TO_PORT, USB_CLEAR_FEATURE, clear_features[i], port, NULL, NULL);
		}
	}
}

// Returns its speed (0: it didn't work)
static u32 reset_hub_port(usbhost_device *d, u32 port){
	const u64 end = usbhost_now() + RESET_TIME / 10;
	u32 status = 0;
	if(control(d, TO_PORT, USB_SET_FEATURE, FEATURE_RESET, port, NULL, NULL) != usb_ok){
		return 0;
	}
	do{
		usbhost_wait(d->controller, 20);
		if(!port_status(d, port, &status) || usbhost_now() > end){
			return 0;
		}
	}while(!(status >> 16 & CHANGED_RESET));
	clear_changes(d, port, status >> 16);
	if(!(status & PORT_STATUS_ENABLED)){
		return 0;
	}
	return (status & PORT_STATUS_LOW) ? usb_low : (status & PORT_STATUS_HIGH) ? usb_high : usb_full;
}

static void look_at_hub_port(usbhost_device *d, u32 port){
	usbhost_controller *c = d->controller;
	usbhost_device *there = device_at(c, d, port);
	u32 status;
	if(!port_status(d, port, &status)){
		return;
	}
	clear_changes(d, port, status >> 16);
	if(there != NULL && (!(status & PORT_STATUS_CONNECTED) || (status >> 16 & CHANGED_CONNECTION))){
		device_remove(there);
		there = NULL;
	}
	if(there != NULL || !(status & PORT_STATUS_CONNECTED)){
		return;
	}
	usbhost_wait(c, SETTLE_TIME);
	for(int tries = 0; tries < TRIES; tries++){
		const u32 speed = reset_hub_port(d, port);
		if(speed != 0 && device_add(c, d, port, speed)){
			return;
		}
		if(!port_status(d, port, &status) || !(status & PORT_STATUS_CONNECTED)){
			return; // (it's gone)
		}
	}
	SAY("a hub's port %u doesn't work\n", (unsigned)port);
}

void hub_look(usbhost_device *d){
	usbhost_hub *h = d->hub;
	usbhost_endpoint *e = changes_endpoint(d);
	if(e->done && !h->failed){
		e->done = false;
		if(e->result == usb_ok){
			const u8 *data = e->data;
			for(u32 i = 0; i < e->got && i < sizeof(h->changed); i++){
				h->changed |= (u32)data[i] << (i * 8);
			}
		}
		listen(d);
	}
	for(u32 port = 1; port <= h->ports; port++){
		if(h->changed & (1u << port)){
			h->changed &= ~(1u << port);
			look_at_hub_port(d, port);
		}
	}
	h->changed = 0; // (0 is its own power)
}

// ---- The controller's ----
static void look_at_port(usbhost_controller *c, u32 port){
	usbhost_device *there = device_at(c, NULL, port);
	const u32 status = driver->port_status(c, port);
	if(there != NULL && status != USBHOST_CONNECTED){
		device_remove(there);
		there = NULL;
	}
	if(there != NULL || !(status & USBHOST_CONNECTED)){
		return;
	}
	usbhost_wait(c, SETTLE_TIME);
	for(int tries = 0; tries < TRIES; tries++){
		const u32 speed = driver->port_reset(c, port);
		if(speed != 0 && device_add(c, NULL, port, speed)){
			return;
		}
		if(!(driver->port_status(c, port) & USBHOST_CONNECTED)){
			return; // (it's gone, or it's another controller's)
		}
	}
	SAY("controller %u's port %u doesn't work\n", (unsigned)c->number, (unsigned)port);
	c->given_up |= 1u << port;
}

// (Not all of them have an interrupt for this, so it's done now and then)
void root_look(usbhost_controller *c){
	for(u32 port = 1; port <= c->ports; port++){
		if(c->given_up & (1u << port)){
			if(driver->port_status(c, port) == USBHOST_CONNECTED){
				continue; // (it's still the same thing)
			}
			c->given_up &= ~(1u << port);
		}
		look_at_port(c, port);
	}
}
