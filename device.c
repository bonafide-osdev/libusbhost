//              ---- device.c ----
// this source code (making up part of the library for USB controllers' drivers)
// is copyright 2026-2027 Scott Parlane
// SPDX-License-Identifier: LGPL-3.0-only

// Finding out what a device is, and telling devmgr

#include "stdlib.h"
#include "string.h"

#include "internal.h"

#define DESCRIPTORS_MAX 4096
#define SET_ADDRESS 5

// Our ids (for devmgr) say where a device is, so it has the same one if we're started again
#define DEVICE_ID(controller, root_port, route, interface) \
	((route) | (root_port) << 20 | (controller) << 25 | (u32)(interface) << 28)

const usbhost_device *usbhost_fast_hub(const usbhost_device *d, u32 *port){
	if(d->speed == usb_high){
		return NULL;
	}
	while(d->parent != NULL && d->parent->speed != usb_high){
		d = d->parent;
	}
	*port = d->port;
	return d->parent;
}

// ---- What it says that it is ----
static usb_status get_descriptor(usbhost_device *d, u8 type, u8 *data, u32 length, u32 *got){
	*got = length;
	return control(d, USB_IN | USB_STANDARD | USB_TO_DEVICE, USB_GET_DESCRIPTOR, type << 8, 0, data, got);
}

// A full speed device's first packets can be bigger than 8, but only it knows
static bool fix_packet(usbhost_device *d, u32 packet){
	if(packet != 8 && packet != 16 && packet != 32 && packet != 64){
		return false;
	}
	d->endpoints[0].packet = packet;
	return true;
}

// How often it should be asked, in ms
static u32 interval_of(const usbhost_device *d, u32 interval){
	if(d->speed != usb_high){
		return (interval < 1) ? 1 : interval;
	}
	// (it's 2 to the power of one less than that, in 125 us)
	return (interval < 4) ? 1 : (interval > 11) ? 128 : 1u << (interval - 4);
}

static bool add_endpoint(usbhost_device *d, usbhost_interface *i, const u8 *descriptor){
	const u8 address = descriptor[2] & 0x8F;
	const u32 type = descriptor[3] & 3, size = descriptor[4] | descriptor[5] << 8, packet = size & 0x7FF;
	usbhost_endpoint *e = &d->endpoints[usbhost_number(address)];
	if((type != usb_bulk && type != usb_interrupt) || i->about.endpoints == USB_ENDPOINTS || (address & 0xF) == 0
			|| packet == 0 || e->exists){
		return true; // (we can't use it, but the rest could be fine)
	}
	*e = (usbhost_endpoint){ .address = address, .type = type, .packet = packet, .at_once = 1,
		.max = (type == usb_bulk) ? USB_DATA_MAX : USBHOST_PAGE / 2 };
	if(type == usb_interrupt){
		e->interval = interval_of(d, descriptor[6]);
		e->at_once += (d->speed == usb_high) ? (size >> 11 & 3) % 3 : 0;
	}
	if(!endpoint_open(d, e)){
		return false;
	}
	i->about.endpoint[i->about.endpoints++] = (usb_endpoint){ .address = address, .type = type, .packet = packet };
	return true;
}

// What's in its configuration ?
static bool look_at_configuration(usbhost_device *d, const u8 *data, u32 length, const usb_about *about){
	usbhost_interface *i = NULL;
	u32 count = 0;
	for(u32 at = 0; at + 2 <= length; at += data[at]){
		const u8 *descriptor = &data[at];
		if(descriptor[0] < 2 || at + descriptor[0] > length){
			SAY("a device's descriptors don't make sense\n");
			return false;
		}
		if(descriptor[1] == USB_DESCRIPTOR_INTERFACE && descriptor[0] >= 9){
			i = NULL;
			if(descriptor[3] == 0 && count < USBHOST_INTERFACES){ // (we don't use the alternatives)
				i = &d->interfaces[count++];
				i->about = *about;
				i->about.number = descriptor[2];
				i->about.class = descriptor[5];
				i->about.subclass = descriptor[6];
				i->about.protocol = descriptor[7];
			}
		}else if(descriptor[1] == USB_DESCRIPTOR_ENDPOINT && descriptor[0] >= 7 && i != NULL){
			if(!add_endpoint(d, i, descriptor)){
				return false;
			}
		}
	}
	return count > 0;
}

static bool configure(usbhost_device *d, const usb_about *about, u8 *data){
	u32 length;
	if(get_descriptor(d, USB_DESCRIPTOR_CONFIGURATION, data, 9, &length) != usb_ok || length < 9){
		return false;
	}
	const u32 total = data[2] | data[3] << 8;
	if(get_descriptor(d, USB_DESCRIPTOR_CONFIGURATION, data, (total < DESCRIPTORS_MAX) ? total : DESCRIPTORS_MAX, &length) != usb_ok
			|| length < 9 || !look_at_configuration(d, data, length, about)){
		return false;
	}
	return control(d, USB_STANDARD | USB_TO_DEVICE, USB_SET_CONFIGURATION, data[5], 0, NULL, NULL) == usb_ok;
}

static void tell_devmgr(usbhost_device *d){
	for(u32 i = 0; i < USBHOST_INTERFACES; i++){
		usbhost_interface *in = &d->interfaces[i];
		if(in->about.speed == 0){
			continue; // (there isn't one)
		}
		in->id = DEVICE_ID(d->controller->number, d->root_port, d->route, i);
		in->told = devmgr_bus_new_device(&bus, in->id, DEVICE_CONNECTED | DEVICE_ACTIVE);
	}
}

static bool find_out(usbhost_device *d){
	const usbhost_controller *c = d->controller;
	u8 *data = malloc(DESCRIPTORS_MAX);
	u32 length;
	bool ok = false;
	if(data == NULL){
		return false;
	}
	if(get_descriptor(d, USB_DESCRIPTOR_DEVICE, data, 8, &length) == usb_ok && length == 8 && fix_packet(d, data[7])
			&& get_descriptor(d, USB_DESCRIPTOR_DEVICE, data, 18, &length) == usb_ok && length == 18){
		const u8 class = data[4];
		const usb_about about = {
			.header = { USB_ABOUT, sizeof(about) - sizeof(usb_packet) },
			.vendor = data[8] | data[9] << 8,
			.product = data[10] | data[11] << 8,
			.version = data[12] | data[13] << 8,
			.speed = d->speed,
		};
		ok = configure(d, &about, data);
		if(ok){
			SAY("controller %u's port %u (route 0x%x) has %x from %x, speed %u, class %u\n", (unsigned)c->number,
				(unsigned)d->root_port, (unsigned)d->route, about.product, about.vendor, (unsigned)d->speed, d->interfaces[0].about.class);
			if(class == USB_CLASS_HUB || d->interfaces[0].about.class == USB_CLASS_HUB){
				ok = hub_start(d);
			}else{
				tell_devmgr(d);
			}
		}
	}
	free(data);
	return ok;
}

// It answers address 0 until it's told another
static bool give_address(usbhost_device *d){
	usbhost_controller *c = d->controller;
	usbhost_endpoint *e = &d->endpoints[0];
	u8 address = 1;
	while(address < USBHOST_ADDRESSES && c->devices[address] != NULL){
		address++;
	}
	*e = (usbhost_endpoint){ .type = usb_control, .packet = (d->speed == usb_high) ? 64 : 8, .at_once = 1, .max = USB_DATA_MAX };
	if(address == USBHOST_ADDRESSES || !endpoint_open(d, e)
			|| control(d, USB_STANDARD | USB_TO_DEVICE, SET_ADDRESS, address, 0, NULL, NULL) != usb_ok){
		return false;
	}
	d->address = address;
	c->devices[address] = d;
	c->fresh = NULL;
	usbhost_wait(c, 10); // (it can take a moment to use it)
	return true;
}

bool device_add(usbhost_controller *c, usbhost_device *parent, u32 port, u32 speed){
	const u32 depth = (parent != NULL) ? parent->depth + 1 : 0;
	if(depth > MAX_DEPTH || (parent != NULL && port > MAX_HUB_PORTS)){
		SAY("there are too many hubs\n");
		return true; // (trying again won't help)
	}
	usbhost_device *d = calloc(1, sizeof(usbhost_device));
	if(d == NULL){
		SAY("no memory for a device\n");
		return true;
	}
	*d = (usbhost_device){ .controller = c, .parent = parent, .port = port, .speed = speed, .depth = depth, .root_port = port };
	if(parent != NULL){
		d->root_port = parent->root_port;
		d->route = parent->route | port << (4 * parent->depth);
	}
	c->fresh = d;
	if(give_address(d) && find_out(d)){
		return true;
	}
	SAY("controller %u's port %u (route 0x%x) has something that doesn't work (speed %u, request %u: status %u)\n",
		(unsigned)c->number, (unsigned)d->root_port, (unsigned)d->route, d->speed, d->last_request, (unsigned)d->last_status);
	device_remove(d);
	return false;
}

usbhost_device *device_at(const usbhost_controller *c, const usbhost_device *parent, u32 port){
	for(u32 a = 1; a < USBHOST_ADDRESSES; a++){
		usbhost_device *d = c->devices[a];
		if(d != NULL && d->parent == parent && d->port == port){
			return d;
		}
	}
	return NULL;
}

static void close_driver(usbhost_interface *in){
	if(in->driver.id != 0){
		cap_destroy(in->driver);
	}
	in->driver.id = 0;
	in->off = false;
	if(in->asked.header.type != 0){
		bus_answer(&in->asked);
	}
	in->asked.header.type = 0;
}

void device_remove(usbhost_device *d){
	usbhost_controller *c = d->controller;
	d->gone = true;
	for(u32 a = 1; a < USBHOST_ADDRESSES; a++){
		if(c->devices[a] != NULL && c->devices[a]->parent == d){
			device_remove(c->devices[a]);
		}
	}
	for(u32 i = 0; i < 32; i++){
		usbhost_endpoint *e = &d->endpoints[i];
		if(e->clear_from.id != 0){
			transfer_refuse(e->clear_from, e->clear_tag, usb_gone);
		}
		if(e->exists && e->state != usbhost_ready){
			e->state = usbhost_late; // (so nothing else finishes it, while this waits)
			driver->stop(d, e);
			transfer_over(e, usb_gone);
		}
	}
	for(u32 i = 0; i < USBHOST_INTERFACES; i++){
		usbhost_interface *in = &d->interfaces[i];
		if(in->told){
			devmgr_bus_device_gone(&bus, in->id);
		}
		close_driver(in);
	}
	for(u32 i = 0; i < 32; i++){
		endpoint_close(d, &d->endpoints[i]);
	}
	if(d->address != 0){
		c->devices[d->address] = NULL;
	}else{
		c->fresh = NULL;
	}
	free(d->hub);
	free(d);
}

// It's stopped once none of its endpoints has a transfer, and nor does endpoint 0 (from it)
static bool stop(usbhost_device *d, const usbhost_interface *in){
	bool stopped = true;
	for(u32 i = 0; i < 32; i++){
		usbhost_endpoint *e = &d->endpoints[i];
		bool ours = (i == 0 && e->from.id == in->driver.id);
		for(u32 k = 0; k < in->about.endpoints; k++){
			ours = ours || e->address == in->about.endpoint[k].address;
		}
		if(e->exists && ours && e->state != usbhost_ready){
			stopped = false;
			transfer_drop(e);
		}
		if(ours){
			e->clear_from.id = 0;
		}
	}
	return stopped;
}

void interfaces_look_after(usbhost_device *d){
	for(u32 i = 0; i < USBHOST_INTERFACES; i++){
		usbhost_interface *in = &d->interfaces[i];
		if(in->off){
			if(!stop(d, in)){
				transfers_look_after(d);
			}
			close_driver(in);
		}
	}
}
