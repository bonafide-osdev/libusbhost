//              ---- transfer.c ----
// this source code (making up part of the library for USB controllers' drivers)
// is copyright 2026-2027 Scott Parlane
// SPDX-License-Identifier: LGPL-3.0-only

// Sending data to a device's endpoints, and getting it from them

#include "string.h"

#include "internal.h"

#define CONTROL_TIME 5000 // ms (what USB says that a device can take)
#define SETUP_LENGTH 8
#define DATA_AT (SETUP_LENGTH + sizeof(usb_answer)) // (in the buffer. An answer is just before its data)

bool endpoint_open(usbhost_device *d, usbhost_endpoint *e){
	if(!usbhost_memory_get(&e->buffer, DATA_AT + e->max)){
		return false;
	}
	u8 *buffer = e->buffer.at;
	e->setup = buffer;
	e->setup_physical = e->buffer.physical;
	e->data = buffer + DATA_AT;
	e->data_physical = e->buffer.physical + DATA_AT;
	e->exists = driver->open(d, e);
	if(!e->exists){
		usbhost_memory_free(&e->buffer);
	}
	return e->exists;
}

void endpoint_close(usbhost_device *d, usbhost_endpoint *e){
	if(e->exists){
		driver->close(d, e);
		usbhost_memory_free(&e->buffer);
	}
	e->exists = false;
}

usb_status transfer_start(usbhost_device *d, usbhost_endpoint *e, cap_id from, const usb_transfer *t, const void *data){
	if(d->gone){
		return usb_gone;
	}
	if(!e->exists || t->length > e->max){
		return usb_bad;
	}
	if(e->state != usbhost_ready){
		return usb_busy;
	}
	e->from = from;
	e->tag = t->tag;
	e->in = ((t->endpoint == 0) ? t->request_type : t->endpoint) & USB_IN;
	e->length = t->length;
	e->got = 0;
	e->ends = (t->time != 0) ? usbhost_now() + t->time / 10 + 1 : 0;
	if(from.id == 0){
		e->done = false;
	}
	if(!e->in && t->length > 0){
		memcpy(e->data, data, t->length);
	}
	if(t->endpoint == 0){
		const u8 setup[SETUP_LENGTH] = { t->request_type, t->request, t->value, t->value >> 8, t->index, t->index >> 8,
			t->length, t->length >> 8 };
		memcpy(e->setup, setup, sizeof(setup));
	}
	if(!driver->begin(d, e)){
		return usb_bad;
	}
	e->state = usbhost_running;
	if(!d->controller->has_irq){
		wake(d->controller); // (it has to look for when it's done)
	}
	return usb_ok;
}

void transfer_over(usbhost_endpoint *e, usb_status status){
	const u32 length = (status == usb_ok && e->got <= e->length) ? e->got : 0;
	const size_t size = sizeof(usb_answer) + (e->in ? length : 0);
	usb_answer *answer = (usb_answer *)(e->data - sizeof(usb_answer));
	e->state = usbhost_ready;
	*answer = (usb_answer){
		.header = { USB_TRANSFER, size - sizeof(usb_packet) },
		.tag = e->tag,
		.status = status,
		.length = length,
	};
	if(e->from.id != 0){
		ipc_reply(e->from, answer, size, NULL, 0); // (if that doesn't work, we'll hear that it's gone)
	}else{
		e->result = status;
		e->done = true;
	}
}

static bool look_at(usbhost_device *d, usbhost_endpoint *e){
	usb_status status = usb_ok;
	u32 got = 0;
	if(!e->exists || e->state != usbhost_running || !driver->finished(d, e, &status, &got)){
		return false;
	}
	if(status == usb_ok){
		const bool ours = (e->from.id == 0);
		e->got = got;
		transfer_over(e, usb_ok);
		if(ours){
			wake(d->controller);
		}
	}else{
		e->state = usbhost_broken;
		e->status = status;
		wake(d->controller);
	}
	return true;
}

bool transfers_finished(usbhost_controller *c){
	bool any = false;
	for(u32 a = 0; a < USBHOST_ADDRESSES; a++){
		usbhost_device *d = (a == 0) ? c->fresh : c->devices[a];
		for(u32 i = 0; d != NULL && i < 32; i++){
			any = look_at(d, &d->endpoints[i]) || any;
		}
	}
	return any;
}

void transfer_refuse(cap_id from, u32 tag, usb_status status){
	usb_answer answer = {
		.header = { USB_TRANSFER, sizeof(answer) - sizeof(usb_packet) },
		.tag = tag,
		.status = status,
	};
	ipc_reply(from, &answer, sizeof(answer), NULL, 0);
}

void transfer_drop(usbhost_endpoint *e){
	if(e->state == usbhost_running){
		e->state = usbhost_late;
		e->status = usb_gone;
	}
	e->from.id = 0;
}

static void look_after(usbhost_device *d, usbhost_endpoint *e);

// Tell the device that an endpoint works again. (Its driver could be using endpoint 0)
static usb_status clear_halt(usbhost_device *d, usbhost_endpoint *e){
	usb_status status = usb_busy;
	for(int tries = 0; tries < 50 && status == usb_busy; tries++){
		status = control(d, USB_TO_ENDPOINT, USB_CLEAR_FEATURE, 0, e->address, NULL, NULL);
		if(status == usb_busy){
			wait_for(d->controller, 20);
			look_after(d, &d->endpoints[0]);
		}
	}
	if(status == usb_ok){
		e->toggle = false; // (the device starts again too)
	}
	return status;
}

static void look_after(usbhost_device *d, usbhost_endpoint *e){
	look_at(d, e); // (it could have finished by now)
	if(e->state == usbhost_running && e->ends != 0 && usbhost_now() > e->ends){
		e->state = usbhost_late;
		e->status = usb_timed_out;
	}
	const bool broken = (e->state == usbhost_broken);
	if(!broken && e->state != usbhost_late){
		return;
	}
	const usb_status status = e->status;
	driver->stop(d, e);
	if(broken && e != &d->endpoints[0] && !d->gone){
		clear_halt(d, e);
	}
	transfer_over(e, status);
}

// Its driver asked for it to start again, so what each side expects next is the same
static void start_again(usbhost_device *d, usbhost_endpoint *e){
	const usb_status status = clear_halt(d, e);
	if(e->clear_from.id != 0){
		transfer_refuse(e->clear_from, e->clear_tag, status);
	}
	e->clear_from.id = 0;
}

void transfers_look_after(usbhost_device *d){
	for(u32 i = 0; i < 32; i++){
		if(d->endpoints[i].exists && d->endpoints[i].state != usbhost_ready){
			look_after(d, &d->endpoints[i]);
		}
		if(d->endpoints[i].exists && d->endpoints[i].clear_from.id != 0){
			start_again(d, &d->endpoints[i]);
		}
	}
}

bool transfers_need_looks(const usbhost_controller *c){
	for(u32 a = 1; !c->has_irq && a < USBHOST_ADDRESSES; a++){
		const usbhost_device *d = c->devices[a];
		for(u32 i = 0; d != NULL && i < 32; i++){
			if(d->endpoints[i].state == usbhost_running && d->endpoints[i].type == usb_bulk){
				return true;
			}
		}
	}
	return false;
}

u32 transfers_next_look(const usbhost_controller *c){
	u32 next = 250; // (when its ports are looked at)
	for(u32 a = 1; a < USBHOST_ADDRESSES; a++){
		const usbhost_device *d = c->devices[a];
		for(u32 i = 0; d != NULL && i < 32; i++){
			if(d->endpoints[i].state != usbhost_running){
				continue;
			}
			// (a keyboard only says what's pressed now, so if it's not asked often enough, a key that's pressed
			// twice is pressed once)
			if(!c->has_irq || (c->unsure && d->endpoints[i].type == usb_interrupt)){
				return 10;
			}
			if(d->endpoints[i].ends != 0){
				next = 50;
			}
		}
	}
	return next;
}

usb_status control(usbhost_device *d, u8 request_type, u8 request, u16 value, u16 index, void *data, u32 *length){
	usbhost_endpoint *e = &d->endpoints[0];
	const usb_transfer t = {
		.time = CONTROL_TIME,
		.request_type = request_type,
		.request = request,
		.value = value,
		.index = index,
		.length = (length != NULL) ? *length : 0,
	};
	const usb_status started = transfer_start(d, e, (cap_id){ 0 }, &t, data);
	if(started != usb_ok){
		return started;
	}
	while(!e->done){
		look_after(d, e);
		if(!e->done){
			wait_for(d->controller, 10);
		}
	}
	if(e->result == usb_ok && length != NULL){
		*length = e->got;
		if(e->in){
			memcpy(data, e->data, *length);
		}
	}
	d->last_request = request;
	d->last_status = e->result;
	return e->result;
}
