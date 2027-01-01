//              ---- main.c ----
// this source code (making up part of the library for USB controllers' drivers)
// is copyright 2026-2027 Scott Parlane
// SPDX-License-Identifier: LGPL-3.0-only

// The messages: devmgr's, and those from devices' drivers

#include "stdlib.h"

#include "internal.h"

// Any of the packets that devmgr or a device's driver sends
union packet {
	devmgr_packet header; // (USB's is the same)
	devmgr_driver_find_device found;
	devmgr_device_get_info info;
	devmgr_bus_add_device added;
	devmgr_bus_get_info asked;
	devmgr_bus_connect connect;
	usb_transfer transfer;
	char data[sizeof(usb_transfer) + USB_DATA_MAX];
};

const usbhost_driver *driver;
usbhost_controller *controllers = NULL;
devmgr_bus_ids bus;

void bus_answer(const devmgr_bus_get_info *info){
	devmgr_bus_get_info answer = *info;
	if(!ipc_reply(devmgr_get_cap(), &answer, sizeof(answer), NULL, 0)){
		SAY("FAILURE answering devmgr\n");
	}
}

// ---- Finding controllers ----
static void controller_found(u32 id){
	static u32 count = 0;
	usbhost_controller *c = calloc(1, sizeof(usbhost_controller));
	if(c == NULL || count == MAX_CONTROLLERS){
		SAY("can't have another controller\n");
		free(c);
		return;
	}
	c->device = id;
	c->number = count++;
	c->next = controllers;
	controllers = c;
	if(!devmgr_dev_get_info(id, driver->registers, 0) || !devmgr_dev_get_info(id, devmgr_irq, DEVMGR_IRQ_MESSAGE)){
		SAY("couldn't ask devmgr about a controller\n");
		c->failed = true;
	}
}

static void got_info(const devmgr_device_get_info *ddgi){
	usbhost_controller *c = controllers;
	while(c != NULL && c->device != ddgi->Did){
		c = c->next;
	}
	if(c == NULL || c->ready || c->failed){
		return;
	}
	const u64 value = ddgi->info.start;
	if(ddgi->dit == driver->registers){
		c->base = value;
		c->size = ddgi->info.length;
	}else if(ddgi->dit == devmgr_irq){
		c->irq = value; // (it can work without one)
		if(c->base == 0){
			SAY("can't use controller %u, as it hasn't got an address\n", (unsigned)c->number);
			c->failed = true;
		}else{
			c->failed = !controller_start(c);
		}
	}
}

// ---- Devices ----
// Do something with the interface that has this id (or, if that's 0, this driver). It has the lock then. false: there
// isn't one
typedef void (*interface_func)(usbhost_device *d, usbhost_interface *in, void *param);
static bool with_interface(u32 id, cap_id from, interface_func func, void *param){
	bool found = false;
	for(usbhost_controller *c = controllers; c != NULL && !found; c = c->next){
		if(!c->ready){
			continue;
		}
		pthread_mutex_lock(&c->lock);
		for(u32 a = 1; a < USBHOST_ADDRESSES && !found; a++){
			usbhost_device *d = c->devices[a];
			for(u32 i = 0; d != NULL && !d->gone && i < USBHOST_INTERFACES && !found; i++){
				usbhost_interface *in = &d->interfaces[i];
				if(in->told && ((id != 0) ? in->id == id : in->driver.id == from.id)){
					func(d, in, param);
					found = true;
				}
			}
		}
		pthread_mutex_unlock(&c->lock);
	}
	return found;
}

static void driver_over(usbhost_device *d, usbhost_interface *in, void *param){
	if(param != NULL){
		in->asked = *(const devmgr_bus_get_info *)param;
	}
	in->off = true;
	wake(d->controller);
}

// devmgr wants to know something about a device
static void get_info(usbhost_device *d, usbhost_interface *in, void *param){
	devmgr_bus_get_info *dbgi = param;
	devmgr_bus_get_info_part info = { 0, 0, 0 };
	switch(dbgi->dit){
		case devmgr_vendev:
			info.start = in->about.vendor;
			info.length = in->about.product;
			break;
		case devmgr_class:
			info.start = DEVMGR_CLASS(in->about.class, in->about.subclass, in->about.protocol);
			break;
		case devmgr_off:
			driver_over(d, in, dbgi); // (the answer's when it's stopped)
			return;
		default:
			break; // (it doesn't have any of the others)
	}
	dbgi->info = info;
	bus_answer(dbgi);
}

static void connect(usbhost_device *d, usbhost_interface *in, void *param){
	const cap_id cap = ((const devmgr_bus_connect *)param)->cap;
	if(in->driver.id != 0){ // (it's asked again)
		cap_destroy(in->driver);
	}
	(void)d;
	in->driver = cap;
}

static void answer_about(usbhost_device *d, usbhost_interface *in, void *param){
	(void)d;
	(void)param;
	usb_about about = in->about;
	ipc_reply(in->driver, &about, sizeof(about), NULL, 0); // (it could have gone)
}

static usbhost_endpoint *find_endpoint(usbhost_device *d, const usbhost_interface *in, u8 address){
	if(address == 0){
		return &d->endpoints[0];
	}
	for(u32 i = 0; i < in->about.endpoints; i++){
		if(in->about.endpoint[i].address == address){
			return &d->endpoints[usbhost_number(address)];
		}
	}
	return NULL;
}

// Is this for one of its endpoints to start again ? The controller has to do that at the same time
static bool is_clear(const usb_transfer *t){
	return t->endpoint == 0 && t->request_type == USB_TO_ENDPOINT && t->request == USB_CLEAR_FEATURE && t->value == 0 && t->length == 0;
}

static void transfer(usbhost_device *d, usbhost_interface *in, void *param){
	const usb_transfer *t = param;
	const bool to_device = !(((t->endpoint == 0) ? t->request_type : t->endpoint) & USB_IN);
	usbhost_endpoint *e = find_endpoint(d, in, t->endpoint);
	usb_status status = usb_bad;
	if(is_clear(t) && (e = find_endpoint(d, in, t->index)) != NULL && t->index != 0){
		if(e->state != usbhost_ready || e->clear_from.id != 0){
			transfer_refuse(in->driver, t->tag, usb_busy);
			return;
		}
		e->clear_from = in->driver;
		e->clear_tag = t->tag;
		wake(d->controller);
		return;
	}
	if(e != NULL && t->header.data_length == sizeof(*t) - sizeof(usb_packet) + (to_device ? t->length : 0)){
		status = transfer_start(d, e, in->driver, t, t->data);
	}
	if(status != usb_ok){
		transfer_refuse(in->driver, t->tag, status);
	}else if(t->time != 0){
		wake(d->controller); // (so it knows that this can take too long)
	}
}

// ---- Messages ----
static void from_devmgr(union packet *p, size_t size){
	const u32 type = p->header.type;
	if(size == sizeof(p->found) && type == DEVMGR_DRIVER_FIND_DEVICE){
		controller_found(p->found.Did);
	}else if(size == sizeof(p->info) && type == DEVMGR_DEVICE_GET_INFO){
		got_info(&p->info);
	}else if(size == sizeof(p->added) && type == DEVMGR_BUS_ADD_DEVICE){
		// (it has our ids, so we don't need its)
	}else if(size == sizeof(p->asked) && type == DEVMGR_BUS_GET_INFO){
		if(!with_interface(p->asked.Did, (cap_id){ 0 }, get_info, &p->asked)){
			p->asked.info = (devmgr_bus_get_info_part){ 0, 0, 0 };
			bus_answer(&p->asked); // (it's just gone)
		}
	}else if(size == sizeof(p->connect) && type == DEVMGR_BUS_CONNECT){
		if(!with_interface(p->connect.Did, (cap_id){ 0 }, connect, &p->connect)){
			cap_destroy(p->connect.cap);
		}
	}else{
		SAY("not handling 0x%x atm\n", (unsigned)type);
	}
}

static void from_driver(cap_id from, union packet *p, size_t size){
	const u32 type = p->header.type;
	const bool about = (size == sizeof(p->header) && type == USB_ABOUT);
	const bool is_transfer = (size >= sizeof(p->transfer) && type == USB_TRANSFER && p->header.data_length == size - sizeof(usb_packet));
	if(!about && !is_transfer){
		SAY("not handling 0x%x atm\n", (unsigned)type);
	}else if(!with_interface(0, from, about ? answer_about : transfer, p) && is_transfer){
		transfer_refuse(from, p->transfer.tag, usb_gone);
	}
}

int usbhost_run(const usbhost_driver *which){
	driver = which;
	if(!devmgr_driv_init(driver->name, "USB", "BUS") || !devmgr_bus_make("USB", 0, &bus)
			|| !devmgr_driv_find_class("PCI", driver->class, DEVMGR_CLASS_ALL)){
		SAY("FAILURE telling devmgr about us\n");
		return 1;
	}
	SAY("started\n");
	while(1){
		static union packet p;
		cap_id from = { CAP_ALL };
		const size_t size = ipc_recv(&from, &p, sizeof(p), NULL, 0, true);
		if(size >= sizeof(p.header) && from.id == devmgr_get_cap().id){
			from_devmgr(&p, size);
		}else if(size >= sizeof(p.header)){
			from_driver(from, &p, size);
		}else if(size == 0 && from.id != CAP_ALL && from.id != devmgr_get_cap().id){
			with_interface(0, from, driver_over, NULL);
		}else{
			yield(); // (NPM's doesn't wait)
		}
	}
}
