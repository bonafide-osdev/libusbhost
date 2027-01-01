//              ---- controller.c ----
// this source code (making up part of the library for USB controllers' drivers)
// is copyright 2026-2027 Scott Parlane
// SPDX-License-Identifier: LGPL-3.0-only

// Starting a controller, and its two threads: one for its interrupts, and the worker, which does all that has to wait
// for something

#include "stdlib.h"
#include <time.h>
#include <sys/time.h>
#include "extra/threads.h"

#include "internal.h"

#define THREAD_STACK 0x4000
#define MISSED_MAX 5 // if this many transfers finish without an interrupt, there aren't any

u64 usbhost_now(void){
	u64 time = 0;
	get_time(&time);
	return time;
}

void wake(usbhost_controller *c){
	c->work = true;
	pthread_cond_broadcast(&c->happened);
}

void wait_for(usbhost_controller *c, u32 ms){
	struct timeval time;
	gettimeofday(&time, NULL);
	const u64 us = time.tv_usec + (u64)ms * 1000;
	const struct timespec until = { .tv_sec = time.tv_sec + us / 1000000, .tv_nsec = us % 1000000 * 1000 };
	pthread_cond_timedwait(&c->happened, &c->lock, &until);
}

void usbhost_wait(usbhost_controller *c, u32 ms){
	pthread_mutex_unlock(&c->lock);
	thread_sleep(ms);
	pthread_mutex_lock(&c->lock);
}

static void interrupts(void *param){
	usbhost_controller *c = param;
	while(wait_irq(c->irq)){
		pthread_mutex_lock(&c->lock);
		if(driver->interrupted(c) && transfers_finished(c)){
			c->has_irq = true;
			c->missed = 0;
		}
		pthread_mutex_unlock(&c->lock);
	}
	SAY("FAILURE, can't wait for IRQ %u\n", c->irq);
}

// Some PCs don't send this sort of controller's interrupts to where the BIOS says that they do. Then the worker has to
// look for what's finished
static void look(usbhost_controller *c){
	if(!transfers_finished(c) || !c->has_irq){
		return;
	}
	c->unsure = true;
	if(++c->missed == MISSED_MAX){
		SAY("controller %u's interrupts don't come\n", (unsigned)c->number);
		c->has_irq = false;
		c->missed = 0;
	}
}

// Without interrupts, waiting for a clock tick after each part of a big file would be slow. So look all the time, for
// about as long as one takes
static void look_often(usbhost_controller *c){
	const u64 end = usbhost_now() + 2;
	while(!c->work && transfers_need_looks(c) && usbhost_now() < end){
		pthread_mutex_unlock(&c->lock);
		yield();
		pthread_mutex_lock(&c->lock);
		transfers_finished(c);
	}
}

// Once every controller has looked at its ports, anything that was there before we were started again and isn't now
// has been unplugged
static void looked(usbhost_controller *me){
	bool all = true;
	me->looked = true;
	for(const usbhost_controller *c = controllers; c != NULL; c = c->next){
		all = all && (c->looked || c->failed);
	}
	if(all){
		SAY("finished looking\n");
		devmgr_bus_device_gone(&bus, DEVMGR_REST);
	}
}

static void worker(void *param){
	usbhost_controller *c = param;
	pthread_mutex_lock(&c->lock);
	while(1){
		c->work = false;
		look(c);
		if(driver->broken(c)){
			SAY("controller %u has stopped working\n", (unsigned)c->number);
			abort(); // (then we're started again, and that resets it)
		}
		root_look(c);
		for(u32 a = 1; a < USBHOST_ADDRESSES; a++){
			if(c->devices[a] != NULL){
				transfers_look_after(c->devices[a]);
				interfaces_look_after(c->devices[a]);
			}
			if(c->devices[a] != NULL && c->devices[a]->hub != NULL){
				hub_look(c->devices[a]); // (this can't remove the hub itself)
			}
		}
		if(!c->work && !c->looked){
			looked(c);
		}
		if(!c->work && transfers_need_looks(c)){
			look_often(c);
		}
		if(!c->work){
			wait_for(c, transfers_next_look(c));
		}
	}
}

bool controller_start(usbhost_controller *c){
	pthread_mutex_init(&c->lock, NULL);
	pthread_cond_init(&c->happened, NULL);
	if(!driver->start(c)){
		SAY("FAILURE starting controller %u\n", (unsigned)c->number);
		return false;
	}
	c->ports = (c->ports < MAX_PORTS) ? c->ports : MAX_PORTS;
	SAY("controller %u has %u ports, and IRQ %u\n", (unsigned)c->number, (unsigned)c->ports, c->irq);
	if(c->irq != 0 && create_thread(interrupts, c, THREAD_STACK).id == CAP_ALL){
		SAY("FAILURE making a thread\n");
		return false;
	}
	pthread_mutex_lock(&c->lock);
	c->ready = true;
	pthread_mutex_unlock(&c->lock);
	if(create_thread(worker, c, THREAD_STACK).id == CAP_ALL){
		SAY("FAILURE making a thread\n");
		return false;
	}
	return true;
}
