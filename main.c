//              ---- main.c ----
// this source code (making up part of the ehci driver)
// is copyright 2027 Scott Parlane
// SPDX-License-Identifier: GPL-3.0-only

// Controllers that have EHCI, and their ports. (libusbhost has what isn't only for these)

#include "stdlib.h"

#include "ehci.h"

// Change these bits. (What says that something's changed is left alone, unless it's in put)
static void port_change(const struct ehci *h, u32 port, u32 clear, u32 put){
	set(h, PORT(port), (get(h, PORT(port)) & ~(PORT_CHANGES | clear)) | put);
}

static bool wait_for(const struct ehci *h, u32 which, u32 bits, u32 value){
	for(int tries = 0; (get(h, which) & bits) != value; tries++){
		if(tries == 50){
			return false;
		}
		thread_sleep(10);
	}
	return true;
}

static bool start(usbhost_controller *c){
	struct ehci *h = calloc(1, sizeof(struct ehci));
	if(h == NULL){
		return false;
	}
	c->hardware = h;
	// (they don't have to start a page)
	const u32 offset = c->base & (USBHOST_PAGE - 1);
	volatile u8 *mapped = palloc(c->base - offset, (offset + c->size + USBHOST_PAGE - 1) & ~(size_t)(USBHOST_PAGE - 1));
	if(mapped == NULL){
		return false;
	}
	h->capability = mapped + offset;
	h->operational = h->capability + (*(volatile u32 *)(h->capability + CAP_LENGTH) & 0xFF);
	const u32 structure = *(volatile u32 *)(h->capability + CAP_STRUCTURE);
	printf("EHCI: resetting controller %u\n", (unsigned)c->number);
	set(h, INTERRUPTS, 0);
	set(h, COMMAND, get(h, COMMAND) & ~(COMMAND_RUN | COMMAND_PERIODIC | COMMAND_ASYNC));
	if(!wait_for(h, STATUS, STATUS_HALTED, STATUS_HALTED)){
		printf("EHCI: controller %u doesn't stop\n", (unsigned)c->number);
	}
	set(h, COMMAND, COMMAND_RESET);
	if(!wait_for(h, COMMAND, COMMAND_RESET, 0)){
		printf("EHCI: controller %u can't be reset\n", (unsigned)c->number);
		return false;
	}
	devmgr_dev_was_reset(c->device);
	if(!queues_make(h)){
		return false;
	}
	if(*(volatile u32 *)(h->capability + CAP_ABILITIES) & ABILITY_64){
		set(h, TOP_HALF, 0);
	}
	set(h, PERIODIC_LIST, h->frames.physical);
	set(h, ASYNC_LIST, h->async.physical);
	set(h, STATUS, STATUS_CLEAR);
	set(h, INTERRUPTS, STATUS_DONE | STATUS_ERROR | STATUS_HOST_ERROR);
	set(h, COMMAND, COMMAND_RUN | COMMAND_PERIODIC | COMMAND_ASYNC | COMMAND_SOON);
	set(h, CONFIGURED, 1);
	c->ports = STRUCTURE_PORTS(structure);
	for(u32 port = 1; port <= c->ports && (structure & STRUCTURE_POWER); port++){
		port_change(h, port, 0, PORT_POWER);
	}
	thread_sleep(50); // (until they have it)
	printf("EHCI: controller %u has %u others for slower devices\n", (unsigned)c->number, (unsigned)STRUCTURE_COMPANIONS(structure));
	return true;
}

static u32 port_status(usbhost_controller *c, u32 port){
	const struct ehci *h = c->hardware;
	const u32 status = get(h, PORT(port));
	if(status & PORT_GIVEN){
		return 0; // (it's ours again once that's unplugged)
	}
	// (it turns a port off by itself if something's wrong, so that has to be reset)
	const bool changed = (status & PORT_CONNECT_CHANGED) || ((status & PORT_ENABLE_CHANGED) && !(status & PORT_ENABLED));
	if(status & PORT_CHANGES){
		port_change(h, port, 0, status & PORT_CHANGES);
	}
	return ((status & PORT_CONNECTED) ? USBHOST_CONNECTED : 0) | (changed ? USBHOST_CHANGED : 0);
}

// What's here is too slow for us
static u32 give(const usbhost_controller *c, u32 port){
	const struct ehci *h = c->hardware;
	if(STRUCTURE_COMPANIONS(*(volatile u32 *)(h->capability + CAP_STRUCTURE)) > 0){
		printf("EHCI: controller %u's port %u has something for a USB 1 controller\n", (unsigned)c->number, (unsigned)port);
		port_change(h, port, 0, PORT_GIVEN);
	}
	return 0;
}

static u32 port_reset(usbhost_controller *c, u32 port){
	const struct ehci *h = c->hardware;
	if((get(h, PORT(port)) & (PORT_LINE | PORT_ENABLED)) == PORT_LINE_SLOW){
		return give(c, port);
	}
	port_change(h, port, PORT_ENABLED, PORT_RESET);
	usbhost_wait(c, 60);
	port_change(h, port, PORT_RESET, 0);
	for(int tries = 0; (get(h, PORT(port)) & PORT_RESET) && tries < 10; tries++){
		usbhost_wait(c, 10);
	}
	usbhost_wait(c, 20); // (it doesn't have to answer for the first 10 ms)
	const u32 status = get(h, PORT(port));
	if(!(status & PORT_CONNECTED) || (status & PORT_RESET)){
		return 0;
	}
	if(!(status & PORT_ENABLED)){
		return give(c, port);
	}
	port_change(h, port, 0, PORT_CHANGES);
	return usb_high;
}

static bool interrupted(usbhost_controller *c){
	const struct ehci *h = c->hardware;
	const u32 status = get(h, STATUS) & STATUS_CLEAR;
	if(status != 0){
		set(h, STATUS, status & ~STATUS_HOST_ERROR); // (the worker looks for that)
	}
	return status != 0;
}

static bool broken(usbhost_controller *c){
	return (get(c->hardware, STATUS) & (STATUS_HALTED | STATUS_HOST_ERROR)) != 0;
}

int main(void){
	static const usbhost_driver driver = {
		.name = "EHCI",
		.registers = devmgr_mem,
		.class = DEVMGR_CLASS(0xC, 3, 0x20),
		.start = start,
		.port_status = port_status,
		.port_reset = port_reset,
		.open = queue_open,
		.close = queue_close,
		.begin = queue_begin,
		.stop = queue_stop,
		.finished = queue_finished,
		.interrupted = interrupted,
		.broken = broken,
	};
	return usbhost_run(&driver);
}
