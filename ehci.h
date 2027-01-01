//              ---- ehci.h ----
// this source code (making up part of the ehci driver)
// is copyright 2027 Scott Parlane
// SPDX-License-Identifier: GPL-3.0-only

#ifndef ehci_h
#define ehci_h

#include "stdio.h"
#include "sys/os.h"
#include "usb/host.h"

// ---- Its registers. (All of this is in Intel's "Enhanced Host Controller Interface Specification", revision 1.0) ----
#define CAP_LENGTH 0x00 // (the first byte: how long these are, as the others come after them)
#define CAP_STRUCTURE 0x04
#define STRUCTURE_PORTS(s) ((s) & 0xF)
#define STRUCTURE_POWER 0x10 // (its ports can be turned on and off)
#define STRUCTURE_COMPANIONS(s) ((s) >> 12 & 0xF) // how many USB 1 controllers have the same ports
#define CAP_ABILITIES 0x08
#define ABILITY_64 1

#define COMMAND 0x00
#define COMMAND_RUN 0x01
#define COMMAND_RESET 0x02
#define COMMAND_PERIODIC 0x10 // (do the list for interrupt endpoints)
#define COMMAND_ASYNC 0x20 // (and the one for the others)
#define COMMAND_FORGET 0x40 // it clears this once it doesn't know about any queue that's been taken out of that list
#define COMMAND_SOON 0x10000 // (interrupt within 125 us)
#define STATUS 0x04 // (write the bits back to clear them)
#define STATUS_DONE 0x01
#define STATUS_ERROR 0x02
#define STATUS_HOST_ERROR 0x10
#define STATUS_FORGOT 0x20 // (COMMAND_FORGET's done)
#define STATUS_CLEAR 0x3F
#define STATUS_HALTED 0x1000
#define INTERRUPTS 0x08
#define TOP_HALF 0x10 // (of every address, if it can use them)
#define PERIODIC_LIST 0x14
#define ASYNC_LIST 0x18
#define CONFIGURED 0x40 // (1: the ports are ours, and not the USB 1 controllers')
#define PORT(n) (0x44 + ((n) - 1) * 4)
#define PORT_CONNECTED 0x0001
#define PORT_CONNECT_CHANGED 0x0002
#define PORT_ENABLED 0x0004
#define PORT_ENABLE_CHANGED 0x0008
#define PORT_RESET 0x0100
#define PORT_LINE 0x0C00
#define PORT_LINE_SLOW 0x0400 // (what a low speed device looks like, before it's reset)
#define PORT_POWER 0x1000
#define PORT_GIVEN 0x2000 // the USB 1 controller has it
#define PORT_CHANGES 0x002A // (write these back to clear them)

// ---- What it finds in memory ----
#define LINK_END 1
#define LINK_QUEUE 2

// Something to send, or to receive
struct transfer {
	volatile u32 next, short_next; // (what's after it, and if there was less than there could be)
	volatile u32 token;
	volatile u32 pages[5];
	volatile u32 top_halves[5];
	u32 pad[3];
};
_Static_assert(sizeof(struct transfer) == 64, "they're each at a multiple of 32");

struct queue_head {
	volatile u32 next; // the queue after this one
	volatile u32 endpoint, abilities;
	volatile u32 current;
	// The transfer that it's doing, which it copies to here
	volatile u32 transfer_next, transfer_short_next;
	volatile u32 token;
	volatile u32 pages[5];
	volatile u32 top_halves[5];
	u32 pad[15];
};
_Static_assert(sizeof(struct queue_head) == 128, "they're each at a multiple of 32");

#define ENDPOINT_ADDRESS(a) ((u32)(a))
#define ENDPOINT_NUMBER(e) ((u32)((e) & 0xF) << 8)
#define ENDPOINT_FULL (0u << 12)
#define ENDPOINT_LOW (1u << 12)
#define ENDPOINT_HIGH (2u << 12)
#define ENDPOINT_OUR_TOGGLE (1u << 14) // (each transfer says what its first one is)
#define ENDPOINT_HEAD (1u << 15) // (the first in the list)
#define ENDPOINT_PACKET(size) ((u32)(size) << 16)
#define ENDPOINT_SLOW_CONTROL (1u << 27)
#define ENDPOINT_NAKS (4u << 28) // (after this many times that there's nothing, the others have a turn)

#define ABILITY_START 0x01 // (in the first 125 us of the frame)
#define ABILITY_COMPLETE 0x1C00 // (through a hub: and it can be finished in any of these)
#define ABILITY_HUB(address, port) ((u32)(address) << 16 | (u32)(port) << 23)
#define ABILITY_AT_ONCE(count) ((u32)(count) << 30)

#define TOKEN_MISSED 0x04
#define TOKEN_NO_ANSWER 0x08
#define TOKEN_BABBLE 0x10
#define TOKEN_TOO_SLOW 0x20
#define TOKEN_HALTED 0x40
#define TOKEN_ACTIVE 0x80
#define TOKEN_FAILED (TOKEN_MISSED | TOKEN_BABBLE | TOKEN_TOO_SLOW)
#define TOKEN_OUT 0x000
#define TOKEN_IN 0x100
#define TOKEN_SETUP 0x200
#define TOKEN_TRIES 0xC00 // (how many are left)
#define TOKEN_TELL 0x8000
#define TOKEN_LENGTH(length) ((u32)(length) << 16)
#define TOKEN_LEFT(token) ((token) >> 16 & 0x7FFF)
#define TOKEN_TOGGLE 0x80000000

#define FRAMES 1024
#define PERIODS 8 // interrupt endpoints are asked every 1, 2, 4 ... 128 ms

// A queue, and what's after it
struct queue {
	struct queue_head *head;
	u32 physical;
	struct queue *next; // (NULL: there isn't one)
};

// An endpoint's. It's in one of the controller's lists for as long as it's open
struct endpoint {
	struct queue queue;
	struct queue *list; // which it's in
	usbhost_memory memory; // the queue_head, and then the transfers
	struct transfer *transfers;
	u32 count; // how many there are: a setup, its data, and the end, or only the data
};

struct ehci {
	volatile u8 *capability, *operational;
	usbhost_memory frames, heads;
	// Each of these is a queue that's always empty, before the endpoints of its sort. Those with the longest periods
	// are first, and each one's end leads to the next. (The others are in a list of their own, which is a circle)
	struct queue periods[PERIODS], async;
};

static inline u32 get(const struct ehci *h, u32 which){
	return *(volatile u32 *)(h->operational + which);
}

static inline void set(const struct ehci *h, u32 which, u32 value){
	*(volatile u32 *)(h->operational + which) = value;
}

// ---- queue.c ----
bool queues_make(struct ehci *h);
bool queue_open(usbhost_device *d, usbhost_endpoint *e);
void queue_close(usbhost_device *d, usbhost_endpoint *e);
bool queue_begin(usbhost_device *d, usbhost_endpoint *e);
void queue_stop(usbhost_device *d, usbhost_endpoint *e);
bool queue_finished(usbhost_device *d, usbhost_endpoint *e, usb_status *status, u32 *got);

#endif
