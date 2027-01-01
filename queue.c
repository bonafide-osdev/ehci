//              ---- queue.c ----
// this source code (making up part of the ehci driver)
// is copyright 2027 Scott Parlane
// SPDX-License-Identifier: GPL-3.0-only

// Moving data. Each endpoint has a queue, which the controller copies what it's doing into. The ones for interrupt
// endpoints are in lists that it starts every millisecond (a frame), and it goes round the others for the rest of it

#include "stdlib.h"

#include "ehci.h"

#define TRANSFERS 3
#define PAGE_OF(physical) ((physical) & ~4095u)

// What's been written to memory has to be there before the controller can see the next. (x86 writes in order: it's just
// the compiler that wouldn't)
static void barrier(void){
	__atomic_signal_fence(__ATOMIC_SEQ_CST);
}

// ---- The lists ----
// Make one that's always empty
static void make(struct ehci *h, struct queue *q, u32 place, u32 next, u32 endpoint){
	q->head = (struct queue_head *)h->heads.at + place;
	q->physical = h->heads.physical + place * sizeof(struct queue_head);
	q->next = NULL;
	*q->head = (struct queue_head){
		.next = next,
		.endpoint = ENDPOINT_HIGH | endpoint,
		.abilities = ABILITY_AT_ONCE(1),
		.transfer_next = LINK_END,
		.transfer_short_next = LINK_END,
		.token = TOKEN_HALTED,
	};
}

bool queues_make(struct ehci *h){
	if(!usbhost_memory_get(&h->frames, FRAMES * sizeof(u32)) || !usbhost_memory_get(&h->heads, USBHOST_PAGE)){
		return false;
	}
	make(h, &h->async, PERIODS, (h->heads.physical + PERIODS * sizeof(struct queue_head)) | LINK_QUEUE, ENDPOINT_HEAD);
	for(u32 i = 0; i < PERIODS; i++){
		make(h, &h->periods[i], i, (i == 0) ? LINK_END : h->periods[i - 1].physical | LINK_QUEUE, 0);
	}
	for(u32 i = 0; i < FRAMES; i++){
		// (half of them start with the 2 ms ones, a quarter with the 4 ms ones, and so on)
		const u32 period = __builtin_ctz((i + 1) | 1u << (PERIODS - 1));
		((volatile u32 *)h->frames.at)[i] = h->periods[period].physical | LINK_QUEUE;
	}
	return true;
}

static void add(struct queue *list, struct queue *q){
	q->next = list->next;
	q->head->next = list->head->next;
	barrier();
	list->next = q;
	list->head->next = q->physical | LINK_QUEUE;
}

// Take it out of its list, and wait until the controller isn't looking at it
static void take(usbhost_controller *c, struct queue *list, const struct queue *q){
	const struct ehci *h = c->hardware;
	struct queue *before = list;
	while(before != NULL && before->next != q){
		before = before->next;
	}
	if(before != NULL){
		before->next = q->next;
		before->head->next = q->head->next;
	}
	barrier();
	if(list != &h->async){
		usbhost_wait(c, 20); // (until it's in another frame)
		return;
	}
	set(h, COMMAND, get(h, COMMAND) | COMMAND_FORGET);
	for(int tries = 0; (get(h, COMMAND) & COMMAND_FORGET) && tries < 20; tries++){
		usbhost_wait(c, 10);
	}
	set(h, STATUS, STATUS_FORGOT); // (some do nothing else until they know that we know)
}

// ---- Endpoints ----
bool queue_open(usbhost_device *d, usbhost_endpoint *e){
	struct ehci *h = d->controller->hardware;
	struct endpoint *n = calloc(1, sizeof(struct endpoint));
	if(n == NULL || e->packet == 0 || e->packet > 1024
			|| !usbhost_memory_get(&n->memory, sizeof(struct queue_head) + TRANSFERS * sizeof(struct transfer))){
		free(n);
		return false;
	}
	n->queue.head = n->memory.at;
	n->queue.physical = n->memory.physical;
	n->transfers = (struct transfer *)(n->queue.head + 1);
	n->list = &h->async;
	n->queue.head->transfer_next = n->queue.head->transfer_short_next = LINK_END;
	n->queue.head->endpoint = ENDPOINT_HIGH;
	n->queue.head->abilities = ABILITY_AT_ONCE(1);
	if(e->type == usb_interrupt){
		const u32 period = 31 - __builtin_clz(e->interval | 1);
		n->list = &h->periods[(period < PERIODS) ? period : PERIODS - 1];
		n->queue.head->abilities |= ABILITY_START;
	}
	add(n->list, &n->queue);
	e->hardware = n;
	return true;
}

void queue_close(usbhost_device *d, usbhost_endpoint *e){
	struct endpoint *n = e->hardware;
	take(d->controller, n->list, &n->queue);
	usbhost_memory_free(&n->memory);
	free(n);
}

// ---- Transfers ----
static u32 where(const struct endpoint *n, u32 which){
	return n->queue.physical + sizeof(struct queue_head) + which * sizeof(struct transfer);
}

static void add_transfer(struct endpoint *n, u32 token, u32 data, u32 length){
	struct transfer *t = &n->transfers[n->count];
	*t = (struct transfer){ .next = LINK_END, .short_next = LINK_END, .token = token | TOKEN_ACTIVE | TOKEN_TRIES | TOKEN_LENGTH(length) };
	for(u32 i = 0; i < 5 && length > 0; i++){
		t->pages[i] = (i == 0) ? data : PAGE_OF(data) + i * 4096;
	}
	if(n->count > 0){
		n->transfers[n->count - 1].next = where(n, n->count);
	}
	n->count++;
}

// Who the queue is for. (Endpoint 0's device gets an address, and says how big its packets can be, after it's open)
static void address_queue(const usbhost_device *d, const usbhost_endpoint *e, struct queue_head *q){
	static const u32 speeds[] = { [usb_full] = ENDPOINT_FULL, [usb_low] = ENDPOINT_LOW, [usb_high] = ENDPOINT_HIGH };
	u32 port = 0;
	const usbhost_device *hub = usbhost_fast_hub(d, &port);
	u32 endpoint = ENDPOINT_ADDRESS(d->address) | ENDPOINT_NUMBER(e->address) | speeds[d->speed] | ENDPOINT_OUR_TOGGLE
		| ENDPOINT_PACKET(e->packet);
	u32 abilities = ABILITY_AT_ONCE(e->at_once);
	if(hub != NULL){
		abilities |= ABILITY_HUB(hub->address, port);
	}
	if(e->type == usb_interrupt){
		abilities |= ABILITY_START | ((hub != NULL) ? ABILITY_COMPLETE : 0);
	}else{
		endpoint |= ENDPOINT_NAKS | ((e->type == usb_control && d->speed != usb_high) ? ENDPOINT_SLOW_CONTROL : 0);
	}
	q->endpoint = endpoint;
	q->abilities = abilities;
}

bool queue_begin(usbhost_device *d, usbhost_endpoint *e){
	struct endpoint *n = e->hardware;
	struct queue_head *q = n->queue.head;
	const u32 way = e->in ? TOKEN_IN : TOKEN_OUT;
	if(d->speed != usb_high && d->parent == NULL){
		return false; // (it should be the USB 1 controller's)
	}
	n->count = 0;
	if(e->type == usb_control){
		add_transfer(n, TOKEN_SETUP, e->setup_physical, 8);
		if(e->length > 0){
			add_transfer(n, way | TOKEN_TOGGLE, e->data_physical, e->length);
		}
		// (the other way, to say that it's all there)
		add_transfer(n, ((e->in && e->length > 0) ? TOKEN_OUT : TOKEN_IN) | TOKEN_TOGGLE, 0, 0);
		n->transfers[n->count - 2].short_next = where(n, n->count - 1);
	}else{
		add_transfer(n, way | (e->toggle ? TOKEN_TOGGLE : 0), e->data_physical, e->length);
	}
	n->transfers[n->count - 1].token |= TOKEN_TELL;
	address_queue(d, e, q);
	q->transfer_short_next = LINK_END;
	q->token = 0;
	barrier();
	q->transfer_next = where(n, 0);
	return true;
}

bool queue_finished(usbhost_device *d, usbhost_endpoint *e, usb_status *status, u32 *got){
	const struct endpoint *n = e->hardware;
	const u32 data = (e->type == usb_control) ? 1 : 0;
	(void)d;
	*got = 0;
	for(u32 i = 0; i < n->count; i++){
		const u32 token = n->transfers[i].token;
		if(token & TOKEN_ACTIVE){
			return false;
		}
		if(token & TOKEN_HALTED){
			// (it's only a stall if it hadn't used up its tries)
			*status = ((token & TOKEN_FAILED) || !(token & TOKEN_TRIES)) ? usb_failed : usb_stalled;
			return true;
		}
		if(i == data && e->length > 0){
			*got = e->length - TOKEN_LEFT(token);
		}
	}
	if(e->type != usb_control){
		e->toggle = (n->transfers[0].token & TOKEN_TOGGLE) != 0;
	}
	*status = usb_ok;
	return true;
}

void queue_stop(usbhost_device *d, usbhost_endpoint *e){
	struct endpoint *n = e->hardware;
	struct queue_head *q = n->queue.head;
	take(d->controller, n->list, &n->queue);
	if(e->type != usb_control && (q->current & ~31u) == where(n, 0)){
		// (it only copies this back when it's finished with it)
		const u32 token = (n->transfers[0].token & TOKEN_ACTIVE) ? q->token : n->transfers[0].token;
		e->toggle = (token & TOKEN_TOGGLE) != 0;
	}
	q->transfer_next = q->transfer_short_next = LINK_END;
	q->current = 0;
	q->token = 0;
	barrier();
	add(n->list, &n->queue);
}
