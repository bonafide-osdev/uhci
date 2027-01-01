//              ---- queue.c ----
// this source code (making up part of the uhci driver)
// is copyright 2027 Scott Parlane
// SPDX-License-Identifier: GPL-3.0-only

// Moving data. Each endpoint has a queue of packets, and every millisecond (a frame) the controller goes through the
// queues, starting from the frame's place in a list

#include "stdlib.h"

#include "uhci.h"

// What's been written to memory has to be there before the controller can see the next. (x86 writes in order: it's just
// the compiler that wouldn't)
static void barrier(void){
	__atomic_signal_fence(__ATOMIC_SEQ_CST);
}

// ---- The list ----
static void make(struct uhci *u, struct queue *q, u32 place, const struct queue *next){
	q->head = (struct queue_head *)u->heads.at + place;
	q->physical = u->heads.physical + place * sizeof(struct queue_head);
	q->head->first = LINK_END;
	q->head->next = (next != NULL) ? next->physical | LINK_QUEUE : LINK_END;
	q->next = NULL;
}

bool queues_make(struct uhci *u){
	if(!usbhost_memory_get(&u->frames, FRAMES * sizeof(u32)) || !usbhost_memory_get(&u->heads, USBHOST_PAGE)){
		return false;
	}
	make(u, &u->bulk, PERIODS + 1, NULL);
	make(u, &u->control, PERIODS, &u->bulk);
	for(u32 i = 0; i < PERIODS; i++){
		make(u, &u->periods[i], i, (i == 0) ? &u->control : &u->periods[i - 1]);
	}
	for(u32 i = 0; i < FRAMES; i++){
		// (half of them start with the 2 ms ones, a quarter with the 4 ms ones, and so on)
		const u32 period = __builtin_ctz((i + 1) | 1u << (PERIODS - 1));
		((volatile u32 *)u->frames.at)[i] = u->periods[period].physical | LINK_QUEUE;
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

static void take(struct queue *list, const struct queue *q){
	struct queue *before = list;
	while(before != NULL && before->next != q){
		before = before->next;
	}
	if(before != NULL){
		before->next = q->next;
		before->head->next = q->head->next;
	}
}

// ---- Endpoints ----
bool queue_open(usbhost_device *d, usbhost_endpoint *e){
	struct uhci *u = d->controller->hardware;
	struct endpoint *h = calloc(1, sizeof(struct endpoint));
	if(h == NULL || e->packet == 0 || e->packet > 64){
		free(h);
		return false;
	}
	if(e->type == usb_interrupt){ // (they only have a packet at a time, so there's no need for many)
		e->max = (e->max < e->packet * 32u) ? e->max : e->packet * 32u;
	}
	h->room = e->max / e->packet + 3; // (the setup, the end, and what's left over)
	if(!usbhost_memory_get(&h->memory, sizeof(struct queue_head) + h->room * sizeof(struct packet))){
		free(h);
		return false;
	}
	h->queue.head = h->memory.at;
	h->queue.physical = h->memory.physical;
	h->queue.head->first = LINK_END;
	h->packets = (struct packet *)(h->queue.head + 1);
	h->list = (e->type == usb_control) ? &u->control : &u->bulk;
	if(e->type == usb_interrupt){
		const u32 period = 31 - __builtin_clz(e->interval | 1);
		h->list = &u->periods[(period < PERIODS) ? period : PERIODS - 1];
	}
	add(h->list, &h->queue);
	e->hardware = h;
	return true;
}

void queue_close(usbhost_device *d, usbhost_endpoint *e){
	struct endpoint *h = e->hardware;
	h->queue.head->first = LINK_END;
	take(h->list, &h->queue);
	usbhost_wait(d->controller, 20); // (until it's in another frame)
	usbhost_memory_free(&h->memory);
	free(h);
}

// ---- Transfers ----
static u32 where(const struct endpoint *h, u32 which){
	return h->queue.physical + sizeof(struct queue_head) + which * sizeof(struct packet);
}

static void add_packet(struct endpoint *h, u32 status, u32 token, u32 data){
	h->packets[h->count] = (struct packet){ .next = LINK_END, .status = status, .token = token, .data = data };
	if(h->count > 0){
		h->packets[h->count - 1].next = where(h, h->count) | LINK_DEEP;
	}
	h->count++;
}

bool queue_begin(usbhost_device *d, usbhost_endpoint *e){
	struct endpoint *h = e->hardware;
	const bool is_control = (e->type == usb_control);
	const u32 status = PACKET_ACTIVE | PACKET_TRIES | ((d->speed == usb_low) ? PACKET_SLOW : 0);
	const u32 to = TOKEN_ADDRESS(d->address) | TOKEN_ENDPOINT(e->address);
	bool toggle = is_control ? true : e->toggle;
	h->count = 0;
	h->skipped = false;
	if(is_control){
		add_packet(h, status, to | TOKEN_SETUP | TOKEN_LENGTH(8), e->setup_physical);
	}
	for(u32 at = 0; at < e->length || (at == 0 && !is_control); at += e->packet){
		const u32 length = (e->length - at < e->packet) ? e->length - at : e->packet;
		add_packet(h, status | (e->in ? PACKET_SHORT : 0), to | (e->in ? TOKEN_IN : TOKEN_OUT) | (toggle ? TOKEN_TOGGLE : 0)
			| TOKEN_LENGTH(length), e->data_physical + at);
		toggle = !toggle;
	}
	h->rest = h->count;
	if(is_control){ // (the other way, to say that it's all there)
		const bool in = !e->in || e->length == 0;
		add_packet(h, status, to | (in ? TOKEN_IN : TOKEN_OUT) | TOKEN_TOGGLE | TOKEN_LENGTH(0), 0);
	}
	h->packets[h->count - 1].status |= PACKET_TELL;
	barrier();
	h->queue.head->first = where(h, 0);
	return true;
}

// Go through those that it's done, from first. Returns which one it's up to (h->count: all of them). got is how much
// data there was in them
static u32 look(const struct endpoint *h, u32 first, u32 *got, u32 *status, bool *is_short){
	*got = 0;
	*status = 0;
	*is_short = false;
	for(u32 i = first; i < h->count; i++){
		*status = h->packets[i].status;
		if(*status & (PACKET_ACTIVE | PACKET_STALLED | PACKET_FAILED)){
			return i;
		}
		const u32 length = PACKET_LENGTH(*status);
		*got += length;
		if((*status & PACKET_SHORT) && length < TOKEN_GET_LENGTH(h->packets[i].token)){
			*is_short = true;
			return i + 1;
		}
	}
	return h->count;
}

bool queue_finished(usbhost_device *d, usbhost_endpoint *e, usb_status *status, u32 *got){
	struct endpoint *h = e->hardware;
	const u32 first = (e->type == usb_control) ? 1 : 0;
	u32 bits = h->packets[0].status, at = 0;
	bool is_short = false;
	(void)d;
	if(!(bits & (PACKET_ACTIVE | PACKET_STALLED | PACKET_FAILED)) || first == 0){
		at = look(h, first, got, &bits, &is_short);
	}
	if(is_short && h->rest < h->count){
		// Endpoint 0's last packet still has to be sent. The controller stops at a short one, so it needs to be told
		if(!h->skipped){
			h->skipped = true;
			h->queue.head->first = where(h, h->rest);
		}
		bits = h->packets[h->rest].status;
		at = (bits & (PACKET_ACTIVE | PACKET_STALLED | PACKET_FAILED)) ? h->rest : h->count;
	}
	if(at == h->count || (is_short && h->rest == h->count)){
		e->toggle ^= (e->type != usb_control) && (at & 1);
		*status = usb_ok;
		return true;
	}
	if(bits & PACKET_ACTIVE){
		return false;
	}
	*status = (bits & PACKET_FAILED) ? usb_failed : usb_stalled; // (it's marked as stalled if it fails 3 times too)
	return true;
}

// (nothing's in the middle of this queue after a frame, and what it was doing can't be written back over the end)
void queue_stop(usbhost_device *d, usbhost_endpoint *e){
	struct endpoint *h = e->hardware;
	u32 got, status;
	bool is_short;
	for(int i = 0; i < 2; i++){
		h->queue.head->first = LINK_END;
		usbhost_wait(d->controller, 20);
	}
	if(e->type != usb_control){
		e->toggle ^= look(h, 0, &got, &status, &is_short) & 1;
	}
}
