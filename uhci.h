//              ---- uhci.h ----
// this source code (making up part of the uhci driver)
// is copyright 2027 Scott Parlane
// SPDX-License-Identifier: GPL-3.0-only

#ifndef uhci_h
#define uhci_h

#include "stdio.h"
#include "sys/os.h"
#include "usb/host.h"

// ---- Its I/O ports. (All of this is in Intel's "Universal Host Controller Interface Design Guide", revision 1.1) ----
#define COMMAND 0x00
#define COMMAND_RUN 0x01
#define COMMAND_RESET 0x02
#define COMMAND_CONFIGURED 0x40 // (only for software to know)
#define COMMAND_64 0x80 // (packets of up to 64 bytes can start near a frame's end)
#define STATUS 0x02 // (write the bits back to clear them)
#define STATUS_INTERRUPTS 0x1F
#define STATUS_HALTED 0x20
#define INTERRUPTS 0x04
#define INTERRUPTS_ALL 0x0F
#define FRAME 0x06
#define FRAMES_AT 0x08 // (32 bits)
#define PORT(n) (0x10 + ((n) - 1) * 2)
#define PORT_CONNECTED 0x0001
#define PORT_CONNECT_CHANGED 0x0002 // (write this and the next back to clear them)
#define PORT_ENABLED 0x0004
#define PORT_ENABLE_CHANGED 0x0008
#define PORT_ALWAYS 0x0080 // (this is how to know that there is one)
#define PORT_SLOW 0x0100
#define PORT_RESET 0x0200
#define PORT_CHANGES (PORT_CONNECT_CHANGED | PORT_ENABLE_CHANGED)

// ---- What it finds in memory ----
#define LINK_END 1 // (there's nothing here)
#define LINK_QUEUE 2 // (it's a queue_head, and not a packet)
#define LINK_DEEP 4 // (do the next packet straight after this one, and not in the next frame)

struct queue_head {
	volatile u32 next; // the queue after this one
	volatile u32 first; // its first packet. (The controller moves this on)
	u32 reserved[2];
};
_Static_assert(sizeof(struct queue_head) == 16, "it's what the controller has");

struct packet {
	volatile u32 next;
	volatile u32 status;
	volatile u32 token;
	volatile u32 data;
};
_Static_assert(sizeof(struct packet) == 16, "it's what the controller has");

// status
#define PACKET_LENGTH(status) (((status) + 1) & 0x7FF) // how much there was
#define PACKET_CONFUSED 0x00020000 // (bits that can't be)
#define PACKET_NO_ANSWER 0x00040000 // (or it was wrong)
#define PACKET_BABBLE 0x00100000 // (it didn't stop)
#define PACKET_TOO_SLOW 0x00200000 // (the memory was)
#define PACKET_STALLED 0x00400000
#define PACKET_ACTIVE 0x00800000 // the controller hasn't finished with it
#define PACKET_TELL 0x01000000 // (interrupt)
#define PACKET_SLOW 0x04000000 // (for a low speed device)
#define PACKET_TRIES 0x18000000 // (3)
#define PACKET_SHORT 0x20000000 // (stop if there's less than there could be)
#define PACKET_FAILED (PACKET_CONFUSED | PACKET_NO_ANSWER | PACKET_BABBLE | PACKET_TOO_SLOW)
// token
#define TOKEN_IN 0x69
#define TOKEN_OUT 0xE1
#define TOKEN_SETUP 0x2D
#define TOKEN_ADDRESS(a) ((u32)(a) << 8)
#define TOKEN_ENDPOINT(e) ((u32)((e) & 0xF) << 15)
#define TOKEN_TOGGLE 0x00080000
#define TOKEN_LENGTH(length) ((((u32)(length) - 1) & 0x7FF) << 21)
#define TOKEN_GET_LENGTH(token) (((token) + (1u << 21)) >> 21)

#define FRAMES 1024
#define PERIODS 8 // interrupt endpoints are asked every 1, 2, 4 ... 128 ms

// A queue, and what's after it
struct queue {
	struct queue_head *head;
	u32 physical;
	struct queue *next; // (NULL: there isn't one)
};

// An endpoint's. It's in the controller's list for as long as it's open, and is empty when there's nothing to do
struct endpoint {
	struct queue queue; // (this has to be first)
	struct queue *list; // which it's in
	usbhost_memory memory; // the queue_head, and then the packets
	struct packet *packets;
	u32 room, count; // how many packets there can be, and are
	u32 rest; // (endpoint 0) the packet that ends it all is this one
	bool skipped; // (endpoint 0) there was less than it asked for, so it's only waiting for that one
};

struct uhci {
	u16 io;
	usbhost_memory frames, heads;
	// Each of these is a queue that's always empty, before the endpoints of its sort. Those with the longest periods
	// are first, and each one's end leads to the next
	struct queue periods[PERIODS], control, bulk;
};

// ---- queue.c ----
bool queues_make(struct uhci *u);
bool queue_open(usbhost_device *d, usbhost_endpoint *e);
void queue_close(usbhost_device *d, usbhost_endpoint *e);
bool queue_begin(usbhost_device *d, usbhost_endpoint *e);
void queue_stop(usbhost_device *d, usbhost_endpoint *e);
bool queue_finished(usbhost_device *d, usbhost_endpoint *e, usb_status *status, u32 *got);

#endif
