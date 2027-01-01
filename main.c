//              ---- main.c ----
// this source code (making up part of the uhci driver)
// is copyright 2027 Scott Parlane
// SPDX-License-Identifier: GPL-3.0-only

// Controllers that have UHCI, and their ports. (libusbhost has what isn't only for these)

#include "stdlib.h"
#include "extra/io.h"

#include "uhci.h"

static u16 port_get(const usbhost_controller *c, u32 port){
	const struct uhci *u = c->hardware;
	return inportw(u->io + PORT(port));
}

// Change these bits. (What says that something's changed is left alone, unless it's in set)
static void port_change(const usbhost_controller *c, u32 port, u16 clear, u16 set){
	const struct uhci *u = c->hardware;
	outportw(u->io + PORT(port), (port_get(c, port) & ~(PORT_CHANGES | clear)) | set);
}

static bool reset(const struct uhci *u){
	outportw(u->io + INTERRUPTS, 0);
	outportw(u->io + COMMAND, 0);
	thread_sleep(10); // (it finishes the frame that it's in)
	outportw(u->io + COMMAND, COMMAND_RESET);
	for(int tries = 0; inportw(u->io + COMMAND) & COMMAND_RESET; tries++){
		if(tries == 10){
			return false;
		}
		thread_sleep(10);
	}
	return true;
}

static bool start(usbhost_controller *c){
	struct uhci *u = calloc(1, sizeof(struct uhci));
	if(u == NULL){
		return false;
	}
	u->io = c->base;
	printf("UHCI: resetting controller %u\n", (unsigned)c->number);
	c->hardware = u;
	if(!reset(u)){
		printf("UHCI: controller %u can't be reset\n", (unsigned)c->number);
		return false;
	}
	devmgr_dev_was_reset(c->device);
	if(!queues_make(u)){
		return false;
	}
	outportl(u->io + FRAMES_AT, u->frames.physical);
	outportw(u->io + FRAME, 0);
	outportw(u->io + STATUS, STATUS_INTERRUPTS);
	outportw(u->io + INTERRUPTS, INTERRUPTS_ALL);
	outportw(u->io + COMMAND, COMMAND_RUN | COMMAND_CONFIGURED | COMMAND_64);
	// (nothing says how many ports there are, but it always has 2)
	c->ports = 2;
	while(PORT(c->ports + 1) + 2 <= c->size && c->ports < 8){
		const u16 port = port_get(c, c->ports + 1);
		if(!(port & PORT_ALWAYS) || port == 0xFFFF){
			break;
		}
		c->ports++;
	}
	return true;
}

static u32 port_status(usbhost_controller *c, u32 port){
	const u16 status = port_get(c, port);
	// (it turns a port off by itself if what's there doesn't stop talking, so that has to be reset)
	const bool changed = (status & PORT_CONNECT_CHANGED) || ((status & PORT_ENABLE_CHANGED) && !(status & PORT_ENABLED));
	if(status & PORT_CHANGES){
		port_change(c, port, 0, status & PORT_CHANGES);
	}
	return ((status & PORT_CONNECTED) ? USBHOST_CONNECTED : 0) | (changed ? USBHOST_CHANGED : 0);
}

static u32 port_reset(usbhost_controller *c, u32 port){
	port_change(c, port, PORT_ENABLED, PORT_RESET);
	usbhost_wait(c, 60);
	port_change(c, port, PORT_RESET, 0);
	// It's turned on straight away, as a device goes to sleep if it hears nothing for 3 ms. (Each read takes about 1 us)
	u16 status = 0;
	for(int tries = 0; tries < 1000 && !(status & PORT_ENABLED); tries++){
		for(int i = 0; i < 10; i++){
			status = port_get(c, port);
		}
		if(!(status & PORT_CONNECTED) && tries > 100){
			break;
		}
		port_change(c, port, 0, PORT_ENABLED | (status & PORT_CHANGES));
		status = port_get(c, port);
	}
	usbhost_wait(c, 20); // (it doesn't have to answer for the first 10 ms)
	port_change(c, port, 0, PORT_CHANGES);
	if((port_get(c, port) & (PORT_CONNECTED | PORT_ENABLED)) != (PORT_CONNECTED | PORT_ENABLED)){
		return 0;
	}
	return (status & PORT_SLOW) ? usb_low : usb_full;
}

static bool interrupted(usbhost_controller *c){
	const struct uhci *u = c->hardware;
	const u16 status = inportw(u->io + STATUS) & STATUS_INTERRUPTS;
	if(status != 0){
		outportw(u->io + STATUS, status);
	}
	return status != 0;
}

// (it stops itself if something in memory doesn't make sense)
static bool broken(usbhost_controller *c){
	const struct uhci *u = c->hardware;
	return (inportw(u->io + STATUS) & STATUS_HALTED) != 0;
}

int main(void){
	static const usbhost_driver driver = {
		.name = "UHCI",
		.registers = devmgr_io,
		.class = DEVMGR_CLASS(0xC, 3, 0x00),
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
