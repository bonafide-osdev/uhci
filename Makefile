MODULE_NAME = uhci
C_CODE = main.c queue.c
ASM_CODE =
CLEAN =
ALL_TARGETS =

LDOPTS = $(STAGING)/lib/libusbhost.a $(STAGING)/lib/libdevmgr.a
ALL_OBJS = $(STAGING)/lib/libusbhost.a $(STAGING)/lib/libdevmgr.a

include $(BUILD_HELPERS)/Makefile.user
