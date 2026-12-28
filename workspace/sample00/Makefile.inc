mkfile_path := $(dir $(lastword $(MAKEFILE_LIST)))

SRCLANG := c

APPL_ASMOBJS :=
ifdef USE_CXX
	APPL_CXXOBJS += 
	APPL_COBJS +=
else
	APPL_COBJS +=
endif

APPL_DIRS += $(mkfile_path)app $(mkfile_path)../utils
INCLUDES += \
	-I$(mkfile_path)app \
	-I$(mkfile_path)../utils
