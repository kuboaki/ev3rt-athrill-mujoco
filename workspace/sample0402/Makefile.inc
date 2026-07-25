APPL_ASMOBJS :=
ifdef USE_CXX
	APPL_CXXOBJS +=
	APPL_COBJS += util.o timer.o horn.o
else
	APPL_COBJS += util.o timer.o horn.o
endif
