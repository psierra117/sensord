# Makefile for sensord
#Some compiler stuff and flags
CFLAGS += -std=c11 -D_GNU_SOURCE
CFLAGS += -g -Wall -Wextra
EXECUTABLE = sensord sensorcal compdata
_OBJ = wait.o ms5611.o ams5915.o ads1110.o main.o nmea.o KalmanFilter1d.o cmdline_parser.o configfile_parser.o vario.o AirDensity.o 24c16.o ds2482.o humidity.o log.o mpu9150.o vario_fusion.o heading_wind.o xcsoar_link.o imu_cal.o imu_eeprom.o
_OBJ_CAL = wait.o 24c16.o ams5915.o sensorcal.o log.o
_OBJ_REPLAY = KalmanFilter1d.o vario.o vario_fusion.o heading_wind.o imu_cal.o
_OBJ_COMPDATA = wait.o ms5611.o compdata.o cmdline_parser.o configfile_parser.o ds2482.o log.o mpu9150.o vario_fusion.o imu_cal.o
OBJ = $(patsubst %,$(ODIR)/%,$(_OBJ))
OBJ_CAL = $(patsubst %,$(ODIR)/%,$(_OBJ_CAL))
OBJ_REPLAY = $(patsubst %,$(ODIR)/%,$(_OBJ_REPLAY))
OBJ_COMPDATA = $(patsubst %,$(ODIR)/%,$(_OBJ_COMPDATA))
LIBS = -lrt -lm
ODIR = obj
BINDIR = /opt/bin/
GIT_VERSION := $(shell git describe --dirty)

#targets

$(ODIR)/%.o: %.c
	mkdir -p $(ODIR)
	$(CC) -DVERSION_GIT=\"$(GIT_VERSION)\" -c -o $@ $< $(CFLAGS)

all: sensord sensorcal compdata

version.h:
	@echo Git version $(GIT_VERSION)

doc:
	@echo Running doxygen to create documentation
	doxygen

sensord: $(OBJ)
	$(CC) -g -o $@ $^ $(LIBS)

sensorcal: $(OBJ_CAL)
	$(CC) -g -o $@ $^

# offline tool (host): run old and new vario filter on a raw log
fusion_replay: tools/fusion_replay.c $(OBJ_REPLAY)
	$(CC) $(CFLAGS) -o $@ $^ -lm

compdata: $(OBJ_COMPDATA)
	$(CC) -g -o $@ $^ $(LIBS)

install: sensord sensorcal
	install -D sensord $(BINDIR)/$(EXECUTABLE)

# sensord_fusion on the OpenVario, next to the classic sensord (package
# sensord-fusion in meta-openvario): binary, config, systemd unit, helper
# scripts, XCSoar system tools and the XCSoar menu Fusion.xci
prefix ?= /usr
bindir ?= $(prefix)/bin
libexecdir ?= $(prefix)/libexec
systemd_unitdir ?= /lib/systemd
ROOT_HOME ?= /home/root
TOOLDIR = $(DESTDIR)$(libexecdir)/xcsoar/system-tools

install-fusion: sensord
	install -D -m 0755 sensord $(DESTDIR)/opt/bin/sensord_fusion
	install -D -m 0644 sensord.conf $(DESTDIR)/opt/conf/sensord_fusion.conf
	install -D -m 0644 openvario/sensord-fusion.service \
		$(DESTDIR)$(systemd_unitdir)/system/sensord-fusion.service
	for s in imucal select vario-mode; do \
		install -D -m 0755 openvario/sensord-fusion-$$s.sh \
			$(DESTDIR)$(bindir)/sensord-fusion-$$s || exit 1; \
	done
	install -d $(TOOLDIR)
	for t in openvario/system-tools/*.tool; do \
		id=$$(basename $$t .tool); \
		install -m 0755 openvario/system-tools/$$id $(TOOLDIR)/$$id || exit 1; \
		install -m 0644 $$t $(TOOLDIR)/$$id.tool || exit 1; \
	done
	install -D -m 0644 openvario/Fusion.xci $(DESTDIR)$(ROOT_HOME)/.xcsoar/Fusion.xci

test: test.o obj/nmea.o
	$(CC) -g -o $@ $^ $(LIBS)

i2c_test: i2c_test.o ms5611.o
	$(CC) $(LIBS) -g -o $@ $^

clean:
	rm -f $(ODIR)/*.o *~ core $(EXECUTABLE) fusion_replay
	rm -fr doc

.PHONY: clean all doc install-fusion
