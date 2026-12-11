# Makefile for sensord
#Some compiler stuff and flags
CFLAGS += -std=c11 -D_GNU_SOURCE
CFLAGS += -g -Wall -Wextra
EXECUTABLE = sensord sensorcal compdata
_OBJ = wait.o ms5611.o ams5915.o ads1110.o main.o nmea.o KalmanFilter1d.o cmdline_parser.o configfile_parser.o vario.o AirDensity.o 24c16.o ds2482.o humidity.o log.o
_OBJ_CAL = wait.o 24c16.o ams5915.o sensorcal.o log.o
_OBJ_COMPDATA = wait.o ms5611.o compdata.o cmdline_parser.o configfile_parser.o ds2482.o log.o
OBJ = $(patsubst %,$(ODIR)/%,$(_OBJ))
OBJ_CAL = $(patsubst %,$(ODIR)/%,$(_OBJ_CAL))
OBJ_COMPDATA = $(patsubst %,$(ODIR)/%,$(_OBJ_COMPDATA))
LIBS = -lrt -lm
ODIR = obj
BINDIR = /opt/bin/
GIT_VERSION := $(shell git describe --dirty)

#targets

$(ODIR)/%.o: %.c
	mkdir -p $(ODIR)
	$(CC) -DVERSION_GIT=\"$(GIT_VERSION)\" -c -o $@ $< $(CFLAGS)

all: sensord sensorcal compdata sensord_fusion

version.h:
	@echo Git version $(GIT_VERSION)

doc:
	@echo Running doxygen to create documentation
	doxygen

sensord: $(OBJ)
	$(CC) -g -o $@ $^ $(LIBS)

sensorcal: $(OBJ_CAL)
	$(CC) -g -o $@ $^

compdata: $(OBJ_COMPDATA)
	$(CC) -g -o $@ $^ $(LIBS)

# sensord_fusion: sensord with the MPU-9150 IMU (inertial vario, attitude,
# heading and wind), built next to the classic sensord. Its sources are in
# fusion/; the classic sources above are not changed by it. The drivers it
# shares with the classic sensord are used as they are.
FUSION_SHARED = wait.o ms5611.o ams5915.o ads1110.o KalmanFilter1d.o vario.o AirDensity.o ds2482.o humidity.o log.o
_OBJ_FUSION = main.o nmea.o cmdline_parser.o configfile_parser.o 24c16.o mpu9150.o vario_fusion.o heading_wind.o heading_check.o xcsoar_link.o imu_cal.o imu_eeprom.o usb_gnss.o larus_guard.o mag_ground.o mag3d.o plane.o flight.o
OBJ_FUSION = $(patsubst %,$(ODIR)/%,$(FUSION_SHARED)) $(patsubst %,$(ODIR)/fusion/%,$(_OBJ_FUSION))
_OBJ_REPLAY = vario_fusion.o heading_wind.o heading_check.o imu_cal.o larus_guard.o mag_ground.o mag3d.o flight.o
OBJ_REPLAY = $(ODIR)/KalmanFilter1d.o $(ODIR)/vario.o $(patsubst %,$(ODIR)/fusion/%,$(_OBJ_REPLAY))

# The navigator of the Larus flight sensor for the 10 Hz mode with an own
# GNSS receiver: larus/ holds the needed sources of
# larus-breeze/sw_algorithms_lib unchanged (see larus/README.md),
# fusion/larus_nav.cpp connects it.
LARUS_DIRS = stubs Generic_Algorithms NAV_Algorithms Output_Formatter Persistent_Data ARM_math
LARUS_INC = $(patsubst %,-Ilarus/%,$(LARUS_DIRS))
LARUS_CXXFLAGS = -std=gnu++14 -fno-exceptions -fno-rtti -O2 -g $(LARUS_INC)
LARUS_SRC = $(wildcard larus/NAV_Algorithms/*.cpp) larus/Persistent_Data/CRC16_table.cpp
LARUS_CSRC = $(wildcard larus/ARM_math/*.c)
OBJ_LARUS = $(patsubst %.cpp,$(ODIR)/%.o,$(LARUS_SRC)) $(patsubst %.c,$(ODIR)/%.o,$(LARUS_CSRC)) \
	$(ODIR)/fusion/larus_nav.o

# the Larus sources as they are: their warnings are not ours
$(ODIR)/larus/%.o: larus/%.cpp
	mkdir -p $(dir $@)
	$(CXX) -c -o $@ $< $(CXXFLAGS) $(LARUS_CXXFLAGS) -w

$(ODIR)/larus/%.o: larus/%.c
	mkdir -p $(dir $@)
	$(CC) -c -o $@ $< $(CFLAGS) -O2 $(LARUS_INC) -w

# version in the logs of sensord_fusion: the tag if there is one, else the
# commit (the classic "git describe" is empty in a repository without tags)
FUSION_VERSION := $(shell git describe --tags --always --dirty 2>/dev/null || echo unknown)

# the fusion objects record their headers (-MMD): a changed struct in a
# header rebuilds every object that uses it
$(ODIR)/fusion/larus_nav.o: fusion/larus_nav.cpp
	mkdir -p $(ODIR)/fusion
	$(CXX) -MMD -MP -c -o $@ $< $(CXXFLAGS) $(LARUS_CXXFLAGS) $(patsubst -I%,-isystem %,$(LARUS_INC)) -Wall -Wextra

$(ODIR)/fusion/%.o: fusion/%.c
	mkdir -p $(ODIR)/fusion
	$(CC) -MMD -MP -DVERSION_GIT=\"$(FUSION_VERSION)\" -I. -c -o $@ $< $(CFLAGS)

-include $(wildcard $(ODIR)/fusion/*.d)

sensord_fusion: $(OBJ_FUSION) $(OBJ_LARUS)
	$(CXX) -g -o $@ $^ $(LIBS) $(LDFLAGS)

# offline tool (host): run the classic and the fusion vario on a raw log
fusion_replay: tools/fusion_replay.c $(OBJ_REPLAY) $(OBJ_LARUS) $(wildcard fusion/*.h)
	$(CC) $(CFLAGS) -c -o $(ODIR)/fusion_replay.o tools/fusion_replay.c
	$(CXX) -o $@ $(ODIR)/fusion_replay.o $(OBJ_REPLAY) $(OBJ_LARUS) -lm

# Installation on the OpenVario (sensord recipe of meta-openvario), after
# sensord, sensorcal and the config are installed: /opt/bin/sensord becomes
# the start script that runs the classic sensord (/opt/bin/sensord_classic)
# or sensord_fusion, as sensord_variant in the config says. Plus the helper
# scripts, the XCSoar system tools, the XCSoar menu Fusion.xci and the
# OpenSoar menu FusionOpenSoar.xci (copied into OpenSoarData by the start script).
prefix ?= /usr
bindir ?= $(prefix)/bin
libexecdir ?= $(prefix)/libexec
# Fusion.xci runs the Lua scripts from /usr/share/sensord-fusion
datadir ?= $(prefix)/share
sysconfdir ?= /etc
ROOT_HOME ?= /home/root
TOOLDIR = $(DESTDIR)$(libexecdir)/xcsoar/system-tools

install-openvario: sensord sensord_fusion
	install -D -m 0755 sensord $(DESTDIR)/opt/bin/sensord_classic
	install -D -m 0755 sensord_fusion $(DESTDIR)/opt/bin/sensord_fusion
	install -D -m 0755 openvario/sensord-start.sh $(DESTDIR)/opt/bin/sensord
	for s in sensord-variant sensord-fusion-imucal sensord-fusion-vario-mode \
		 sensord-fusion-xcsoar; do \
		install -D -m 0755 openvario/$$s.sh $(DESTDIR)$(bindir)/$$s || exit 1; \
	done
	install -d $(TOOLDIR)
	for t in openvario/system-tools/*.tool; do \
		id=$$(basename $$t .tool); \
		install -m 0755 openvario/system-tools/$$id $(TOOLDIR)/$$id || exit 1; \
		install -m 0644 $$t $(TOOLDIR)/$$id.tool || exit 1; \
	done
	install -D -m 0644 openvario/Fusion.xci $(DESTDIR)$(ROOT_HOME)/.xcsoar/Fusion.xci
	install -D -m 0644 openvario/99-sensord-gnss.rules \
		$(DESTDIR)$(sysconfdir)/udev/rules.d/99-sensord-gnss.rules
	install -d $(DESTDIR)$(datadir)/sensord-fusion
	install -m 0644 openvario/lua/*.lua $(DESTDIR)$(datadir)/sensord-fusion/
	install -m 0644 openvario/FusionOpenSoar.xci $(DESTDIR)$(datadir)/sensord-fusion/

install: sensord sensorcal
	install -D sensord $(BINDIR)/$(EXECUTABLE)

test: test.o obj/nmea.o
	$(CC) -g -o $@ $^ $(LIBS)

i2c_test: i2c_test.o ms5611.o
	$(CC) $(LIBS) -g -o $@ $^

clean:
	rm -f $(ODIR)/*.o *~ core $(EXECUTABLE)
	rm -f $(ODIR)/fusion/*.o $(ODIR)/fusion/*.d sensord_fusion fusion_replay test_usb_gnss test_plane test_flight gnss_live
	rm -rf $(ODIR)/larus
	rm -fr doc

test_usb_gnss: tools/test_usb_gnss.c fusion/usb_gnss.c fusion/usb_gnss.h
	$(CC) -std=gnu11 -Wall -Wextra -O2 -o $@ tools/test_usb_gnss.c fusion/usb_gnss.c -lm

test_plane: tools/test_plane.c fusion/plane.c fusion/plane.h
	$(CC) -std=gnu11 -Wall -Wextra -O2 -o $@ tools/test_plane.c fusion/plane.c

test_flight: tools/test_flight.c fusion/flight.c fusion/flight.h fusion/imu_cal.h
	$(CC) -std=gnu11 -Wall -Wextra -O2 -o $@ tools/test_flight.c fusion/flight.c -lm

# own receiver on a PC: start time with and without aiding (host tool)
gnss_live: tools/gnss_live.c fusion/usb_gnss.c fusion/usb_gnss.h
	$(CC) -std=gnu11 -Wall -Wextra -O2 -o $@ tools/gnss_live.c fusion/usb_gnss.c -lm

.PHONY: clean all doc install-openvario
