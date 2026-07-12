CC ?= aarch64-linux-gnu-gcc
CXX ?= aarch64-linux-gnu-g++
CFLAGS ?= -O2 -Wall -Wextra -std=c11 -fPIC
CXXFLAGS ?= -O2 -Wall -Wextra -std=c++11
LDFLAGS ?=

TARGET := rtpa_stepper_cli
CPP_EXAMPLE := rtpa_motor_cpp_example
RTPA_DAEMON := rtpa_motor_daemon
SMOKE_TEST := rtpa_mks_can_smoke_test.sh
EVIDENCE_COLLECTOR := rtpa_mks_can_collect_evidence.sh
LOG_ANALYZER := rtpa_mks_can_analyze_log.py
CAL_REPORT := rtpa_calibration_report.py
CAN_CAPTURE_REPORT := rtpa_can_capture_report.py
ACCEPTANCE_REPORT := rtpa_mks_can_acceptance_report.py
PY_WRAPPER := rtpa_motor.py
PY_EXAMPLE := rtpa_motor_python_example.py
DAEMON_CLIENT := rtpa_motor_daemon_client.py
DAEMON_SERVICE_INSTALLER := install_rtpa_motor_daemon_service.sh
DAEMON_SERVICE_UNIT := systemd/rtpa-motor-daemon.service
BOARD_PREFLIGHT := rtpa_board_preflight.sh
LIB_STATIC := librtpa_motor.a
LIB_SHARED := librtpa_motor.so
LIB_SRC := rtpa_motor.c
LIB_OBJ := rtpa_motor.o
CLI_SRC := rtpa_stepper_cli.c
CPP_EXAMPLE_SRC := rtpa_motor_cpp_example.cpp
RTPA_DAEMON_SRC := rtpa_motor_daemon.c

.PHONY: all clean

all: $(LIB_STATIC) $(LIB_SHARED) $(TARGET) $(CPP_EXAMPLE) $(RTPA_DAEMON)
	chmod +x $(SMOKE_TEST)
	chmod +x $(EVIDENCE_COLLECTOR)
	chmod +x $(LOG_ANALYZER)
	chmod +x $(CAL_REPORT)
	chmod +x $(CAN_CAPTURE_REPORT)
	chmod +x $(ACCEPTANCE_REPORT)
	chmod +x $(PY_WRAPPER)
	chmod +x $(PY_EXAMPLE)
	chmod +x $(DAEMON_CLIENT)
	chmod +x $(DAEMON_SERVICE_INSTALLER)
	chmod +x $(BOARD_PREFLIGHT)

$(LIB_OBJ): $(LIB_SRC) rtpa_motor.h ../applications/rtpa_abi.h
	$(CC) $(CFLAGS) -c -o $@ $(LIB_SRC)

$(LIB_STATIC): $(LIB_OBJ)
	$(AR) rcs $@ $^

$(LIB_SHARED): $(LIB_OBJ)
	$(CC) -shared -o $@ $^ $(LDFLAGS)

$(TARGET): $(CLI_SRC) $(LIB_STATIC) rtpa_motor.h ../applications/rtpa_abi.h
	$(CC) $(CFLAGS) -o $@ $(CLI_SRC) $(LIB_STATIC) $(LDFLAGS)

$(CPP_EXAMPLE): $(CPP_EXAMPLE_SRC) $(LIB_STATIC) rtpa_motor.h ../applications/rtpa_abi.h
	$(CXX) $(CXXFLAGS) -o $@ $(CPP_EXAMPLE_SRC) $(LIB_STATIC) $(LDFLAGS)

$(RTPA_DAEMON): $(RTPA_DAEMON_SRC) $(LIB_STATIC) rtpa_motor.h ../applications/rtpa_abi.h
	$(CC) $(CFLAGS) -o $@ $(RTPA_DAEMON_SRC) $(LIB_STATIC) $(LDFLAGS)

clean:
	rm -f $(TARGET) $(CPP_EXAMPLE) $(RTPA_DAEMON) $(LIB_STATIC) $(LIB_SHARED) $(LIB_OBJ)
