# 计算机网络课程项目：UDP 之上的可靠传输（408 方向，Linux / Windows 通用）
#
#   make          编译测试程序与实验台
#   make test     跑全部自动化测试
#   make demo     跑实验并生成 out/cwnd_loss30.svg
#   make udp      真实 UDP 套接字回环演示
#   make check    一条命令完成编译 + 测试 + 实验（验收用）
#   make clean    清理产物

CC      ?= cc
CFLAGS  ?= -std=c99 -O2 -Wall -Wextra -Iinclude
LDLIBS  ?=
ifeq ($(OS),Windows_NT)
LDLIBS += -lws2_32
endif

CORE_SRC = src/packet_header.c src/congestion_control.c \
           src/connection_state_machine.c src/link_simulator.c
CORE_OBJ = $(CORE_SRC:.c=.o)

all: tests/test_reliable_transport tools/experiment_report tools/udp_socket_demo

tests/test_reliable_transport: tests/test_reliable_transport.c $(CORE_OBJ)
	$(CC) $(CFLAGS) -o $@ tests/test_reliable_transport.c $(CORE_OBJ) $(LDLIBS)

tools/experiment_report: tools/experiment_report.c $(CORE_OBJ)
	$(CC) $(CFLAGS) -o $@ tools/experiment_report.c $(CORE_OBJ) $(LDLIBS)

tools/udp_socket_demo: tools/udp_socket_demo.c $(CORE_OBJ)
	$(CC) $(CFLAGS) -o $@ tools/udp_socket_demo.c $(CORE_OBJ) $(LDLIBS)

%.o: %.c include/reliable_transport.h
	$(CC) $(CFLAGS) -c -o $@ $<

test: tests/test_reliable_transport
	./tests/test_reliable_transport

demo: tools/experiment_report
	./tools/experiment_report

udp: tools/udp_socket_demo
	./tools/udp_socket_demo

check: test demo
	@echo "全部验收项目通过"

clean:
	rm -f $(CORE_OBJ)
	rm -f tests/test_reliable_transport tests/test_reliable_transport.exe
	rm -f tools/experiment_report tools/experiment_report.exe
	rm -f tools/udp_socket_demo tools/udp_socket_demo.exe
	rm -rf out

.PHONY: all test demo udp check clean