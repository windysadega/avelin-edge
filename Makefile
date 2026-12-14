# Avelin Edge — build for host (Linux) and QNX SDP 8.0
#
# Host simulation:   make            -> ./avelin_edge
# QNX SDP 8.0:       source the SDP environment first, then
#                    make qnx QNX_TARGET=aarch64le   (or x86_64)
#                    -> ./avelin_edge_qnx  (deploy to target / QEMU)

CC      ?= gcc
CFLAGS  ?= -O2 -Wall -Wextra -std=c11
LDLIBS  := -lm -pthread

avelin_edge: src/avelin_edge.c
	$(CC) $(CFLAGS) -o $@ $< $(LDLIBS)

# QNX SDP 8.0 cross-build with qcc (QNX Everywhere, non-commercial licence).
# Requires: QNX SDP 8.0 installed and qnxsdp-env.sh sourced so qcc is on PATH.
QNX_TARGET ?= aarch64le
qnx: src/avelin_edge.c
	qcc -Vgcc_nto$(QNX_TARGET) $(CFLAGS) -o avelin_edge_qnx $< -lm

run: avelin_edge
	./avelin_edge 8

clean:
	rm -f avelin_edge avelin_edge_qnx

.PHONY: qnx run clean
