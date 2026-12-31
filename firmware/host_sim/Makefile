CC ?= gcc
CFLAGS ?= -std=c99 -Wall -Wextra -O2 -g
CORE_DIR := ../components/esprtos_core

all: esprtos_sim

esprtos_sim: sim_main.c $(CORE_DIR)/esprtos.c $(CORE_DIR)/include/esprtos.h
	$(CC) $(CFLAGS) -I$(CORE_DIR)/include sim_main.c $(CORE_DIR)/esprtos.c -o esprtos_sim

run: esprtos_sim
	./esprtos_sim | tee proof_log.txt

mission_sim: mission_sim.c $(CORE_DIR)/esprtos.c $(CORE_DIR)/include/esprtos.h
	$(CC) $(CFLAGS) -I$(CORE_DIR)/include mission_sim.c $(CORE_DIR)/esprtos.c -o mission_sim -lm

mission: mission_sim
	bash -o pipefail -c './mission_sim | tee mission_log.txt'

clean:
	rm -f esprtos_sim mission_sim proof_log.txt mission_log.txt

.PHONY: all run mission clean
