.PHONY: phase1 phase2 phase3 all clean clean1 clean2 clean3

all: phase1 phase2 phase3

phase1:
	$(MAKE) -C Phase1 phase1
	cp Phase1/phase1 .

phase2:
	$(MAKE) -C Phase2 phase2
	cp Phase2/phase2 .

phase3:
	$(MAKE) -C Phase3 phase3
	cp Phase3/phase3 .

clean1:
	$(MAKE) -C Phase1 clean
	rm -f phase1

clean2:
	$(MAKE) -C Phase2 clean
	rm -f phase2

clean3:
	$(MAKE) -C Phase3 clean
	rm -f phase3

clean: clean1 clean2 clean3
